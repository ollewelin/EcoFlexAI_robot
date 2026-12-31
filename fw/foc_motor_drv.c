/* =============================================================================
 * foc_motor_drv.c : EcoFlexAI T120F324 — RISC-V C Driver for 3x 3-Phase FOC
 * ============================================================================= */
#include "foc_motor_drv.h"
#include <math.h>

#define SQRT3_F         1.73205080757f
#define ONE_BY_SQRT3_F  0.57735026919f

static uint16_t clamp_duty(uint16_t d) {
    return (d > FOC_PWM_PERIOD) ? (uint16_t)FOC_PWM_PERIOD : d;
}

bool foc_hw_init_safe(uintptr_t base, uint8_t deadtime_clks) {
    if (deadtime_clks < FOC_DEADTIME_MIN_CLKS) {
        deadtime_clks = FOC_DEADTIME_MIN_CLKS;
    }

    /* 1. Force all duties to 0 and PWM OFF before waking DRV8304s */
    foc_hw_set_duty(base, FOC_MOTOR_1, 0, 0, 0);
    foc_hw_set_duty(base, FOC_MOTOR_2, 0, 0, 0);
    foc_hw_set_duty(base, FOC_MOTOR_3, 0, 0, 0);

    uint32_t ctrl = FOC_CTRL_MX_ENABLE |
                    (((uint32_t)deadtime_clks << FOC_CTRL_DEADTIME_SHIFT) & FOC_CTRL_DEADTIME_MASK);
    foc_reg_write(base, FOC_REG_CTRL, ctrl);

    /* 2. Wait for FPGA autonomous tWAKE (1.5 ms) + 3x DRV8304 SPI init */
    for (uint32_t i = 0; i < 500000u; ++i) {
        uint32_t st = foc_reg_read(base, FOC_REG_STATUS);
        if (st & FOC_STAT_DRV_READY) {
            return (st & FOC_STAT_FAULT_LATCHED) == 0u;
        }
    }
    return false;
}

void foc_hw_emergency_stop(uintptr_t base) {
    /* Immediately drop PWM_GLOBAL_EN, MOTOR_EN, and MX_ENABLE -> all FETs Hi-Z */
    foc_reg_write(base, FOC_REG_CTRL, 0u);
}

void foc_hw_set_motor_enable(uintptr_t base, uint8_t motor_mask, bool pwm_global_en) {
    uint32_t ctrl = foc_reg_read(base, FOC_REG_CTRL);
    ctrl &= ~(FOC_CTRL_PWM_GLOBAL_EN | FOC_CTRL_M1_EN | FOC_CTRL_M2_EN | FOC_CTRL_M3_EN);
    ctrl |= FOC_CTRL_MX_ENABLE;
    if (pwm_global_en) {
        ctrl |= FOC_CTRL_PWM_GLOBAL_EN;
    }
    ctrl |= ((uint32_t)(motor_mask & 0x7u) << 2);
    foc_reg_write(base, FOC_REG_CTRL, ctrl);
}

void foc_hw_clear_faults(uintptr_t base) {
    /* Clear latched faults inside all 3 DRV8304S via CLR_FLT bit0 of Reg 0x02 */
    foc_drv_spi_write(base, FOC_MOTOR_1, DRV8304_REG_DRV_CTRL, 0x001u);
    foc_drv_spi_write(base, FOC_MOTOR_2, DRV8304_REG_DRV_CTRL, 0x001u);
    foc_drv_spi_write(base, FOC_MOTOR_3, DRV8304_REG_DRV_CTRL, 0x001u);

    /* Pulse FPGA hardware fault latch clear */
    uint32_t ctrl = foc_reg_read(base, FOC_REG_CTRL);
    foc_reg_write(base, FOC_REG_CTRL, ctrl | FOC_CTRL_FAULT_CLR);
}

uint32_t foc_hw_get_status(uintptr_t base) {
    return foc_reg_read(base, FOC_REG_STATUS);
}

static uint16_t spi_xfer(uintptr_t base, foc_motor_id_t m, bool is_read, uint8_t reg_addr, uint16_t data11) {
    while (foc_reg_read(base, FOC_REG_SPI_CMD) & (1u << 31)) {
        /* wait idle */
    }
    uint32_t cmd = (((uint32_t)m & 0x3u) << 16) |
                   ((is_read ? 1u : 0u) << 15) |
                   (((uint32_t)reg_addr & 0xFu) << 11) |
                   ((uint32_t)data11 & 0x7FFu);
    foc_reg_write(base, FOC_REG_SPI_CMD, cmd);

    uint32_t resp;
    do {
        resp = foc_reg_read(base, FOC_REG_SPI_CMD);
    } while (resp & (1u << 31));
    return (uint16_t)(resp & 0x7FFu);
}

uint16_t foc_drv_spi_read(uintptr_t base, foc_motor_id_t m, uint8_t reg_addr) {
    return spi_xfer(base, m, true, reg_addr, 0u);
}

uint16_t foc_drv_spi_write(uintptr_t base, foc_motor_id_t m, uint8_t reg_addr, uint16_t data11) {
    return spi_xfer(base, m, false, reg_addr, data11);
}

void foc_hw_set_duty(uintptr_t base, foc_motor_id_t m, uint16_t da, uint16_t db, uint16_t dc) {
    uint32_t off = FOC_REG_M1_DUTY_AB + ((uint32_t)m * 8u);
    uint32_t ab  = (uint32_t)clamp_duty(da) | ((uint32_t)clamp_duty(db) << 16);
    foc_reg_write(base, off,      ab);
    foc_reg_write(base, off + 4u, (uint32_t)clamp_duty(dc));
}

void foc_hw_read_adc_raw(uintptr_t base, foc_motor_id_t m, foc_adc_raw_t *out) {
    uint32_t off = FOC_REG_M1_CSA_AB + ((uint32_t)m * 8u);
    uint32_t ab  = foc_reg_read(base, off);
    uint32_t c   = foc_reg_read(base, off + 4u);
    out->raw_a   = (uint16_t)(ab & 0xFFFu);
    out->raw_b   = (uint16_t)((ab >> 16) & 0xFFFu);
    out->raw_c   = (uint16_t)(c & 0xFFFu);
}

void foc_motor_calibrate_offsets(uintptr_t base, foc_motor_state_t *st, uint32_t samples) {
    if (samples == 0u) samples = 64u;
    uint32_t sa = 0u, sb = 0u, sc = 0u;
    uint32_t last_cnt = foc_reg_read(base, FOC_REG_ADC_CNT);

    for (uint32_t i = 0u; i < samples; ++i) {
        while (foc_reg_read(base, FOC_REG_ADC_CNT) == last_cnt) {
            /* wait next 20 kHz ADC frame */
        }
        last_cnt = foc_reg_read(base, FOC_REG_ADC_CNT);
        foc_adc_raw_t raw;
        foc_hw_read_adc_raw(base, st->id, &raw);
        sa += raw.raw_a;
        sb += raw.raw_b;
        sc += raw.raw_c;
    }
    st->offset_a = (uint16_t)(sa / samples);
    st->offset_b = (uint16_t)(sb / samples);
    st->offset_c = (uint16_t)(sc / samples);
}

void foc_motor_read_currents(uintptr_t base, const foc_motor_state_t *st, foc_currents_t *out) {
    foc_adc_raw_t raw;
    foc_hw_read_adc_raw(base, st->id, &raw);

    /* DRV8304 bidirectional CSA: V_so = VREF/2 - I * R_shunt * G_csa */
    const float amps_per_lsb = (FOC_VREF_MV / 4096.0f) / (1000.0f * FOC_SHUNT_OHM * st->csa_gain);
    out->ia = ((float)st->offset_a - (float)raw.raw_a) * amps_per_lsb;
    out->ib = ((float)st->offset_b - (float)raw.raw_b) * amps_per_lsb;
    out->ic = ((float)st->offset_c - (float)raw.raw_c) * amps_per_lsb;
}

float foc_pi_step(foc_pi_t *pi, float err) {
    float p = pi->kp * err;
    float i_next = pi->integral + pi->ki_dt * err;
    float u = p + i_next;
    if (u > pi->out_max) {
        u = pi->out_max;
    } else if (u < pi->out_min) {
        u = pi->out_min;
    } else {
        /* Anti-windup: only integrate when unsaturated */
        pi->integral = i_next;
    }
    return u;
}

void foc_svpwm_duties(float v_alpha, float v_beta, float vbus,
                      uint16_t *da, uint16_t *db, uint16_t *dc) {
    if (vbus < 1.0f) vbus = 12.0f;

    /* Inverse Clarke -> 3-phase voltages */
    float va = v_alpha;
    float vb = -0.5f * v_alpha + (0.5f * SQRT3_F) * v_beta;
    float vc = -0.5f * v_alpha - (0.5f * SQRT3_F) * v_beta;

    /* Midpoint-clamp (equivalent to Space-Vector PWM centering) */
    float vmin = va;
    if (vb < vmin) vmin = vb;
    if (vc < vmin) vmin = vc;
    float vmax = va;
    if (vb > vmax) vmax = vb;
    if (vc > vmax) vmax = vc;
    float v_off = -0.5f * (vmin + vmax);

    float inv_vbus = 1.0f / vbus;
    float ta = 0.5f + (va + v_off) * inv_vbus;
    float tb = 0.5f + (vb + v_off) * inv_vbus;
    float tc = 0.5f + (vc + v_off) * inv_vbus;

    /* Keep <= 95% max duty so low-side shunt sampling window stays open */
    const float d_max = 0.95f;
    const float d_min = 0.02f;
    if (ta < d_min) ta = d_min; else if (ta > d_max) ta = d_max;
    if (tb < d_min) tb = d_min; else if (tb > d_max) tb = d_max;
    if (tc < d_min) tc = d_min; else if (tc > d_max) tc = d_max;

    *da = clamp_duty((uint16_t)(ta * (float)FOC_PWM_PERIOD));
    *db = clamp_duty((uint16_t)(tb * (float)FOC_PWM_PERIOD));
    *dc = clamp_duty((uint16_t)(tc * (float)FOC_PWM_PERIOD));
}

void foc_step_20khz(uintptr_t base, foc_motor_state_t *st) {
    foc_currents_t i_abc;
    foc_motor_read_currents(base, st, &i_abc);

    /* Clarke transform (3-phase -> alpha/beta) */
    float i_alpha = i_abc.ia;
    float i_beta  = (i_abc.ia + 2.0f * i_abc.ib) * ONE_BY_SQRT3_F;

    /* Park transform (alpha/beta -> d/q) */
    float c = cosf(st->theta_elec);
    float s = sinf(st->theta_elec);
    float id =  i_alpha * c + i_beta * s;
    float iq = -i_alpha * s + i_beta * c;

    /* 20 kHz Current PI Controllers */
    float vd = foc_pi_step(&st->pi_d, st->id_ref - id);
    float vq = foc_pi_step(&st->pi_q, st->iq_ref - iq);

    /* Inverse Park transform (d/q -> alpha/beta) */
    float v_alpha = vd * c - vq * s;
    float v_beta  = vd * s + vq * c;

    /* SVPWM -> hardware 6x PWM shadow registers */
    uint16_t da, db, dc;
    foc_svpwm_duties(v_alpha, v_beta, st->vbus_v, &da, &db, &dc);
    foc_hw_set_duty(base, st->id, da, db, dc);
}
