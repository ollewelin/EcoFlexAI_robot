/* =============================================================================
 * foc_motor_drv.h : EcoFlexAI T120F324 — RISC-V C Driver for 3x 3-Phase FOC
 * =============================================================================
 * Hardware target:
 *   - 3x TI DRV8304SRHAR (U34=M1, U38=M2, U42=M3), 20 mOhm low-side shunts
 *   - 3x Microchip MCP3208 12-bit SPI ADCs (U66=M1, U68=M2, U69=M3)
 *   - Shared +2.5VREF (LM4040EEM3-2.5)
 *   - Pure-SV core: foc_motor_subsystem.sv (20.000 kHz center-aligned 6x PWM,
 *     hard-clamped >= 240 ns deadtime, default 360 ns, combinatorial interlock)
 * ============================================================================= */
#ifndef ECOFLEX_FOC_MOTOR_DRV_H
#define ECOFLEX_FOC_MOTOR_DRV_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Default APB/Wishbone base address for foc_motor_subsystem on RISC-V SoC */
#ifndef FOC_MOTOR_BASE_ADDR
#define FOC_MOTOR_BASE_ADDR     0x10020000u
#endif

/* Hardware PWM carrier constants (50 MHz / (2 * 1250) = 20.000 kHz) */
#define FOC_PWM_CLK_HZ          50000000u
#define FOC_PWM_FREQ_HZ         20000u
#define FOC_PWM_PERIOD          1250u
#define FOC_DEADTIME_MIN_CLKS   12u   /* 240 ns hard FPGA minimum */
#define FOC_DEADTIME_DEF_CLKS   18u   /* 360 ns default */

/* Current-sense scaling (VREF=2500 mV, 12-bit ADC, R_shunt=20 mOhm, G=20 V/V) */
#define FOC_VREF_MV             2500.0f
#define FOC_SHUNT_OHM           0.020f
#define FOC_CSA_GAIN_DEFAULT    20.0f

/* Memory-Mapped Register Offsets (matches foc_motor_subsystem.sv) */
#define FOC_REG_CTRL            0x00u
#define FOC_REG_STATUS          0x04u
#define FOC_REG_M1_DUTY_AB      0x08u
#define FOC_REG_M1_DUTY_C       0x0Cu
#define FOC_REG_M2_DUTY_AB      0x10u
#define FOC_REG_M2_DUTY_C       0x14u
#define FOC_REG_M3_DUTY_AB      0x18u
#define FOC_REG_M3_DUTY_C       0x1Cu
#define FOC_REG_SPI_CMD         0x20u
#define FOC_REG_M1_FAULT        0x24u
#define FOC_REG_M2_FAULT        0x28u
#define FOC_REG_M3_FAULT        0x2Cu
#define FOC_REG_M1_CSA_AB       0x30u
#define FOC_REG_M1_CSA_C        0x34u
#define FOC_REG_M2_CSA_AB       0x38u
#define FOC_REG_M2_CSA_C        0x3Cu
#define FOC_REG_M3_CSA_AB       0x40u
#define FOC_REG_M3_CSA_C        0x44u
#define FOC_REG_ADC_CNT         0x48u
#define FOC_REG_DRV_CFG_M1      0x4Cu
#define FOC_REG_DRV_CFG_M2      0x50u
#define FOC_REG_DRV_CFG_M3      0x54u

/* FOC_REG_CTRL bits */
#define FOC_CTRL_MX_ENABLE      (1u << 0)
#define FOC_CTRL_PWM_GLOBAL_EN  (1u << 1)
#define FOC_CTRL_M1_EN          (1u << 2)
#define FOC_CTRL_M2_EN          (1u << 3)
#define FOC_CTRL_M3_EN          (1u << 4)
#define FOC_CTRL_FAULT_CLR      (1u << 8)
#define FOC_CTRL_DEADTIME_SHIFT 16u
#define FOC_CTRL_DEADTIME_MASK  (0x3Fu << 16)

/* FOC_REG_STATUS bits */
#define FOC_STAT_DRV_READY      (1u << 0)
#define FOC_STAT_INIT_DONE      (1u << 1)
#define FOC_STAT_FAULT_LATCHED  (1u << 2)
#define FOC_STAT_NFAULT_RAW     (1u << 3)
#define FOC_STAT_SPI_BUSY       (1u << 4)

/* DRV8304S SPI Register Addresses */
#define DRV8304_REG_FAULT1      0x00u
#define DRV8304_REG_VGS2        0x01u
#define DRV8304_REG_DRV_CTRL    0x02u
#define DRV8304_REG_GATE_HS     0x03u
#define DRV8304_REG_GATE_LS     0x04u
#define DRV8304_REG_OCP_CTRL    0x05u
#define DRV8304_REG_CSA_CTRL    0x06u

/* Motor index */
typedef enum {
    FOC_MOTOR_1 = 0,  /* U34 */
    FOC_MOTOR_2 = 1,  /* U38 */
    FOC_MOTOR_3 = 2   /* U42 */
} foc_motor_id_t;

/* 3-phase raw ADC / current structs */
typedef struct {
    uint16_t raw_a;
    uint16_t raw_b;
    uint16_t raw_c;
} foc_adc_raw_t;

typedef struct {
    float ia;  /* Phase A current [A] */
    float ib;  /* Phase B current [A] */
    float ic;  /* Phase C current [A] */
} foc_currents_t;

/* PI Controller (for 20 kHz Id / Iq current loops) */
typedef struct {
    float kp;
    float ki_dt;       /* Ki * Ts (Ts = 50 us @ 20 kHz) */
    float integral;
    float out_min;
    float out_max;
} foc_pi_t;

/* Per-Motor FOC Runtime State */
typedef struct {
    foc_motor_id_t id;
    float          vbus_v;         /* Bus voltage (e.g. 12.0 V) */
    float          csa_gain;       /* 5, 10, 20, or 40 V/V */
    uint16_t       offset_a;       /* Calibrated 0A ADC code (~2048) */
    uint16_t       offset_b;
    uint16_t       offset_c;
    float          id_ref;         /* Target d-axis current [A] */
    float          iq_ref;         /* Target q-axis current [A] */
    float          theta_elec;     /* Electrical angle [rad] */
    foc_pi_t       pi_d;
    foc_pi_t       pi_q;
} foc_motor_state_t;

/* Low-level MMIO Accessors */
static inline void foc_reg_write(uintptr_t base, uint32_t offset, uint32_t val) {
    *(volatile uint32_t *)(base + offset) = val;
}
static inline uint32_t foc_reg_read(uintptr_t base, uint32_t offset) {
    return *(volatile uint32_t *)(base + offset);
}

/* Core Hardware Driver API */
bool     foc_hw_init_safe(uintptr_t base, uint8_t deadtime_clks);
void     foc_hw_emergency_stop(uintptr_t base);
void     foc_hw_set_motor_enable(uintptr_t base, uint8_t motor_mask, bool pwm_global_en);
void     foc_hw_clear_faults(uintptr_t base);
uint32_t foc_hw_get_status(uintptr_t base);

/* DRV8304S SPI Access (blocking, ~12 us per 16-bit frame @ 1.56 MHz) */
uint16_t foc_drv_spi_read(uintptr_t base, foc_motor_id_t m, uint8_t reg_addr);
uint16_t foc_drv_spi_write(uintptr_t base, foc_motor_id_t m, uint8_t reg_addr, uint16_t data11);

/* 6x FOC PWM Duty Setter (clamped 0 .. FOC_PWM_PERIOD) */
void     foc_hw_set_duty(uintptr_t base, foc_motor_id_t m, uint16_t da, uint16_t db, uint16_t dc);

/* MCP3208 Phase Current Read & Zero-Current Offset Calibration */
void     foc_hw_read_adc_raw(uintptr_t base, foc_motor_id_t m, foc_adc_raw_t *out);
void     foc_motor_calibrate_offsets(uintptr_t base, foc_motor_state_t *st, uint32_t samples);
void     foc_motor_read_currents(uintptr_t base, const foc_motor_state_t *st, foc_currents_t *out);

/* 20 kHz FOC Control Loop Primitives (Clarke / Park / PI / SVPWM) */
float    foc_pi_step(foc_pi_t *pi, float err);
void     foc_svpwm_duties(float v_alpha, float v_beta, float vbus,
                          uint16_t *da, uint16_t *db, uint16_t *dc);
void     foc_step_20khz(uintptr_t base, foc_motor_state_t *st);

#ifdef __cplusplus
}
#endif
#endif /* ECOFLEX_FOC_MOTOR_DRV_H */
