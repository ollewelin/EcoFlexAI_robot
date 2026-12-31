// =============================================================================
// foc_pwm_safe.sv : Safety-Hardened 3x 3-Phase 20 kHz Center-Aligned 6x FOC PWM
// =============================================================================
// Designed for 3x TI DRV8304SRHAR (U34=M1, U38=M2, U42=M3) on live 12V-36V bus.
//
// SAFETY GUARANTEES (NON-BYPASSABLE):
//   1. Hardware Deadtime Generator on EVERY half-bridge (9 independent units):
//      - Default deadtime: 18 clocks @ 50 MHz = 360 ns (both INH=0 and INL=0).
//      - Runtime configurable via deadtime_clks, HARD-CLAMPED to >= 12 clocks
//        (240 ns @ 50 MHz) so software/RISC-V can NEVER set deadtime < 240 ns!
//   2. Combinatorial Shoot-Through Interlock on all 9 half-bridges:
//      - inh_out = safe_en && inh_dt && !inl_dt;
//      - inl_out = safe_en && inl_dt && !inh_dt;
//      - Mathematically impossible for INH and INL to be HIGH simultaneously.
//   3. Asynchronous/Synchronous Safe-Off:
//      - Reset (!rst_n), !global_enable, !motor_enable[m], or latched fault
//        immediately forces ALL 18 INH/INL outputs to 0 (Hi-Z in 6x PWM mode).
//   4. Center-Aligned 20.000 kHz Carrier (50 MHz / (2 * 1250) = 20,000 Hz):
//      - Shadow duty registers update atomically at cnt == 0 (bottom of carrier).
//      - adc_trig_20khz pulses at cnt == 0 (center of low-side ON window for
//        low-side shunt current-sense sampling on DRV8304 SOA/SOB/SOC).
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module foc_pwm_safe #(
    parameter int CLK_HZ                = 50_000_000,
    parameter int PWM_PERIOD            = 1250,  // 50MHz / (2*1250) = 20.000 kHz
    parameter int MIN_DEADTIME_CLKS     = 12,    // 240 ns hard minimum @ 50 MHz
    parameter int DEFAULT_DEADTIME_CLKS = 18     // 360 ns default @ 50 MHz
) (
    input  wire        clk,
    input  wire        rst_n,

    // Global & Per-Motor Enable (safe default = 0)
    input  wire        global_enable,
    input  wire [2:0]  motor_enable,
    input  wire [5:0]  deadtime_clks,   // Clamped to [MIN_DEADTIME_CLKS, 63]

    // Hardware Fault Input (DRV8304 nFAULT, active LOW) & Fault Clear
    input  wire        mx_nfault_n,     // External open-drain nFAULT (1=OK, 0=FAULT)
    input  wire        drv_ready,       // 1 after MX_ENABLE + tWAKE (1.5 ms)
    input  wire        fault_clear,     // 1-cycle pulse to clear latched fault
    output logic       fault_latched,

    // 3x3 Duty Cycles (0 .. PWM_PERIOD; 0 = 0% HS / 100% LS, PWM_PERIOD = 100% HS)
    input  wire [11:0] m1_duty_a, m1_duty_b, m1_duty_c,
    input  wire [11:0] m2_duty_a, m2_duty_b, m2_duty_c,
    input  wire [11:0] m3_duty_a, m3_duty_b, m3_duty_c,

    // 20 kHz Timing Triggers (for MCP3208 ADC & RISC-V FOC ISR)
    output logic       pwm_zero_pulse,  // 1-cycle pulse at carrier bottom (20 kHz)
    output logic       pwm_peak_pulse,  // 1-cycle pulse at carrier top    (20 kHz)
    output logic [11:0] pwm_cnt_o,

    // 18x Safety-Interlocked 6x PWM Outputs to DRV8304SRHAR
    output wire        m1_inha, m1_inla, m1_inhb, m1_inlb, m1_inhc, m1_inlc,
    output wire        m2_inha, m2_inla, m2_inhb, m2_inlb, m2_inhc, m2_inlc,
    output wire        m3_inha, m3_inla, m3_inhb, m3_inlb, m3_inhc, m3_inlc
);

    // =========================================================================
    // 1. Synchronize MX_NFAULT (2-FF) & Latch Faults (only when drv_ready=1)
    // =========================================================================
    logic nfault_s1, nfault_s2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            nfault_s1     <= 1'b1;
            nfault_s2     <= 1'b1;
            fault_latched <= 1'b0;
        end else begin
            nfault_s1 <= mx_nfault_n;
            nfault_s2 <= nfault_s1;
            if (drv_ready && !nfault_s2) begin
                fault_latched <= 1'b1;
            end else if (fault_clear && nfault_s2) begin
                fault_latched <= 1'b0;
            end
        end
    end

    // Hard-clamped deadtime (never less than MIN_DEADTIME_CLKS = 240 ns)
    logic [5:0] eff_dt;
    always_comb begin
        if (deadtime_clks < MIN_DEADTIME_CLKS[5:0])
            eff_dt = MIN_DEADTIME_CLKS[5:0];
        else
            eff_dt = deadtime_clks;
    end

    // =========================================================================
    // 2. Center-Aligned 20.000 kHz Up/Down Carrier Counter (0..1250..0)
    // =========================================================================
    logic [11:0] cnt;
    logic        dir_down; // 0 = counting up, 1 = counting down

    assign pwm_cnt_o = cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt            <= 12'd0;
            dir_down       <= 1'b0;
            pwm_zero_pulse <= 1'b0;
            pwm_peak_pulse <= 1'b0;
        end else begin
            pwm_zero_pulse <= 1'b0;
            pwm_peak_pulse <= 1'b0;
            if (!dir_down) begin
                if (cnt >= PWM_PERIOD[11:0] - 12'd1) begin
                    cnt            <= PWM_PERIOD[11:0];
                    dir_down       <= 1'b1;
                    pwm_peak_pulse <= 1'b1;
                end else begin
                    cnt <= cnt + 12'd1;
                end
            end else begin
                if (cnt <= 12'd1) begin
                    cnt            <= 12'd0;
                    dir_down       <= 1'b0;
                    pwm_zero_pulse <= 1'b1;
                end else begin
                    cnt <= cnt - 12'd1;
                end
            end
        end
    end

    // =========================================================================
    // 3. Double-Buffered Shadow Duty Registers (9 Half-Bridges)
    // =========================================================================
    logic [11:0] duty_in  [0:8];
    logic [11:0] duty_shd [0:8];

    assign duty_in[0] = m1_duty_a;
    assign duty_in[1] = m1_duty_b;
    assign duty_in[2] = m1_duty_c;
    assign duty_in[3] = m2_duty_a;
    assign duty_in[4] = m2_duty_b;
    assign duty_in[5] = m2_duty_c;
    assign duty_in[6] = m3_duty_a;
    assign duty_in[7] = m3_duty_b;
    assign duty_in[8] = m3_duty_c;

    integer k;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (k = 0; k < 9; k = k + 1)
                duty_shd[k] <= 12'd0;
        end else if (pwm_zero_pulse || !global_enable) begin
            for (k = 0; k < 9; k = k + 1) begin
                if (duty_in[k] > PWM_PERIOD[11:0])
                    duty_shd[k] <= PWM_PERIOD[11:0];
                else
                    duty_shd[k] <= duty_in[k];
            end
        end
    end

    // =========================================================================
    // 4. 9x Independent Deadtime State Machines + Combinatorial Interlock
    // =========================================================================
    // State per half-bridge:
    //   HB_OFF  : inh=0, inl=0 (disabled or deadtime blanking)
    //   HB_DT_H : inh=0, inl=0, counting down before entering HB_HIGH
    //   HB_HIGH : inh=1, inl=0
    //   HB_DT_L : inh=0, inl=0, counting down before entering HB_LOW
    //   HB_LOW  : inh=0, inl=1
    // Every transition HS <-> LS MUST pass through HB_DT_L or HB_DT_H for
    // `eff_dt` clocks (>= 240 ns, default 360 ns) where BOTH outputs are 0!
    // =========================================================================
    typedef enum logic [2:0] {
        HB_OFF  = 3'd0,
        HB_DT_H = 3'd1,
        HB_HIGH = 3'd2,
        HB_DT_L = 3'd3,
        HB_LOW  = 3'd4
    } hb_st_t;

    logic [8:0] inh_reg;
    logic [8:0] inl_reg;
    logic [8:0] inh_safe;
    logic [8:0] inl_safe;

    genvar g;
    generate
        for (g = 0; g < 9; g = g + 1) begin : gen_hb
            localparam int M_IDX = g / 3;
            wire hb_en = global_enable && motor_enable[M_IDX] && !fault_latched;

            // Center-aligned compare:
            //   want_high = 1 when cnt > (PWM_PERIOD - duty_shd)
            //   Wait: at cnt == 0 (carrier bottom), cnt < (PWM_PERIOD - duty),
            //   so for all duties < 100%, ALL 3 low-side MOSFETs are ON around
            //   cnt == 0 (ideal for low-side shunt current sensing!).
            //   At duty == 0: want_high = 0 (always LS ON).
            //   At duty == PWM_PERIOD: want_high = 1 (always HS ON).
            wire [11:0] cmp_thresh = PWM_PERIOD[11:0] - duty_shd[g];
            wire        want_high  = (duty_shd[g] >= PWM_PERIOD[11:0]) ? 1'b1 :
                                     (duty_shd[g] == 12'd0)            ? 1'b0 :
                                     (cnt >= cmp_thresh);

            hb_st_t     st;
            logic [5:0] dt_cnt;

            always_ff @(posedge clk or negedge rst_n) begin
                if (!rst_n) begin
                    st         <= HB_OFF;
                    dt_cnt     <= DEFAULT_DEADTIME_CLKS[5:0];
                    inh_reg[g] <= 1'b0;
                    inl_reg[g] <= 1'b0;
                end else if (!hb_en) begin
                    // Immediate safe-off to Hi-Z (0/0)
                    st         <= HB_OFF;
                    dt_cnt     <= eff_dt;
                    inh_reg[g] <= 1'b0;
                    inl_reg[g] <= 1'b0;
                end else begin
                    case (st)
                        HB_OFF: begin
                            inh_reg[g] <= 1'b0;
                            inl_reg[g] <= 1'b0;
                            dt_cnt     <= eff_dt - 6'd1;
                            st         <= want_high ? HB_DT_H : HB_DT_L;
                        end

                        HB_DT_H: begin
                            inh_reg[g] <= 1'b0;
                            inl_reg[g] <= 1'b0;
                            if (!want_high) begin
                                // Target reversed during deadtime: restart deadtime toward LOW
                                dt_cnt <= eff_dt - 6'd1;
                                st     <= HB_DT_L;
                            end else if (dt_cnt == 6'd0) begin
                                inh_reg[g] <= 1'b1;
                                inl_reg[g] <= 1'b0;
                                st         <= HB_HIGH;
                            end else begin
                                dt_cnt <= dt_cnt - 6'd1;
                            end
                        end

                        HB_HIGH: begin
                            if (!want_high) begin
                                // Turn OFF high-side IMMEDIATELY, enter deadtime
                                inh_reg[g] <= 1'b0;
                                inl_reg[g] <= 1'b0;
                                dt_cnt     <= eff_dt - 6'd1;
                                st         <= HB_DT_L;
                            end else begin
                                inh_reg[g] <= 1'b1;
                                inl_reg[g] <= 1'b0;
                            end
                        end

                        HB_DT_L: begin
                            inh_reg[g] <= 1'b0;
                            inl_reg[g] <= 1'b0;
                            if (want_high) begin
                                // Target reversed during deadtime: restart deadtime toward HIGH
                                dt_cnt <= eff_dt - 6'd1;
                                st     <= HB_DT_H;
                            end else if (dt_cnt == 6'd0) begin
                                inh_reg[g] <= 1'b0;
                                inl_reg[g] <= 1'b1;
                                st         <= HB_LOW;
                            end else begin
                                dt_cnt <= dt_cnt - 6'd1;
                            end
                        end

                        HB_LOW: begin
                            if (want_high) begin
                                // Turn OFF low-side IMMEDIATELY, enter deadtime
                                inh_reg[g] <= 1'b0;
                                inl_reg[g] <= 1'b0;
                                dt_cnt     <= eff_dt - 6'd1;
                                st         <= HB_DT_H;
                            end else begin
                                inh_reg[g] <= 1'b0;
                                inl_reg[g] <= 1'b1;
                            end
                        end

                        default: begin
                            inh_reg[g] <= 1'b0;
                            inl_reg[g] <= 1'b0;
                            st         <= HB_OFF;
                        end
                    endcase
                end
            end

            // FINAL NON-BYPASSABLE COMBINATORIAL SHOOT-THROUGH INTERLOCK
            assign inh_safe[g] = rst_n && hb_en && inh_reg[g] && !inl_reg[g];
            assign inl_safe[g] = rst_n && hb_en && inl_reg[g] && !inh_reg[g];
        end
    endgenerate

    assign m1_inha = inh_safe[0]; assign m1_inla = inl_safe[0];
    assign m1_inhb = inh_safe[1]; assign m1_inlb = inl_safe[1];
    assign m1_inhc = inh_safe[2]; assign m1_inlc = inl_safe[2];

    assign m2_inha = inh_safe[3]; assign m2_inla = inl_safe[3];
    assign m2_inhb = inh_safe[4]; assign m2_inlb = inl_safe[4];
    assign m2_inhc = inh_safe[5]; assign m2_inlc = inl_safe[5];

    assign m3_inha = inh_safe[6]; assign m3_inla = inl_safe[6];
    assign m3_inhb = inh_safe[7]; assign m3_inlb = inl_safe[7];
    assign m3_inhc = inh_safe[8]; assign m3_inlc = inl_safe[8];

endmodule
`default_nettype wire
