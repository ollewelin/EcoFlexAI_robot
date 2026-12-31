// =============================================================================
// foc_motor_subsystem.sv : Memory-Mapped 3x 3-Phase FOC + DRV8304 + MCP3208 Core
// =============================================================================
// Clean 32-bit register bus designed for direct RISC-V APB/Wishbone attachment
// AND live Ethernet TCP/IP telemetry & control.
//
// Register Map (byte offsets, 32-bit aligned, matches fw/foc_motor_drv.h):
//   0x00 CTRL      [RW] : bit0=mx_enable_req, bit1=pwm_global_en,
//                         bits[4:2]=motor_enable[2:0], bit8=fault_clear (W1P),
//                         bits[21:16]=deadtime_clks (clamped >= 12 -> 240 ns)
//   0x04 STATUS    [RO] : bit0=drv_ready, bit1=init_done, bit2=fault_latched,
//                         bit3=mx_nfault_raw, bit4=spi_busy,
//                         bits[10:8]=m1_hall, bits[14:12]=m2_hall, bits[18:16]=m3_hall
//   0x08 M1_DUTY_AB[RW] : [11:0]=duty_a, [27:16]=duty_b  (0..1250)
//   0x0C M1_DUTY_C [RW] : [11:0]=duty_c
//   0x10 M2_DUTY_AB[RW] : [11:0]=duty_a, [27:16]=duty_b
//   0x14 M2_DUTY_C [RW] : [11:0]=duty_c
//   0x18 M3_DUTY_AB[RW] : [11:0]=duty_a, [27:16]=duty_b
//   0x1C M3_DUTY_C [RW] : [11:0]=duty_c
//   0x20 SPI_CMD   [RW] : Write triggers 16-bit DRV8304 SPI transaction:
//                         [10:0]=wdata, [14:11]=reg_addr, [15]=rw(1=R,0=W),
//                         [17:16]=drv_idx(0=M1,1=M2,2=M3)
//                         Read returns: [10:0]=last_rdata, [31]=spi_busy
//   0x24 M1_FAULT  [RO] : [10:0]=FAULT_STATUS_1, [26:16]=VGS_STATUS_2
//   0x28 M2_FAULT  [RO] : [10:0]=FAULT_STATUS_1, [26:16]=VGS_STATUS_2
//   0x2C M3_FAULT  [RO] : [10:0]=FAULT_STATUS_1, [26:16]=VGS_STATUS_2
//   0x30 M1_CSA_AB [RO] : [11:0]=M1_SOA, [27:16]=M1_SOB
//   0x34 M1_CSA_C  [RO] : [11:0]=M1_SOC, [27:16]=DC_M1_CUR (CH3)
//   0x38 M2_CSA_AB [RO] : [11:0]=M2_SOA, [27:16]=M2_SOB
//   0x3C M2_CSA_C  [RO] : [11:0]=M2_SOC, [27:16]=DC_M3_CUR (CH3)
//   0x40 M3_CSA_AB [RO] : [11:0]=M3_SOA, [27:16]=M3_SOB
//   0x44 M3_CSA_C  [RO] : [11:0]=M3_SOC, [27:16]=DC_M4_CUR (CH3)
//   0x48 ADC_CNT   [RO] : 32-bit 20 kHz ADC sample counter
//   0x4C DRV_CFG_M1[RO] : [10:0]=OCP_CTRL(0x05), [26:16]=CSA_CTRL(0x06)
//   0x50 DRV_CFG_M2[RO] : [10:0]=OCP_CTRL(0x05), [26:16]=CSA_CTRL(0x06)
//   0x54 DRV_CFG_M3[RO] : [10:0]=OCP_CTRL(0x05), [26:16]=CSA_CTRL(0x06)
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module foc_motor_subsystem #(
    parameter int CLK_HZ   = 50_000_000,
    parameter bit SIM_FAST = 1'b0
) (
    input  wire        clk,
    input  wire        rst_n,

    // 32-bit Memory-Mapped Register Bus (for RISC-V CPU or TCP Bridge)
    input  wire        reg_we,
    input  wire        reg_re,
    input  wire [7:0]  reg_addr,
    input  wire [31:0] reg_wdata,
    output logic [31:0] reg_rdata,

    // 20 kHz FOC Interrupt (asserts 1 cycle right after fresh SOA/SOB/SOC capture)
    output wire        foc_irq_20khz,

    // Direct Telemetry Exports (for TCP/IP status packet without bus contention)
    output wire [7:0]  motor_status_o,
    output wire [10:0] m1_fault1_o, m2_fault1_o, m3_fault1_o,
    output wire [10:0] m1_ocp_o,    m2_ocp_o,    m3_ocp_o,
    output wire [10:0] m1_csa_o,    m2_csa_o,    m3_csa_o,
    output wire [10:0] spi_last_rdata_o,
    output wire [11:0] m1_soa_o, m1_sob_o, m1_soc_o,
    output wire [11:0] m2_soa_o, m2_sob_o, m2_soc_o,
    output wire [11:0] m3_soa_o, m3_sob_o, m3_soc_o,
    output wire [31:0] adc_sample_cnt_o,

    // Hall Sensors (optional inputs, 0 if unused)
    input  wire [2:0]  m1_hall,
    input  wire [2:0]  m2_hall,
    input  wire [2:0]  m3_hall,

    // Physical Pins: DRV8304SRHAR x3 SPI & Control
    output wire        mx_enable,
    input  wire        mx_nfault_n,
    output wire        mx_sclk,
    output wire        mx_mosi_sdi,
    input  wire        mx_miso_sdo,
    output wire        m1_sscs,
    output wire        m2_sscs,
    output wire        m3_sscs,
    output wire        gyro_cs_1,

    // Physical Pins: 18x 6x FOC PWM
    output wire        m1_inha, m1_inla, m1_inhb, m1_inlb, m1_inhc, m1_inlc,
    output wire        m2_inha, m2_inla, m2_inhb, m2_inlb, m2_inhc, m2_inlc,
    output wire        m3_inha, m3_inla, m3_inhb, m3_inlb, m3_inhc, m3_inlc,

    // Physical Pins: 3x MCP3208 ADC
    output wire        adc_clk,
    output wire        adc_shdn_n,
    output wire        adc1_din,
    input  wire        adc1_dout,
    output wire        adc2_din,
    input  wire        adc2_dout,
    output wire        adc3_din,
    input  wire        adc3_dout
);

    // Control registers (SAFE DEFAULTS ON RESET: ALL DISABLED, 360 ns DEADTIME!)
    logic        mx_enable_req;
    logic        pwm_global_en;
    logic [2:0]  motor_enable;
    logic [5:0]  deadtime_clks;
    logic        fault_clear;

    logic [11:0] m1_da, m1_db, m1_dc;
    logic [11:0] m2_da, m2_db, m2_dc;
    logic [11:0] m3_da, m3_db, m3_dc;

    logic        spi_cmd_req;
    logic [1:0]  spi_cmd_drv;
    logic        spi_cmd_rw;
    logic [3:0]  spi_cmd_addr;
    logic [10:0] spi_cmd_wdata;
    logic        spi_cmd_busy;
    logic        spi_cmd_done;
    logic [10:0] spi_cmd_rdata;
    logic [10:0] spi_last_rdata;

    logic        drv_ready, drv_init_done, fault_latched;
    logic        pwm_zero_pulse, pwm_peak_pulse;
    logic [11:0] pwm_cnt;

    logic [10:0] m1_f1, m1_v2, m1_dc_r, m1_ocp, m1_csa;
    logic [10:0] m2_f1, m2_v2, m2_dc_r, m2_ocp, m2_csa;
    logic [10:0] m3_f1, m3_v2, m3_dc_r, m3_ocp, m3_csa;

    logic [11:0] adc1_aux [0:4];
    logic [11:0] adc2_aux [0:4];
    logic [11:0] adc3_aux [0:4];

    // =========================================================================
    // 1. Safety-Hardened 20 kHz 6x FOC PWM
    // =========================================================================
    foc_pwm_safe #(
        .CLK_HZ                (CLK_HZ),
        .PWM_PERIOD            (1250),
        .MIN_DEADTIME_CLKS     (12),   // 240 ns hard minimum
        .DEFAULT_DEADTIME_CLKS (18)    // 360 ns default
    ) u_pwm (
        .clk            (clk),
        .rst_n          (rst_n),
        .global_enable  (pwm_global_en && drv_ready),
        .motor_enable   (motor_enable),
        .deadtime_clks  (deadtime_clks),
        .mx_nfault_n    (mx_nfault_n),
        .drv_ready      (drv_ready),
        .fault_clear    (fault_clear),
        .fault_latched  (fault_latched),
        .m1_duty_a      (m1_da), .m1_duty_b (m1_db), .m1_duty_c (m1_dc),
        .m2_duty_a      (m2_da), .m2_duty_b (m2_db), .m2_duty_c (m2_dc),
        .m3_duty_a      (m3_da), .m3_duty_b (m3_db), .m3_duty_c (m3_dc),
        .pwm_zero_pulse (pwm_zero_pulse),
        .pwm_peak_pulse (pwm_peak_pulse),
        .pwm_cnt_o      (pwm_cnt),
        .m1_inha (m1_inha), .m1_inla (m1_inla), .m1_inhb (m1_inhb),
        .m1_inlb (m1_inlb), .m1_inhc (m1_inhc), .m1_inlc (m1_inlc),
        .m2_inha (m2_inha), .m2_inla (m2_inla), .m2_inhb (m2_inhb),
        .m2_inlb (m2_inlb), .m2_inhc (m2_inhc), .m2_inlc (m2_inlc),
        .m3_inha (m3_inha), .m3_inla (m3_inla), .m3_inhb (m3_inhb),
        .m3_inlb (m3_inlb), .m3_inhc (m3_inhc), .m3_inlc (m3_inlc)
    );

    // =========================================================================
    // 2. DRV8304SRHAR x3 SPI Master (Mode 1, 1.56 MHz)
    // =========================================================================
    drv8304_spi_ctrl #(
        .CLK_HZ   (CLK_HZ),
        .HALF_DIV (64),
        .SIM_FAST (SIM_FAST)
    ) u_drv_spi (
        .clk           (clk),
        .rst_n         (rst_n),
        .mx_enable_req (mx_enable_req),
        .drv_ready     (drv_ready),
        .init_done     (drv_init_done),
        .cmd_req       (spi_cmd_req),
        .cmd_drv       (spi_cmd_drv),
        .cmd_rw        (spi_cmd_rw),
        .cmd_addr      (spi_cmd_addr),
        .cmd_wdata     (spi_cmd_wdata),
        .cmd_busy      (spi_cmd_busy),
        .cmd_done      (spi_cmd_done),
        .cmd_rdata     (spi_cmd_rdata),
        .m1_fault1     (m1_f1), .m1_vgs2 (m1_v2), .m1_drv_ctrl (m1_dc_r), .m1_ocp_ctrl (m1_ocp), .m1_csa_ctrl (m1_csa),
        .m2_fault1     (m2_f1), .m2_vgs2 (m2_v2), .m2_drv_ctrl (m2_dc_r), .m2_ocp_ctrl (m2_ocp), .m2_csa_ctrl (m2_csa),
        .m3_fault1     (m3_f1), .m3_vgs2 (m3_v2), .m3_drv_ctrl (m3_dc_r), .m3_ocp_ctrl (m3_ocp), .m3_csa_ctrl (m3_csa),
        .mx_enable     (mx_enable),
        .mx_sclk       (mx_sclk),
        .mx_mosi_sdi   (mx_mosi_sdi),
        .mx_miso_sdo   (mx_miso_sdo),
        .m1_sscs       (m1_sscs),
        .m2_sscs       (m2_sscs),
        .m3_sscs       (m3_sscs),
        .gyro_cs_1     (gyro_cs_1)
    );

    // =========================================================================
    // 3. MCP3208 x3 Parallel 12-bit SPI ADC Controller (20 kHz synchronized)
    // =========================================================================
    mcp3208_adc_ctrl #(
        .HALF_DIV (14)
    ) u_adc (
        .clk             (clk),
        .rst_n           (rst_n),
        .trig_20khz      (pwm_zero_pulse),
        .adc_clk         (adc_clk),
        .adc_shdn_n      (adc_shdn_n),
        .adc1_din        (adc1_din), .adc1_dout (adc1_dout),
        .adc2_din        (adc2_din), .adc2_dout (adc2_dout),
        .adc3_din        (adc3_din), .adc3_dout (adc3_dout),
        .m1_soa          (m1_soa_o), .m1_sob (m1_sob_o), .m1_soc (m1_soc_o),
        .m2_soa          (m2_soa_o), .m2_sob (m2_sob_o), .m2_soc (m2_soc_o),
        .m3_soa          (m3_soa_o), .m3_sob (m3_sob_o), .m3_soc (m3_soc_o),
        .adc1_aux        (adc1_aux),
        .adc2_aux        (adc2_aux),
        .adc3_aux        (adc3_aux),
        .foc_sample_done (foc_irq_20khz),
        .sample_cnt      (adc_sample_cnt_o)
    );

    // =========================================================================
    // 4. Register Bus Read/Write Logic (RISC-V / TCP)
    // =========================================================================
    assign motor_status_o = {
        motor_enable[2:0],
        pwm_global_en,
        mx_nfault_n,
        fault_latched,
        drv_ready,
        mx_enable_req
    };
    assign m1_fault1_o = m1_f1;
    assign m2_fault1_o = m2_f1;
    assign m3_fault1_o = m3_f1;
    assign m1_ocp_o         = m1_ocp;
    assign m2_ocp_o         = m2_ocp;
    assign m3_ocp_o         = m3_ocp;
    assign m1_csa_o         = m1_csa;
    assign m2_csa_o         = m2_csa;
    assign m3_csa_o         = m3_csa;
    assign spi_last_rdata_o = spi_last_rdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mx_enable_req  <= 1'b0; // SAFE DEFAULT: DRV8304 in Sleep Mode!
            pwm_global_en  <= 1'b0; // SAFE DEFAULT: All 18 PWM outputs = 0!
            motor_enable   <= 3'b000;
            deadtime_clks  <= 6'd18; // 360 ns @ 50 MHz
            fault_clear    <= 1'b0;
            m1_da <= 12'd0; m1_db <= 12'd0; m1_dc <= 12'd0;
            m2_da <= 12'd0; m2_db <= 12'd0; m2_dc <= 12'd0;
            m3_da <= 12'd0; m3_db <= 12'd0; m3_dc <= 12'd0;
            spi_cmd_req    <= 1'b0;
            spi_cmd_drv    <= 2'd0;
            spi_cmd_rw     <= 1'b1;
            spi_cmd_addr   <= 4'd0;
            spi_cmd_wdata  <= 11'd0;
            spi_last_rdata <= 11'd0;
            reg_rdata      <= 32'd0;
        end else begin
            fault_clear <= 1'b0;
            spi_cmd_req <= 1'b0;

            if (spi_cmd_done)
                spi_last_rdata <= spi_cmd_rdata;

            if (reg_we) begin
                case (reg_addr[7:2])
                    6'h00: begin // 0x00 CTRL
                        mx_enable_req <= reg_wdata[0];
                        pwm_global_en <= reg_wdata[1];
                        motor_enable  <= reg_wdata[4:2];
                        fault_clear   <= reg_wdata[8];
                        if (reg_wdata[21:16] != 6'd0)
                            deadtime_clks <= reg_wdata[21:16];
                    end
                    6'h02: begin m1_da <= reg_wdata[11:0]; m1_db <= reg_wdata[27:16]; end
                    6'h03: begin m1_dc <= reg_wdata[11:0]; end
                    6'h04: begin m2_da <= reg_wdata[11:0]; m2_db <= reg_wdata[27:16]; end
                    6'h05: begin m2_dc <= reg_wdata[11:0]; end
                    6'h06: begin m3_da <= reg_wdata[11:0]; m3_db <= reg_wdata[27:16]; end
                    6'h07: begin m3_dc <= reg_wdata[11:0]; end
                    6'h08: begin // 0x20 SPI_CMD
                        if (!spi_cmd_busy) begin
                            spi_cmd_wdata <= reg_wdata[10:0];
                            spi_cmd_addr  <= reg_wdata[14:11];
                            spi_cmd_rw    <= reg_wdata[15];
                            spi_cmd_drv   <= reg_wdata[17:16];
                            spi_cmd_req   <= 1'b1;
                        end
                    end
                    default: ;
                endcase
            end

            if (reg_re) begin
                case (reg_addr[7:2])
                    6'h00: reg_rdata <= {10'd0, deadtime_clks, 11'd0, motor_enable, pwm_global_en, mx_enable_req};
                    6'h01: reg_rdata <= {13'd0, m3_hall, 1'b0, m2_hall, 1'b0, m1_hall, 3'd0, (spi_cmd_req || spi_cmd_busy || spi_cmd_done), mx_nfault_n, fault_latched, drv_init_done, drv_ready};
                    6'h02: reg_rdata <= {4'd0, m1_db, 4'd0, m1_da};
                    6'h03: reg_rdata <= {20'd0, m1_dc};
                    6'h04: reg_rdata <= {4'd0, m2_db, 4'd0, m2_da};
                    6'h05: reg_rdata <= {20'd0, m2_dc};
                    6'h06: reg_rdata <= {4'd0, m3_db, 4'd0, m3_da};
                    6'h07: reg_rdata <= {20'd0, m3_dc};
                    6'h08: reg_rdata <= {(spi_cmd_req || spi_cmd_busy || spi_cmd_done), 20'd0, spi_last_rdata};
                    6'h09: reg_rdata <= {5'd0, m1_v2, 5'd0, m1_f1};
                    6'h0A: reg_rdata <= {5'd0, m2_v2, 5'd0, m2_f1};
                    6'h0B: reg_rdata <= {5'd0, m3_v2, 5'd0, m3_f1};
                    6'h0C: reg_rdata <= {4'd0, m1_sob_o, 4'd0, m1_soa_o};
                    6'h0D: reg_rdata <= {4'd0, adc1_aux[0], 4'd0, m1_soc_o};
                    6'h0E: reg_rdata <= {4'd0, m2_sob_o, 4'd0, m2_soa_o};
                    6'h0F: reg_rdata <= {4'd0, adc2_aux[0], 4'd0, m2_soc_o};
                    6'h10: reg_rdata <= {4'd0, m3_sob_o, 4'd0, m3_soa_o};
                    6'h11: reg_rdata <= {4'd0, adc3_aux[0], 4'd0, m3_soc_o};
                    6'h12: reg_rdata <= adc_sample_cnt_o;
                    6'h13: reg_rdata <= {5'd0, m1_csa, 5'd0, m1_ocp};
                    6'h14: reg_rdata <= {5'd0, m2_csa, 5'd0, m2_ocp};
                    6'h15: reg_rdata <= {5'd0, m3_csa, 5'd0, m3_ocp};
                    default: reg_rdata <= 32'd0;
                endcase
            end
        end
    end

endmodule
`default_nettype wire
