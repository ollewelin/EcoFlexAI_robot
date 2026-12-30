// =============================================================================
// imx219_i2c_ctrl.sv : Autonomous IMX219 I2C Initializer (128x128 RAW8 @ 100Hz)
// =============================================================================
// Pure SystemVerilog — zero CPU required.
// - Powers on CAM2 (CAM2_EN = 0, active-low N-MOSFET on T120F324 board)
// - Drives 100 kHz I2C to IMX219 (7-bit address 0x10 -> 8-bit write 0x20)
// - Programs centered 128x128 RAW8 Bayer ROI @ ~100 Hz (2-lane MIPI CSI-2)
// - After init, accepts live register write requests from TCP telemetry commands!
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module imx219_i2c_ctrl #(
    parameter int CLK_HZ   = 50_000_000,
    parameter bit SIM_FAST = 1'b0
) (
    input  wire         clk,
    input  wire         rst_n,

    // Physical CAM2 I2C & Enable pins
    output logic        cam_en_n,      // 0 = camera powered/enabled (active-low MOSFET)
    output logic        i2c_scl,       // Push-pull SCL (CAM2_SCL is output-only in peri.xml)
    output logic        i2c_sda_out,   // Always 0 (open-drain)
    output logic        i2c_sda_oe,    // 1 = pull SDA low, 0 = release (high-Z)
    input  wire         i2c_sda_in,

    // Live register write port (from TCP command processor)
    input  wire         ext_wr_req,
    input  wire [15:0]  ext_reg_addr,
    input  wire [7:0]   ext_reg_data,
    output logic        ext_wr_busy,

    // Status outputs (for telemetry)
    output logic        init_done,
    output logic [7:0]  i2c_ack_cnt,
    output logic [7:0]  i2c_nack_cnt
);

    localparam logic [7:0] IMX219_WR_ADDR = 8'h20; // 7-bit 0x10 << 1 | 0

    // 100 kHz I2C -> quarter-bit period = 2.5 us = 125 cycles @ 50 MHz
    localparam int QBIT_CYCLES    = SIM_FAST ? 2   : (CLK_HZ / 400_000);
    localparam int DLY_PWR_OFF    = SIM_FAST ? 10  : (CLK_HZ / 20);       // 50 ms reset
    localparam int DLY_PWR_SETTLE = SIM_FAST ? 20  : (CLK_HZ / 10);       // 100 ms settle
    localparam int DLY_INTER_REG  = SIM_FAST ? 4   : (CLK_HZ / 2000);     // 0.5 ms between writes
    localparam int DLY_PRE_STREAM = SIM_FAST ? 10  : (CLK_HZ / 100);      // 10 ms before stream start

    assign i2c_sda_out = 1'b0;

    // 2-FF sync for SDA input
    logic sda_in_s1, sda_in_s2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sda_in_s1 <= 1'b1;
            sda_in_s2 <= 1'b1;
        end else begin
            sda_in_s1 <= i2c_sda_in;
            sda_in_s2 <= sda_in_s1;
        end
    end

    // =========================================================================
    // IMX219 128x128 RAW8 @ 100 Hz Register ROM
    // =========================================================================
    localparam int NUM_REGS = 45;

    function automatic logic [23:0] get_init_reg(input logic [5:0] idx);
        case (idx)
            // 0: Standby
            6'd0:  return {16'h0100, 8'h00};
            // 1..6: Manufacturer access sequence
            6'd1:  return {16'h30EB, 8'h05};
            6'd2:  return {16'h30EB, 8'h0C};
            6'd3:  return {16'h300A, 8'hFF};
            6'd4:  return {16'h300B, 8'hFF};
            6'd5:  return {16'h30EB, 8'h05};
            6'd6:  return {16'h30EB, 8'h09};
            // 7..11: MIPI 2-lane, DPHY auto, disable embedded metadata, 24 MHz EXCK
            6'd7:  return {16'h0114, 8'h01}; // CSI_LANE_MODE = 2 lanes
            6'd8:  return {16'h0128, 8'h00}; // DPHY_CTRL = auto
            6'd9:  return {16'h012E, 8'h00}; // EMBEDDED_DATA_EN = off
            6'd10: return {16'h012A, 8'h18}; // EXCK_FREQ = 24.0 MHz
            6'd11: return {16'h012B, 8'h00};
            // 12..15: Frame & Line Timing for ~100 Hz (with VTPXCK_DIV=5, LINE_LENGTH=3448)
            // vt_pix_clk = 24/3*57/5 = 91.2 MHz (dual = 182.4 Mpix/s), line_rate = 52,900 Hz
            // FRM_LENGTH_A = 529 (0x0211) -> 100.0 Hz!
            6'd12: return {16'h0160, 8'h02}; // FRM_LENGTH_A_1
            6'd13: return {16'h0161, 8'h11}; // FRM_LENGTH_A_0 (529)
            6'd14: return {16'h0162, 8'h0D}; // LINE_LENGTH_A_1
            6'd15: return {16'h0163, 8'h78}; // LINE_LENGTH_A_0 (3448)
            // 16..27: Centered 256x256 sensor ROI with 2x2 analog binning -> crisp 128x128 RAW8 Bayer!
            // Even start coordinates preserve exact RGGB Bayer phase:
            // X: 1512..1767 (0x05E8..0x06E7), Y: 1104..1359 (0x0450..0x054F)
            6'd16: return {16'h0164, 8'h05}; // X_ADD_STA_A_1
            6'd17: return {16'h0165, 8'hE8}; // X_ADD_STA_A_0
            6'd18: return {16'h0166, 8'h06}; // X_ADD_END_A_1
            6'd19: return {16'h0167, 8'hE7}; // X_ADD_END_A_0
            6'd20: return {16'h0168, 8'h04}; // Y_ADD_STA_A_1
            6'd21: return {16'h0169, 8'h50}; // Y_ADD_STA_A_0
            6'd22: return {16'h016A, 8'h05}; // Y_ADD_END_A_1
            6'd23: return {16'h016B, 8'h4F}; // Y_ADD_END_A_0
            6'd24: return {16'h016C, 8'h00}; // X_OUTPUT_SIZE_A_1 (128 = 0x0080)
            6'd25: return {16'h016D, 8'h80}; // X_OUTPUT_SIZE_A_0
            6'd26: return {16'h016E, 8'h00}; // Y_OUTPUT_SIZE_A_1 (128 = 0x0080)
            6'd27: return {16'h016F, 8'h80}; // Y_OUTPUT_SIZE_A_0
            // 28..31: Increment & 2x2 Analog Binning
            6'd28: return {16'h0170, 8'h01}; // X_ODD_INC_A
            6'd29: return {16'h0171, 8'h01}; // Y_ODD_INC_A
            6'd30: return {16'h0174, 8'h01}; // BINNING_MODE_H_A = 2x2 binning
            6'd31: return {16'h0175, 8'h01}; // BINNING_MODE_V_A = 2x2 binning
            // 32..33: CSI Data Format = RAW8
            6'd32: return {16'h018C, 8'h08};
            6'd33: return {16'h018D, 8'h08};
            // 34..43: PLL (OPPXCK_DIV = 0x08 matches RAW8! Fixes 64-pixel line-FIFO wrap!)
            6'd34: return {16'h0301, 8'h05}; // VTPXCK_DIV = 5 (datasheet RAW8)
            6'd35: return {16'h0303, 8'h01}; // VTSYCK_DIV
            6'd36: return {16'h0304, 8'h03}; // PREPLLCK_VT_DIV
            6'd37: return {16'h0305, 8'h03}; // PREPLLCK_OP_DIV
            6'd38: return {16'h0306, 8'h00}; // PLL_VT_MPY_1
            6'd39: return {16'h0307, 8'h39}; // PLL_VT_MPY_0
            6'd40: return {16'h0309, 8'h08}; // OPPXCK_DIV = 8 (CRITICAL: matches RAW8!)
            6'd41: return {16'h030B, 8'h01}; // OPSYCK_DIV
            6'd42: return {16'h030C, 8'h00}; // PLL_OP_MPY_1
            6'd43: return {16'h030D, 8'h72}; // PLL_OP_MPY_0
            // 44..50: Exposure, Gain, Orientation, Stream Start, TP Off
            default: return {16'h0100, 8'h01};
        endcase
    endfunction

    // Full 52-entry ROM including exposure/gain/stream start
    localparam int TOTAL_INIT_REGS = 52;
    function automatic logic [23:0] get_rom_entry(input logic [5:0] idx);
        if (idx < 6'd44) begin
            return get_init_reg(idx);
        end else begin
            case (idx)
                6'd44: return {16'h015A, 8'h02}; // COARSE_INTEGRATION_TIME_1 (520 = 0x0208 <= 529-4)
                6'd45: return {16'h015B, 8'h08}; // COARSE_INTEGRATION_TIME_0
                6'd46: return {16'h0157, 8'hC8}; // ANA_GAIN_GLOBAL_A
                6'd47: return {16'h0158, 8'h02}; // DIG_GAIN_GLOBAL_A_1
                6'd48: return {16'h0159, 8'h00}; // DIG_GAIN_GLOBAL_A_0
                6'd49: return {16'h0172, 8'h00}; // IMG_ORIENTATION_A
                6'd50: return {16'h0100, 8'h01}; // MODE_SELECT = STREAMING!
                6'd51: return {16'h0601, 8'h00}; // TP_MODE_0 = OFF
                default: return {16'h0100, 8'h01};
            endcase
        end
    endfunction

    // =========================================================================
    // Low-level 4-Byte I2C Write Engine: START + ADDR + REG_H + REG_L + DATA + STOP
    // =========================================================================
    typedef enum logic [3:0] {
        I2C_IDLE,
        I2C_START_A,
        I2C_START_B,
        I2C_BIT_LOW,
        I2C_BIT_HIGH1,
        I2C_BIT_HIGH2,
        I2C_BIT_FALL,
        I2C_STOP_A,
        I2C_STOP_B,
        I2C_STOP_C
    } i2c_st_t;

    i2c_st_t     i2c_st;
    logic        i2c_start_req;
    logic [15:0] i2c_reg_addr;
    logic [7:0]  i2c_reg_data;
    logic        i2c_busy;
    logic        i2c_done;
    logic        i2c_nack_seen;

    logic [7:0]  i2c_bytes [0:3];
    logic [1:0]  byte_idx;
    logic [3:0]  bit_idx;   // 0..7 data MSB first, 8 = ACK slot
    logic [15:0] qcnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            i2c_st        <= I2C_IDLE;
            i2c_scl       <= 1'b1;
            i2c_sda_oe    <= 1'b0;
            i2c_busy      <= 1'b0;
            i2c_done      <= 1'b0;
            i2c_nack_seen <= 1'b0;
            byte_idx      <= 2'd0;
            bit_idx       <= 4'd0;
            qcnt          <= 16'd0;
        end else begin
            i2c_done <= 1'b0;
            case (i2c_st)
                I2C_IDLE: begin
                    i2c_scl    <= 1'b1;
                    i2c_sda_oe <= 1'b0;
                    i2c_busy   <= 1'b0;
                    if (i2c_start_req) begin
                        i2c_bytes[0]  <= IMX219_WR_ADDR;
                        i2c_bytes[1]  <= i2c_reg_addr[15:8];
                        i2c_bytes[2]  <= i2c_reg_addr[7:0];
                        i2c_bytes[3]  <= i2c_reg_data;
                        byte_idx      <= 2'd0;
                        bit_idx       <= 4'd0;
                        i2c_nack_seen <= 1'b0;
                        i2c_busy      <= 1'b1;
                        qcnt          <= 16'd0;
                        i2c_st        <= I2C_START_A;
                    end
                end

                I2C_START_A: begin
                    // SDA goes LOW while SCL is HIGH
                    i2c_scl    <= 1'b1;
                    i2c_sda_oe <= 1'b1;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        i2c_st <= I2C_START_B;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_START_B: begin
                    // Pull SCL LOW
                    i2c_scl    <= 1'b0;
                    i2c_sda_oe <= 1'b1;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        i2c_st <= I2C_BIT_LOW;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_BIT_LOW: begin
                    i2c_scl <= 1'b0;
                    if (bit_idx < 4'd8) begin
                        // Open-drain: drive OE=1 for bit=0, OE=0 (release) for bit=1
                        i2c_sda_oe <= ~i2c_bytes[byte_idx][7 - bit_idx[2:0]];
                    end else begin
                        // ACK slot: release SDA for slave
                        i2c_sda_oe <= 1'b0;
                    end
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        i2c_st <= I2C_BIT_HIGH1;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_BIT_HIGH1: begin
                    i2c_scl <= 1'b1;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        if (bit_idx == 4'd8 && sda_in_s2 == 1'b1) begin
                            i2c_nack_seen <= 1'b1;
                        end
                        i2c_st <= I2C_BIT_HIGH2;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_BIT_HIGH2: begin
                    i2c_scl <= 1'b1;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        i2c_st <= I2C_BIT_FALL;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_BIT_FALL: begin
                    i2c_scl <= 1'b0;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt <= 16'd0;
                        if (bit_idx == 4'd8) begin
                            bit_idx <= 4'd0;
                            if (byte_idx == 2'd3) begin
                                i2c_st <= I2C_STOP_A;
                            end else begin
                                byte_idx <= byte_idx + 2'd1;
                                i2c_st   <= I2C_BIT_LOW;
                            end
                        end else begin
                            bit_idx <= bit_idx + 4'd1;
                            i2c_st  <= I2C_BIT_LOW;
                        end
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_STOP_A: begin
                    i2c_scl    <= 1'b0;
                    i2c_sda_oe <= 1'b1; // pull SDA low before SCL rises
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        i2c_st <= I2C_STOP_B;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_STOP_B: begin
                    i2c_scl    <= 1'b1;
                    i2c_sda_oe <= 1'b1;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt   <= 16'd0;
                        i2c_st <= I2C_STOP_C;
                    end else qcnt <= qcnt + 16'd1;
                end

                I2C_STOP_C: begin
                    // Release SDA while SCL is HIGH -> STOP condition
                    i2c_scl    <= 1'b1;
                    i2c_sda_oe <= 1'b0;
                    if (qcnt >= QBIT_CYCLES) begin
                        qcnt     <= 16'd0;
                        i2c_busy <= 1'b0;
                        i2c_done <= 1'b1;
                        i2c_st   <= I2C_IDLE;
                    end else qcnt <= qcnt + 16'd1;
                end

                default: i2c_st <= I2C_IDLE;
            endcase
        end
    end

    // =========================================================================
    // High-Level Camera Init & Live Register Write Sequencer
    // =========================================================================
    typedef enum logic [2:0] {
        CAM_PWR_OFF,
        CAM_PWR_SETTLE,
        CAM_SEND_REG,
        CAM_WAIT_REG,
        CAM_INTER_DELAY,
        CAM_READY,
        CAM_EXT_WAIT
    } cam_st_t;

    cam_st_t     cam_st;
    logic [25:0] cam_timer;
    logic [5:0]  rom_idx;

    assign ext_wr_busy = (cam_st != CAM_READY);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cam_st        <= CAM_PWR_OFF;
            cam_en_n      <= 1'b1; // Power off during brief reset pulse
            cam_timer     <= 26'd0;
            rom_idx       <= 6'd0;
            init_done     <= 1'b0;
            i2c_ack_cnt   <= 8'd0;
            i2c_nack_cnt  <= 8'd0;
            i2c_start_req <= 1'b0;
            i2c_reg_addr  <= 16'h0000;
            i2c_reg_data  <= 8'h00;
        end else begin
            i2c_start_req <= 1'b0;

            case (cam_st)
                CAM_PWR_OFF: begin
                    cam_en_n <= 1'b1;
                    if (cam_timer >= DLY_PWR_OFF) begin
                        cam_timer <= 26'd0;
                        cam_en_n  <= 1'b0; // Enable camera power/XCLR
                        cam_st    <= CAM_PWR_SETTLE;
                    end else begin
                        cam_timer <= cam_timer + 26'd1;
                    end
                end

                CAM_PWR_SETTLE: begin
                    cam_en_n <= 1'b0;
                    if (cam_timer >= DLY_PWR_SETTLE) begin
                        cam_timer <= 26'd0;
                        rom_idx   <= 6'd0;
                        cam_st    <= CAM_SEND_REG;
                    end else begin
                        cam_timer <= cam_timer + 26'd1;
                    end
                end

                CAM_SEND_REG: begin
                    logic [23:0] entry;
                    entry         = get_rom_entry(rom_idx);
                    i2c_reg_addr  <= entry[23:8];
                    i2c_reg_data  <= entry[7:0];
                    i2c_start_req <= 1'b1;
                    cam_st        <= CAM_WAIT_REG;
                end

                CAM_WAIT_REG: begin
                    if (i2c_done) begin
                        if (i2c_nack_seen) begin
                            if (i2c_nack_cnt != 8'hFF) i2c_nack_cnt <= i2c_nack_cnt + 8'd1;
                        end else begin
                            if (i2c_ack_cnt != 8'hFF) i2c_ack_cnt <= i2c_ack_cnt + 8'd1;
                        end
                        cam_timer <= 26'd0;
                        cam_st    <= CAM_INTER_DELAY;
                    end
                end

                CAM_INTER_DELAY: begin
                    // Extra 10 ms settle right before mode_select = 0x01 (entry 50)
                    int target_dly;
                    target_dly = (rom_idx == 6'd49) ? DLY_PRE_STREAM : DLY_INTER_REG;
                    if (cam_timer >= target_dly) begin
                        cam_timer <= 26'd0;
                        if (rom_idx + 6'd1 >= TOTAL_INIT_REGS) begin
                            init_done <= 1'b1;
                            cam_st    <= CAM_READY;
                        end else begin
                            rom_idx <= rom_idx + 6'd1;
                            cam_st  <= CAM_SEND_REG;
                        end
                    end else begin
                        cam_timer <= cam_timer + 26'd1;
                    end
                end

                CAM_READY: begin
                    cam_en_n <= 1'b0;
                    if (ext_wr_req) begin
                        i2c_reg_addr  <= ext_reg_addr;
                        i2c_reg_data  <= ext_reg_data;
                        i2c_start_req <= 1'b1;
                        cam_st        <= CAM_EXT_WAIT;
                    end
                end

                CAM_EXT_WAIT: begin
                    if (i2c_done) begin
                        if (i2c_nack_seen) begin
                            if (i2c_nack_cnt != 8'hFF) i2c_nack_cnt <= i2c_nack_cnt + 8'd1;
                        end else begin
                            if (i2c_ack_cnt != 8'hFF) i2c_ack_cnt <= i2c_ack_cnt + 8'd1;
                        end
                        cam_st <= CAM_READY;
                    end
                end

                default: cam_st <= CAM_PWR_OFF;
            endcase
        end
    end

endmodule
`default_nettype wire
