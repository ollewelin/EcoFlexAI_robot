// =============================================================================
// ecoflex_app.sv : Dual-Camera (CAM2 + CAM3) TCP Telemetry & 100Hz UDP Video
// =============================================================================
// Control & Telemetry over TCP port 5000 (fixed 4-byte commands PC -> FPGA):
//   "STAT" (53 54 41 54) : Send 72-byte Telemetry Reply (8B hdr + 64B payload)
//   "VON!" (56 4F 4E 21) : Enable dual 128x128 RAW8 100Hz UDP video (port 5002)
//   "VOFF" (56 4F 46 46) : Stop video streaming
//   "TPON" (54 50 4F 4E) : Enable synthetic Bayer color test pattern (both cams)
//   "TPOF" (54 50 4F 46) : Disable test pattern (live IMX219 MIPI cameras)
//   "LEDx" (4C 45 44 xx) : Set debug LED/flag mask = xx
//   "C" + reg_hi + reg_lo + val : Live CAM2 (MIPI_RX0) I2C register write
//   "D" + reg_hi + reg_lo + val : Live CAM3 (MIPI_RX1) I2C register write
//
// High-Speed Dual-Camera Video over UDP port 5002 (16 chunks/frame):
//   Chunk size: 16-byte header + 1024-byte RAW8 pixels = 1040 bytes UDP payload
//   Header (little-endian):
//     [0..1]   "EV" magic (0x45, 0x56)
//     [2]      cam_id (0 = CAM2, 1 = CAM3)
//     [3]      flags  (bit0 = test_pattern_en)
//     [4..5]   frame_seq (u16)
//     [6]      chunk_idx (0..15)
//     [7]      total_chunks (16)
//     [8..11]  timestamp_us (u32 hardware microsecond counter!)
//     [12..13] payload_len (1024)
//     [14..15] reserved (0)
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module ecoflex_app #(
    parameter int CLK_HZ   = 50_000_000,
    parameter bit SIM_FAST = 1'b0
) (
    input  wire         clk,
    input  wire         rst_n,

    // TCP Control & Telemetry Stream (port 5000)
    input  wire         tcp_connected,
    input  wire         tcp_rx_valid,
    input  wire [7:0]   tcp_rx_data,
    output logic        tcp_tx_valid,
    output logic [7:0]  tcp_tx_data,
    output logic        tcp_tx_flush,
    input  wire         tcp_tx_ready,

    // High-Speed UDP Video TX Stream (port 5002)
    output logic        udp_tx_req,
    output logic [10:0] udp_tx_len,
    input  wire         udp_tx_grant,
    input  wire [10:0]  udp_tx_idx,
    output logic [7:0]  udp_tx_data,

    // Camera 0 (CAM2 / MIPI_RX0) Frame Interface
    input  wire         cam0_frame_ready,
    input  wire [15:0]  cam0_frame_seq,
    output logic        cam0_frame_ack,
    output logic [13:0] cam0_rd_addr,
    input  wire [7:0]   cam0_rd_data,

    // Camera 1 (CAM3 / MIPI_RX1) Frame Interface
    input  wire         cam1_frame_ready,
    input  wire [15:0]  cam1_frame_seq,
    output logic        cam1_frame_ack,
    output logic [13:0] cam1_rd_addr,
    input  wire [7:0]   cam1_rd_data,

    // Live I2C Register Write Ports
    output logic        cam0_i2c_wr_req,
    output logic [15:0] cam0_i2c_reg_addr,
    output logic [7:0]  cam0_i2c_reg_data,
    input  wire         cam0_i2c_wr_busy,

    output logic        cam1_i2c_wr_req,
    output logic [15:0] cam1_i2c_reg_addr,
    output logic [7:0]  cam1_i2c_reg_data,
    input  wire         cam1_i2c_wr_busy,

    // Control Outputs
    output logic        test_pattern_en,
    output logic [7:0]  led_ctrl,

    // Telemetry Inputs
    input  wire         phy_init_done,
    input  wire [4:0]   phy_addr,
    input  wire         phy_link_up,
    input  wire [1:0]   phy_speed,
    input  wire         phy_duplex,
    input  wire [15:0]  phy_bmsr,
    input  wire [15:0]  phy_physr,
    input  wire [31:0]  eth_tx_frames,
    input  wire [31:0]  eth_rx_frames,
    input  wire [31:0]  eth_rx_crc_err,
    input  wire [31:0]  tcp_tx_bytes,
    input  wire [31:0]  tcp_rx_bytes,
    input  wire [15:0]  tcp_rtx_cnt,

    input  wire         cam0_init_done,
    input  wire [7:0]   cam0_i2c_acks,
    input  wire [7:0]   cam0_i2c_nacks,
    input  wire [31:0]  cam0_frame_cnt,
    input  wire [15:0]  cam0_fps,
    input  wire [15:0]  cam0_last_lines,
    input  wire [17:0]  cam0_mipi_err,

    input  wire         cam1_init_done,
    input  wire [7:0]   cam1_i2c_acks,
    input  wire [7:0]   cam1_i2c_nacks,
    input  wire [31:0]  cam1_frame_cnt,
    input  wire [15:0]  cam1_fps,
    input  wire [15:0]  cam1_last_lines,
    input  wire [17:0]  cam1_mipi_err,

    // FOC Motor Subsystem Control & Live Telemetry Bridge
    output logic        foc_reg_we,
    output logic [7:0]  foc_reg_addr,
    output logic [31:0] foc_reg_wdata,
    input  wire [7:0]   foc_motor_status,
    input  wire [10:0]  foc_m1_fault1, foc_m2_fault1, foc_m3_fault1,
    input  wire [10:0]  foc_m1_ocp,    foc_m2_ocp,    foc_m3_ocp,
    input  wire [10:0]  foc_m1_csa,    foc_m2_csa,    foc_m3_csa,
    input  wire [10:0]  foc_spi_last_rdata,
    input  wire [11:0]  foc_m1_soa, foc_m1_sob, foc_m1_soc,
    input  wire [11:0]  foc_m2_soa, foc_m2_sob, foc_m2_soc,
    input  wire [11:0]  foc_m3_soa, foc_m3_sob, foc_m3_soc,
    input  wire [31:0]  foc_adc_cnt
);

    localparam logic [31:0] HW_VERSION = 32'h0002_0001; // EcoFlexAI T120 v2.1 Dual-Cam 100Hz UDP+TCP
    localparam int US_CYCLES = SIM_FAST ? 1 : (CLK_HZ / 1_000_000); // 50 cycles = 1 us
    localparam int MS_CYCLES = SIM_FAST ? 50 : (CLK_HZ / 1000);

    // Hardware microsecond timestamp & uptime ms
    logic [7:0]  us_div;
    logic [31:0] ts_us;
    logic [15:0] ms_div;
    logic [31:0] uptime_ms;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            us_div    <= 8'd0;
            ts_us     <= 32'd0;
            ms_div    <= 16'd0;
            uptime_ms <= 32'd0;
        end else begin
            if (us_div >= US_CYCLES - 1) begin
                us_div <= 8'd0;
                ts_us  <= ts_us + 32'd1;
            end else begin
                us_div <= us_div + 8'd1;
            end

            if (ms_div >= MS_CYCLES - 1) begin
                ms_div    <= 16'd0;
                uptime_ms <= uptime_ms + 32'd1;
            end else begin
                ms_div <= ms_div + 16'd1;
            end
        end
    end

    // =========================================================================
    // TCP Command Receiver (4-byte fixed commands)
    // =========================================================================
    logic [7:0]  cmd_buf [0:3];
    logic [1:0]  cmd_cnt;
    logic        stream_en;
    logic        pend_stat_reply;
    logic        pend_msta_reply;
    logic [15:0] stat_seq;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_cnt           <= 2'd0;
            stream_en         <= 1'b0;
            test_pattern_en   <= 1'b0;
            led_ctrl          <= 8'h01;
            pend_stat_reply   <= 1'b0;
            pend_msta_reply   <= 1'b0;
            stat_seq          <= 16'd0;
            cam0_i2c_wr_req   <= 1'b0;
            cam0_i2c_reg_addr <= 16'd0;
            cam0_i2c_reg_data <= 8'd0;
            cam1_i2c_wr_req   <= 1'b0;
            cam1_i2c_reg_addr <= 16'd0;
            cam1_i2c_reg_data <= 8'd0;
            foc_reg_we        <= 1'b0;
            foc_reg_addr      <= 8'd0;
            foc_reg_wdata     <= 32'd0;
        end else begin
            cam0_i2c_wr_req <= 1'b0;
            cam1_i2c_wr_req <= 1'b0;
            foc_reg_we      <= 1'b0;

            if (!tcp_connected) begin
                cmd_cnt         <= 2'd0;
                stream_en       <= 1'b0;
                pend_stat_reply <= 1'b0;
                pend_msta_reply <= 1'b0;
            end else begin
                if (tx_st == TX_STAT_SEND && tx_idx == 7'd0 && tcp_tx_ready) begin
                    pend_stat_reply <= 1'b0;
                end
                if (tx_st == TX_MSTA_SEND && tx_idx == 7'd0 && tcp_tx_ready) begin
                    pend_msta_reply <= 1'b0;
                end

                if (tcp_rx_valid) begin
                    if (cmd_cnt < 2'd3) begin
                        cmd_buf[cmd_cnt] <= tcp_rx_data;
                        cmd_cnt          <= cmd_cnt + 2'd1;
                    end else begin
                        logic [7:0] b0, b1, b2, b3;
                        b0 = cmd_buf[0];
                        b1 = cmd_buf[1];
                        b2 = cmd_buf[2];
                        b3 = tcp_rx_data;
                        cmd_cnt <= 2'd0;

                        if (b0 == "S" && b1 == "T" && b2 == "A" && b3 == "T") begin
                            pend_stat_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "V" && b1 == "O" && b2 == "N" && b3 == "!") begin
                            stream_en <= 1'b1;
                        end else if (b0 == "V" && b1 == "O" && b2 == "F" && b3 == "F") begin
                            stream_en <= 1'b0;
                        end else if (b0 == "T" && b1 == "P" && b2 == "O" && b3 == "N") begin
                            test_pattern_en <= 1'b1;
                        end else if (b0 == "T" && b1 == "P" && b2 == "O" && b3 == "F") begin
                            test_pattern_en <= 1'b0;
                        end else if (b0 == "L" && b1 == "E" && b2 == "D") begin
                            led_ctrl        <= b3;
                            pend_stat_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "C") begin
                            if (!cam0_i2c_wr_busy) begin
                                cam0_i2c_reg_addr <= {b1, b2};
                                cam0_i2c_reg_data <= b3;
                                cam0_i2c_wr_req   <= 1'b1;
                            end
                            pend_stat_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "D") begin
                            if (!cam1_i2c_wr_busy) begin
                                cam1_i2c_reg_addr <= {b1, b2};
                                cam1_i2c_reg_data <= b3;
                                cam1_i2c_wr_req   <= 1'b1;
                            end
                            pend_stat_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "M" && b1 == "S" && b2 == "T" && b3 == "A") begin
                            pend_msta_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "M" && b1 == "E" && b2 == "N" && b3 == "1") begin
                            // Wake DRV8304 x3 & auto-init (PWM remains OFF!)
                            foc_reg_we      <= 1'b1;
                            foc_reg_addr    <= 8'h00;
                            foc_reg_wdata   <= 32'h0012_0001; // dt=18 (360ns), mx_en=1, pwm_en=0
                            pend_msta_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "M" && b1 == "E" && b2 == "N" && b3 == "0") begin
                            // Emergency Stop: MX_ENABLE=0, PWM=0, all 18 gates=0
                            foc_reg_we      <= 1'b1;
                            foc_reg_addr    <= 8'h00;
                            foc_reg_wdata   <= 32'h0000_0000;
                            pend_msta_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "M" && b1 == "C" && b2 == "L" && b3 == "R") begin
                            foc_reg_we      <= 1'b1;
                            foc_reg_addr    <= 8'h00;
                            foc_reg_wdata   <= 32'h0012_0101; // fault_clear pulse + mx_en=1
                            pend_msta_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end else if (b0 == "S") begin
                            // Raw DRV8304 SPI: b1={drv[1:0], rw, addr[3:0]}, {b2[2:0],b3}=data[10:0]
                            foc_reg_we      <= 1'b1;
                            foc_reg_addr    <= 8'h20;
                            foc_reg_wdata   <= {14'd0, b1[6:5], b1[4], b1[3:0], b2[2:0], b3};
                            pend_msta_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end
                    end
                end
            end
        end
    end

    // =========================================================================
    // TCP Telemetry Reply FSM (8B hdr + 64B payload = 72 bytes)
    // =========================================================================
    logic [7:0] stat_pkt [0:71];
    typedef enum logic [1:0] { TX_IDLE, TX_STAT_SEND, TX_MSTA_SEND } tx_st_t;
    tx_st_t     tx_st;
    logic [6:0] tx_idx;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st        <= TX_IDLE;
            tx_idx       <= 7'd0;
            tcp_tx_valid <= 1'b0;
            tcp_tx_data  <= 8'h00;
            tcp_tx_flush <= 1'b0;
        end else begin
            tcp_tx_valid <= 1'b0;
            tcp_tx_flush <= 1'b0;

            if (!tcp_connected) begin
                tx_st <= TX_IDLE;
            end else begin
                case (tx_st)
                    TX_IDLE: begin
                        if (pend_stat_reply) begin
                            stat_pkt[0]  <= "E";
                            stat_pkt[1]  <= "F";
                            stat_pkt[2]  <= 8'h01; // Type = Telemetry
                            stat_pkt[3]  <= {3'b0, cam1_init_done, cam0_init_done, test_pattern_en, stream_en, phy_link_up};
                            stat_pkt[4]  <= stat_seq[7:0];
                            stat_pkt[5]  <= stat_seq[15:8];
                            stat_pkt[6]  <= 8'd64; // 64-byte dual-cam telemetry payload
                            stat_pkt[7]  <= 8'd0;
                            // [0..3] uptime_ms
                            stat_pkt[8]  <= uptime_ms[7:0];
                            stat_pkt[9]  <= uptime_ms[15:8];
                            stat_pkt[10] <= uptime_ms[23:16];
                            stat_pkt[11] <= uptime_ms[31:24];
                            // [4..7] phy_bmsr, phy_physr
                            stat_pkt[12] <= phy_bmsr[7:0];
                            stat_pkt[13] <= phy_bmsr[15:8];
                            stat_pkt[14] <= phy_physr[7:0];
                            stat_pkt[15] <= phy_physr[15:8];
                            // [8..11] phy_flags, phy_addr, cam0_acks, cam0_nacks
                            stat_pkt[16] <= {phy_link_up, phy_init_done, phy_duplex, phy_speed, 3'b0};
                            stat_pkt[17] <= {3'b0, phy_addr};
                            stat_pkt[18] <= cam0_i2c_acks;
                            stat_pkt[19] <= cam0_i2c_nacks;
                            // [12..15] eth_tx_frames
                            stat_pkt[20] <= eth_tx_frames[7:0];
                            stat_pkt[21] <= eth_tx_frames[15:8];
                            stat_pkt[22] <= eth_tx_frames[23:16];
                            stat_pkt[23] <= eth_tx_frames[31:24];
                            // [16..19] eth_rx_frames
                            stat_pkt[24] <= eth_rx_frames[7:0];
                            stat_pkt[25] <= eth_rx_frames[15:8];
                            stat_pkt[26] <= eth_rx_frames[23:16];
                            stat_pkt[27] <= eth_rx_frames[31:24];
                            // [20..23] eth_rx_crc_err
                            stat_pkt[28] <= eth_rx_crc_err[7:0];
                            stat_pkt[29] <= eth_rx_crc_err[15:8];
                            stat_pkt[30] <= eth_rx_crc_err[23:16];
                            stat_pkt[31] <= eth_rx_crc_err[31:24];
                            // [24..27] cam0_frame_cnt
                            stat_pkt[32] <= cam0_frame_cnt[7:0];
                            stat_pkt[33] <= cam0_frame_cnt[15:8];
                            stat_pkt[34] <= cam0_frame_cnt[23:16];
                            stat_pkt[35] <= cam0_frame_cnt[31:24];
                            // [28..31] cam0_fps, cam0_last_lines
                            stat_pkt[36] <= cam0_fps[7:0];
                            stat_pkt[37] <= cam0_fps[15:8];
                            stat_pkt[38] <= cam0_last_lines[7:0];
                            stat_pkt[39] <= cam0_last_lines[15:8];
                            // [32..35] cam0_mipi_err, led_ctrl
                            stat_pkt[40] <= cam0_mipi_err[7:0];
                            stat_pkt[41] <= cam0_mipi_err[15:8];
                            stat_pkt[42] <= {6'b0, cam0_mipi_err[17:16]};
                            stat_pkt[43] <= led_ctrl;
                            // [36..39] cam1_i2c_acks, cam1_i2c_nacks, cam1_fps
                            stat_pkt[44] <= cam1_i2c_acks;
                            stat_pkt[45] <= cam1_i2c_nacks;
                            stat_pkt[46] <= cam1_fps[7:0];
                            stat_pkt[47] <= cam1_fps[15:8];
                            // [40..43] cam1_frame_cnt
                            stat_pkt[48] <= cam1_frame_cnt[7:0];
                            stat_pkt[49] <= cam1_frame_cnt[15:8];
                            stat_pkt[50] <= cam1_frame_cnt[23:16];
                            stat_pkt[51] <= cam1_frame_cnt[31:24];
                            // [44..47] cam1_last_lines, cam1_mipi_err[15:0]
                            stat_pkt[52] <= cam1_last_lines[7:0];
                            stat_pkt[53] <= cam1_last_lines[15:8];
                            stat_pkt[54] <= cam1_mipi_err[7:0];
                            stat_pkt[55] <= cam1_mipi_err[15:8];
                            // [48..51] HW_VERSION
                            stat_pkt[56] <= HW_VERSION[7:0];
                            stat_pkt[57] <= HW_VERSION[15:8];
                            stat_pkt[58] <= HW_VERSION[23:16];
                            stat_pkt[59] <= HW_VERSION[31:24];
                            // [52..55] ts_us
                            stat_pkt[60] <= ts_us[7:0];
                            stat_pkt[61] <= ts_us[15:8];
                            stat_pkt[62] <= ts_us[23:16];
                            stat_pkt[63] <= ts_us[31:24];
                            // [56..59] tcp_rtx_cnt, flags
                            stat_pkt[64] <= tcp_rtx_cnt[7:0];
                            stat_pkt[65] <= tcp_rtx_cnt[15:8];
                            stat_pkt[66] <= {6'b0, test_pattern_en, stream_en};
                            stat_pkt[67] <= {6'b0, cam1_init_done, cam0_init_done};
                            // [60..63] tcp_tx_bytes
                            stat_pkt[68] <= tcp_tx_bytes[7:0];
                            stat_pkt[69] <= tcp_tx_bytes[15:8];
                            stat_pkt[70] <= tcp_tx_bytes[23:16];
                            stat_pkt[71] <= tcp_tx_bytes[31:24];

                            tx_idx <= 7'd0;
                            tx_st  <= TX_STAT_SEND;
                        end else if (pend_msta_reply) begin
                            // 8B hdr + 48B motor telemetry = 56 bytes ("EF", type 0x02)
                            stat_pkt[0]  <= "E";
                            stat_pkt[1]  <= "F";
                            stat_pkt[2]  <= 8'h02; // Type = FOC Motor Telemetry
                            stat_pkt[3]  <= foc_motor_status;
                            stat_pkt[4]  <= stat_seq[7:0];
                            stat_pkt[5]  <= stat_seq[15:8];
                            stat_pkt[6]  <= 8'd48;
                            stat_pkt[7]  <= 8'd0;
                            // [0..5] M1/M2/M3 FAULT_STATUS_1 (11-bit each in u16)
                            stat_pkt[8]  <= foc_m1_fault1[7:0]; stat_pkt[9]  <= {5'd0, foc_m1_fault1[10:8]};
                            stat_pkt[10] <= foc_m2_fault1[7:0]; stat_pkt[11] <= {5'd0, foc_m2_fault1[10:8]};
                            stat_pkt[12] <= foc_m3_fault1[7:0]; stat_pkt[13] <= {5'd0, foc_m3_fault1[10:8]};
                            // [6..11] M1/M2/M3 OCP_CTRL (0x05 readback, expect 0x0345!)
                            stat_pkt[14] <= foc_m1_ocp[7:0];    stat_pkt[15] <= {5'd0, foc_m1_ocp[10:8]};
                            stat_pkt[16] <= foc_m2_ocp[7:0];    stat_pkt[17] <= {5'd0, foc_m2_ocp[10:8]};
                            stat_pkt[18] <= foc_m3_ocp[7:0];    stat_pkt[19] <= {5'd0, foc_m3_ocp[10:8]};
                            // [12..29] 9x 12-bit MCP3208 Phase Currents (SOA/SOB/SOC)
                            stat_pkt[20] <= foc_m1_soa[7:0];    stat_pkt[21] <= {4'd0, foc_m1_soa[11:8]};
                            stat_pkt[22] <= foc_m1_sob[7:0];    stat_pkt[23] <= {4'd0, foc_m1_sob[11:8]};
                            stat_pkt[24] <= foc_m1_soc[7:0];    stat_pkt[25] <= {4'd0, foc_m1_soc[11:8]};
                            stat_pkt[26] <= foc_m2_soa[7:0];    stat_pkt[27] <= {4'd0, foc_m2_soa[11:8]};
                            stat_pkt[28] <= foc_m2_sob[7:0];    stat_pkt[29] <= {4'd0, foc_m2_sob[11:8]};
                            stat_pkt[30] <= foc_m2_soc[7:0];    stat_pkt[31] <= {4'd0, foc_m2_soc[11:8]};
                            stat_pkt[32] <= foc_m3_soa[7:0];    stat_pkt[33] <= {4'd0, foc_m3_soa[11:8]};
                            stat_pkt[34] <= foc_m3_sob[7:0];    stat_pkt[35] <= {4'd0, foc_m3_sob[11:8]};
                            stat_pkt[36] <= foc_m3_soc[7:0];    stat_pkt[37] <= {4'd0, foc_m3_soc[11:8]};
                            // [30..33] 20 kHz ADC sample counter
                            stat_pkt[38] <= foc_adc_cnt[7:0];
                            stat_pkt[39] <= foc_adc_cnt[15:8];
                            stat_pkt[40] <= foc_adc_cnt[23:16];
                            stat_pkt[41] <= foc_adc_cnt[31:24];
                            // [34..37] uptime_ms
                            stat_pkt[42] <= uptime_ms[7:0];
                            stat_pkt[43] <= uptime_ms[15:8];
                            stat_pkt[44] <= uptime_ms[23:16];
                            stat_pkt[45] <= uptime_ms[31:24];
                            // [38..43] M1/M2/M3 CSA_CTRL (0x06 readback, expect 0x0283!)
                            stat_pkt[46] <= foc_m1_csa[7:0];    stat_pkt[47] <= {5'd0, foc_m1_csa[10:8]};
                            stat_pkt[48] <= foc_m2_csa[7:0];    stat_pkt[49] <= {5'd0, foc_m2_csa[10:8]};
                            stat_pkt[50] <= foc_m3_csa[7:0];    stat_pkt[51] <= {5'd0, foc_m3_csa[10:8]};
                            // [44..47] last on-demand SPI rdata + reserved
                            stat_pkt[52] <= foc_spi_last_rdata[7:0];
                            stat_pkt[53] <= {5'd0, foc_spi_last_rdata[10:8]};
                            stat_pkt[54] <= 8'h00;
                            stat_pkt[55] <= 8'h00;

                            tx_idx <= 7'd0;
                            tx_st  <= TX_MSTA_SEND;
                        end
                    end

                    TX_STAT_SEND: begin
                        if (tcp_tx_ready) begin
                            tcp_tx_valid <= 1'b1;
                            tcp_tx_data  <= stat_pkt[tx_idx];
                            if (tx_idx == 7'd71) begin
                                tcp_tx_flush <= 1'b1;
                                tx_st        <= TX_IDLE;
                            end else begin
                                tx_idx <= tx_idx + 7'd1;
                            end
                        end
                    end

                    TX_MSTA_SEND: begin
                        if (tcp_tx_ready) begin
                            tcp_tx_valid <= 1'b1;
                            tcp_tx_data  <= stat_pkt[tx_idx];
                            if (tx_idx == 7'd55) begin
                                tcp_tx_flush <= 1'b1;
                                tx_st        <= TX_IDLE;
                            end else begin
                                tx_idx <= tx_idx + 7'd1;
                            end
                        end
                    end
                endcase
            end
        end
    end

    // =========================================================================
    // High-Speed Dual-Camera UDP Video Scheduler (round-robin CAM2 / CAM3)
    // =========================================================================
    typedef enum logic [1:0] {
        U_IDLE     = 2'd0,
        U_WAIT_GNT = 2'd1,
        U_SENDING  = 2'd2,
        U_ACK_WAIT = 2'd3
    } udp_st_t;

    udp_st_t     u_st;
    logic        active_cam;     // 0 = CAM2, 1 = CAM3
    logic        last_cam;       // round-robin fairness
    logic [3:0]  chunk_idx;      // 0..15 (16 x 1024B = 16384B)
    logic [15:0] frame_seq_lat;
    logic [31:0] frame_ts_lat;
    logic [10:0] prev_udp_idx;

    assign udp_tx_len = 11'd1040; // 16-byte header + 1024-byte pixel data

    // Combinatorial BRAM read address for both cameras (1-cycle latency matches T_UDP_DATA_WAIT!)
    wire [13:0] pix_offset = {chunk_idx, 10'd0} + ((udp_tx_idx >= 11'd16) ? {3'b0, (udp_tx_idx - 11'd16)} : 14'd0);
    assign cam0_rd_addr = pix_offset;
    assign cam1_rd_addr = pix_offset;

    logic [7:0] active_pix_byte;
    assign active_pix_byte = active_cam ? cam1_rd_data : cam0_rd_data;

    // Multiplex 16-byte chunk header vs pixel byte
    logic [10:0] udp_tx_idx_d1;
    always_ff @(posedge clk) udp_tx_idx_d1 <= udp_tx_idx;

    always_comb begin
        if (udp_tx_idx_d1 < 11'd16) begin
            case (udp_tx_idx_d1[3:0])
                4'd0:  udp_tx_data = "E";
                4'd1:  udp_tx_data = "V";
                4'd2:  udp_tx_data = {7'd0, active_cam};
                4'd3:  udp_tx_data = {7'd0, test_pattern_en};
                4'd4:  udp_tx_data = frame_seq_lat[7:0];
                4'd5:  udp_tx_data = frame_seq_lat[15:8];
                4'd6:  udp_tx_data = {4'd0, chunk_idx};
                4'd7:  udp_tx_data = 8'd16; // total_chunks
                4'd8:  udp_tx_data = frame_ts_lat[7:0];
                4'd9:  udp_tx_data = frame_ts_lat[15:8];
                4'd10: udp_tx_data = frame_ts_lat[23:16];
                4'd11: udp_tx_data = frame_ts_lat[31:24];
                4'd12: udp_tx_data = 8'h00; // payload_len = 1024 (0x0400)
                4'd13: udp_tx_data = 8'h04;
                default: udp_tx_data = 8'h00;
            endcase
        end else begin
            udp_tx_data = active_pix_byte;
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            u_st           <= U_IDLE;
            udp_tx_req     <= 1'b0;
            active_cam     <= 1'b0;
            last_cam       <= 1'b1;
            chunk_idx      <= 4'd0;
            frame_seq_lat  <= 16'd0;
            frame_ts_lat   <= 32'd0;
            cam0_frame_ack <= 1'b0;
            cam1_frame_ack <= 1'b0;
            prev_udp_idx   <= 11'd0;
        end else begin
            cam0_frame_ack <= 1'b0;
            cam1_frame_ack <= 1'b0;
            prev_udp_idx   <= udp_tx_idx;

            if (!tcp_connected || !stream_en) begin
                u_st       <= U_IDLE;
                udp_tx_req <= 1'b0;
            end else begin
                case (u_st)
                    U_IDLE: begin
                        udp_tx_req <= 1'b0;
                        // Round-robin pick whichever camera has a new frame ready
                        if (last_cam && cam0_frame_ready) begin
                            active_cam    <= 1'b0;
                            last_cam      <= 1'b0;
                            frame_seq_lat <= cam0_frame_seq;
                            frame_ts_lat  <= ts_us;
                            chunk_idx     <= 4'd0;
                            udp_tx_req    <= 1'b1;
                            u_st          <= U_WAIT_GNT;
                        end else if (cam1_frame_ready) begin
                            active_cam    <= 1'b1;
                            last_cam      <= 1'b1;
                            frame_seq_lat <= cam1_frame_seq;
                            frame_ts_lat  <= ts_us;
                            chunk_idx     <= 4'd0;
                            udp_tx_req    <= 1'b1;
                            u_st          <= U_WAIT_GNT;
                        end else if (cam0_frame_ready) begin
                            active_cam    <= 1'b0;
                            last_cam      <= 1'b0;
                            frame_seq_lat <= cam0_frame_seq;
                            frame_ts_lat  <= ts_us;
                            chunk_idx     <= 4'd0;
                            udp_tx_req    <= 1'b1;
                            u_st          <= U_WAIT_GNT;
                        end
                    end

                    U_WAIT_GNT: begin
                        if (udp_tx_grant) begin
                            udp_tx_req <= 1'b0;
                            u_st       <= U_SENDING;
                        end
                    end

                    U_SENDING: begin
                        // Detect last byte requested by net_tcp_ip_stack
                        if (udp_tx_idx == 11'd1039 && prev_udp_idx != 11'd1039) begin
                            if (chunk_idx == 4'd15) begin
                                if (!active_cam) cam0_frame_ack <= 1'b1;
                                else             cam1_frame_ack <= 1'b1;
                                u_st <= U_ACK_WAIT;
                            end else begin
                                chunk_idx  <= chunk_idx + 4'd1;
                                udp_tx_req <= 1'b1;
                                u_st       <= U_WAIT_GNT;
                            end
                        end
                    end

                    U_ACK_WAIT: begin
                        // Wait 1 cycle so mipi_cam_capture clears frame_ready cleanly
                        u_st <= U_IDLE;
                    end

                    default: u_st <= U_IDLE;
                endcase
            end
        end
    end

endmodule
`default_nettype wire
