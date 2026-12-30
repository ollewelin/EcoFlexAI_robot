// =============================================================================
// ecoflex_app.sv : Bidirectional TCP/IP Telemetry & 128x128 Video Streamer
// =============================================================================
// Protocol over TCP port 5000 (little-endian fields):
//
// Commands (PC -> FPGA, fixed 4 bytes):
//   "STAT" (53 54 41 54) : Send 48-byte Telemetry Reply (Type 0x01)
//   "VON!" (56 4F 4E 21) : Enable 128x128 RAW8 video streaming (Type 0x02)
//   "VOFF" (56 4F 46 46) : Stop video streaming
//   "TPON" (54 50 4F 4E) : Enable 100 Hz synthetic Bayer color test pattern
//   "TPOF" (54 50 4F 46) : Disable test pattern (live IMX219 MIPI camera)
//   "LEDx" (4C 45 44 xx) : Set debug LED mask = xx
//   "C" + reg_hi + reg_lo + val (43 hh ll vv) : Live IMX219 I2C register write
//
// Frames (FPGA -> PC, 8-byte header + payload):
//   Header: [0]='E', [1]='F', [2]=type (0x01=telemetry, 0x02=video),
//           [3]=flags, [4..5]=seq (LE), [6..7]=payload_len (LE)
//   Type 0x01: 48-byte telemetry struct
//   Type 0x02: 16384-byte 128x128 RAW8 Bayer video frame
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module ecoflex_app #(
    parameter int CLK_HZ   = 50_000_000,
    parameter bit SIM_FAST = 1'b0
) (
    input  wire         clk,
    input  wire         rst_n,

    // TCP Stream Interface
    input  wire         tcp_connected,
    input  wire         tcp_rx_valid,
    input  wire [7:0]   tcp_rx_data,
    output logic        tcp_tx_valid,
    output logic [7:0]  tcp_tx_data,
    output logic        tcp_tx_flush,
    input  wire         tcp_tx_ready,

    // Camera Frame Interface
    input  wire         cam_frame_ready,
    input  wire [15:0]  cam_frame_seq,
    output logic        cam_frame_ack,
    output logic [13:0] cam_rd_addr,
    input  wire [7:0]   cam_rd_data,

    // Camera I2C Live Write Port
    output logic        cam_i2c_wr_req,
    output logic [15:0] cam_i2c_reg_addr,
    output logic [7:0]  cam_i2c_reg_data,
    input  wire         cam_i2c_wr_busy,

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
    input  wire         cam_init_done,
    input  wire [7:0]   cam_i2c_acks,
    input  wire [7:0]   cam_i2c_nacks,
    input  wire [31:0]  cam_frame_cnt,
    input  wire [15:0]  cam_fps,
    input  wire [15:0]  cam_last_lines,
    input  wire [17:0]  mipi_err_sticky
);

    localparam logic [31:0] HW_VERSION = 32'h0001_0001; // EcoFlexAI T120 v1.1 Pure-SV
    localparam int MS_CYCLES = SIM_FAST ? 50 : (CLK_HZ / 1000);

    // Uptime counter (ms)
    logic [15:0] ms_div;
    logic [31:0] uptime_ms;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ms_div    <= 16'd0;
            uptime_ms <= 32'd0;
        end else if (ms_div >= MS_CYCLES - 1) begin
            ms_div    <= 16'd0;
            uptime_ms <= uptime_ms + 32'd1;
        end else begin
            ms_div <= ms_div + 16'd1;
        end
    end

    // =========================================================================
    // Command Receiver (4-byte fixed commands over TCP RX)
    // =========================================================================
    logic [7:0]  cmd_buf [0:3];
    logic [1:0]  cmd_cnt;
    logic        stream_en;
    logic        pend_stat_reply;
    logic [15:0] stat_seq;
    logic        tcp_conn_prev;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cmd_cnt          <= 2'd0;
            stream_en        <= 1'b0;
            test_pattern_en  <= 1'b0;
            led_ctrl         <= 8'h01;
            pend_stat_reply  <= 1'b0;
            stat_seq         <= 16'd0;
            cam_i2c_wr_req   <= 1'b0;
            cam_i2c_reg_addr <= 16'd0;
            cam_i2c_reg_data <= 8'd0;
            tcp_conn_prev    <= 1'b0;
        end else begin
            cam_i2c_wr_req <= 1'b0;
            tcp_conn_prev  <= tcp_connected;

            // Reset parser on disconnect
            if (!tcp_connected) begin
                cmd_cnt         <= 2'd0;
                stream_en       <= 1'b0;
                pend_stat_reply <= 1'b0;
            end else begin
                // Clear pending stat when TX FSM accepts it
                if (tx_st == TX_STAT_HDR && tx_idx == 15'd0 && tcp_tx_ready) begin
                    pend_stat_reply <= 1'b0;
                end

                if (tcp_rx_valid) begin
                    if (cmd_cnt < 2'd3) begin
                        cmd_buf[cmd_cnt] <= tcp_rx_data;
                        cmd_cnt          <= cmd_cnt + 2'd1;
                    end else begin
                        // 4th byte arrived -> execute command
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
                            if (!cam_i2c_wr_busy) begin
                                cam_i2c_reg_addr <= {b1, b2};
                                cam_i2c_reg_data <= b3;
                                cam_i2c_wr_req   <= 1'b1;
                            end
                            pend_stat_reply <= 1'b1;
                            stat_seq        <= stat_seq + 16'd1;
                        end
                    end
                end
            end
        end
    end

    // =========================================================================
    // Telemetry Snapshot (48 bytes)
    // =========================================================================
    logic [7:0] stat_pkt [0:55]; // 8-byte header + 48-byte telemetry payload

    // =========================================================================
    // TX Streamer FSM (sends Telemetry Replies & 128x128 Video Frames)
    // =========================================================================
    typedef enum logic [2:0] {
        TX_IDLE,
        TX_STAT_HDR,
        TX_VID_HDR,
        TX_VID_WAIT,
        TX_VID_DATA
    } tx_st_t;

    tx_st_t      tx_st;
    logic [14:0] tx_idx;
    logic [15:0] vid_seq_lat;
    logic [7:0]  vid_hdr [0:7];

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tx_st         <= TX_IDLE;
            tx_idx        <= 15'd0;
            tcp_tx_valid  <= 1'b0;
            tcp_tx_data   <= 8'h00;
            tcp_tx_flush  <= 1'b0;
            cam_frame_ack <= 1'b0;
            cam_rd_addr   <= 14'd0;
            vid_seq_lat   <= 16'd0;
        end else begin
            tcp_tx_valid  <= 1'b0;
            tcp_tx_flush  <= 1'b0;
            cam_frame_ack <= 1'b0;

            if (!tcp_connected) begin
                tx_st <= TX_IDLE;
            end else begin
                case (tx_st)
                    TX_IDLE: begin
                        if (pend_stat_reply) begin
                            // Snapshot 56-byte telemetry packet (8 hdr + 48 payload)
                            stat_pkt[0]  <= "E";
                            stat_pkt[1]  <= "F";
                            stat_pkt[2]  <= 8'h01; // Type = Telemetry
                            stat_pkt[3]  <= {4'b0, cam_init_done, test_pattern_en, stream_en, phy_link_up};
                            stat_pkt[4]  <= stat_seq[7:0];
                            stat_pkt[5]  <= stat_seq[15:8];
                            stat_pkt[6]  <= 8'd48;
                            stat_pkt[7]  <= 8'd0;
                            // Payload [0..3]: uptime_ms
                            stat_pkt[8]  <= uptime_ms[7:0];
                            stat_pkt[9]  <= uptime_ms[15:8];
                            stat_pkt[10] <= uptime_ms[23:16];
                            stat_pkt[11] <= uptime_ms[31:24];
                            // Payload [4..7]: phy_bmsr, phy_physr
                            stat_pkt[12] <= phy_bmsr[7:0];
                            stat_pkt[13] <= phy_bmsr[15:8];
                            stat_pkt[14] <= phy_physr[7:0];
                            stat_pkt[15] <= phy_physr[15:8];
                            // Payload [8..11]: phy_flags
                            stat_pkt[16] <= {phy_link_up, phy_init_done, phy_duplex, phy_speed, 3'b0};
                            stat_pkt[17] <= {3'b0, phy_addr};
                            stat_pkt[18] <= cam_i2c_acks;
                            stat_pkt[19] <= cam_i2c_nacks;
                            // Payload [12..15]: eth_tx_frames
                            stat_pkt[20] <= eth_tx_frames[7:0];
                            stat_pkt[21] <= eth_tx_frames[15:8];
                            stat_pkt[22] <= eth_tx_frames[23:16];
                            stat_pkt[23] <= eth_tx_frames[31:24];
                            // Payload [16..19]: eth_rx_frames
                            stat_pkt[24] <= eth_rx_frames[7:0];
                            stat_pkt[25] <= eth_rx_frames[15:8];
                            stat_pkt[26] <= eth_rx_frames[23:16];
                            stat_pkt[27] <= eth_rx_frames[31:24];
                            // Payload [20..23]: eth_rx_crc_err
                            stat_pkt[28] <= eth_rx_crc_err[7:0];
                            stat_pkt[29] <= eth_rx_crc_err[15:8];
                            stat_pkt[30] <= eth_rx_crc_err[23:16];
                            stat_pkt[31] <= eth_rx_crc_err[31:24];
                            // Payload [24..27]: cam_frame_cnt
                            stat_pkt[32] <= cam_frame_cnt[7:0];
                            stat_pkt[33] <= cam_frame_cnt[15:8];
                            stat_pkt[34] <= cam_frame_cnt[23:16];
                            stat_pkt[35] <= cam_frame_cnt[31:24];
                            // Payload [28..31]: cam_fps, cam_last_lines
                            stat_pkt[36] <= cam_fps[7:0];
                            stat_pkt[37] <= cam_fps[15:8];
                            stat_pkt[38] <= cam_last_lines[7:0];
                            stat_pkt[39] <= cam_last_lines[15:8];
                            // Payload [32..35]: mipi_err_sticky
                            stat_pkt[40] <= mipi_err_sticky[7:0];
                            stat_pkt[41] <= mipi_err_sticky[15:8];
                            stat_pkt[42] <= {6'b0, mipi_err_sticky[17:16]};
                            stat_pkt[43] <= led_ctrl;
                            // Payload [36..39]: tcp_rtx_cnt, flags
                            stat_pkt[44] <= tcp_rtx_cnt[7:0];
                            stat_pkt[45] <= tcp_rtx_cnt[15:8];
                            stat_pkt[46] <= {6'b0, test_pattern_en, stream_en};
                            stat_pkt[47] <= {7'b0, cam_init_done};
                            // Payload [40..43]: tcp_tx_bytes
                            stat_pkt[48] <= tcp_tx_bytes[7:0];
                            stat_pkt[49] <= tcp_tx_bytes[15:8];
                            stat_pkt[50] <= tcp_tx_bytes[23:16];
                            stat_pkt[51] <= tcp_tx_bytes[31:24];
                            // Payload [44..47]: HW_VERSION
                            stat_pkt[52] <= HW_VERSION[7:0];
                            stat_pkt[53] <= HW_VERSION[15:8];
                            stat_pkt[54] <= HW_VERSION[23:16];
                            stat_pkt[55] <= HW_VERSION[31:24];

                            tx_idx <= 15'd0;
                            tx_st  <= TX_STAT_HDR;
                        end else if (stream_en && cam_frame_ready) begin
                            vid_seq_lat <= cam_frame_seq;
                            vid_hdr[0]  <= "E";
                            vid_hdr[1]  <= "F";
                            vid_hdr[2]  <= 8'h02; // Type = 128x128 RAW8 Video Frame
                            vid_hdr[3]  <= {7'b0, test_pattern_en};
                            vid_hdr[4]  <= cam_frame_seq[7:0];
                            vid_hdr[5]  <= cam_frame_seq[15:8];
                            vid_hdr[6]  <= 8'h00; // 16384 = 0x4000
                            vid_hdr[7]  <= 8'h40;
                            tx_idx      <= 15'd0;
                            cam_rd_addr <= 14'd0;
                            tx_st       <= TX_VID_HDR;
                        end
                    end

                    TX_STAT_HDR: begin
                        if (tcp_tx_ready) begin
                            tcp_tx_valid <= 1'b1;
                            tcp_tx_data  <= stat_pkt[tx_idx[5:0]];
                            if (tx_idx == 15'd55) begin
                                tcp_tx_flush <= 1'b1;
                                tx_st        <= TX_IDLE;
                            end else begin
                                tx_idx <= tx_idx + 15'd1;
                            end
                        end
                    end

                    TX_VID_HDR: begin
                        if (tcp_tx_ready) begin
                            tcp_tx_valid <= 1'b1;
                            tcp_tx_data  <= vid_hdr[tx_idx[2:0]];
                            if (tx_idx == 15'd7) begin
                                tx_idx      <= 15'd0;
                                cam_rd_addr <= 14'd0;
                                tx_st       <= TX_VID_WAIT;
                            end else begin
                                tx_idx <= tx_idx + 15'd1;
                            end
                        end
                    end

                    TX_VID_WAIT: begin
                        // 1-cycle BRAM read latency
                        tx_st <= TX_VID_DATA;
                    end

                    TX_VID_DATA: begin
                        if (tcp_tx_ready) begin
                            tcp_tx_valid <= 1'b1;
                            tcp_tx_data  <= cam_rd_data;
                            if (tx_idx == 15'd16383) begin
                                cam_frame_ack <= 1'b1;
                                tcp_tx_flush  <= 1'b1;
                                tx_st         <= TX_IDLE;
                            end else begin
                                tx_idx      <= tx_idx + 15'd1;
                                cam_rd_addr <= tx_idx[13:0] + 14'd1;
                                tx_st       <= TX_VID_WAIT;
                            end
                        end
                    end

                    default: tx_st <= TX_IDLE;
                endcase
            end
        end
    end

endmodule
`default_nettype wire
