// =============================================================================
// mipi_cam_capture.sv : 128x128 RAW8 Bayer MIPI CSI-2 Double-Buffered Capture
// =============================================================================
// Captures 128x128 RAW8 frames (16 beats x 128 lines = 2048 64-bit words = 16 KB)
// in the MIPI pixel clock domain (pll_clk_50Mhz) into Ping-Pong BRAMs, and
// provides a tear-free byte-read port in sys_clk (50 MHz) for TCP streaming!
//
// Also includes a live 100 Hz RGB/Bayer synthetic test pattern mode so the TCP
// video pipeline can be verified end-to-end independently of lighting/lens.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module mipi_cam_capture #(
    parameter int WIDTH_PIX    = 128,
    parameter int HEIGHT_LINES = 128,
    parameter int CLK_HZ       = 50_000_000,
    parameter bit SIM_FAST     = 1'b0
) (
    // MIPI RX pixel clock domain (pll_clk_50Mhz)
    input  wire         mipi_clk,
    input  wire         mipi_rst_n,
    input  wire [63:0]  mipi_data,
    input  wire         mipi_valid,
    input  wire [5:0]   mipi_type,
    input  wire [3:0]   mipi_cnt,
    input  wire [3:0]   mipi_hsync,
    input  wire [3:0]   mipi_vsync,
    input  wire [17:0]  mipi_error,

    // System / TCP clock domain (50 MHz T120_GCLK)
    input  wire         sys_clk,
    input  wire         sys_rst_n,
    input  wire         test_pattern_en,

    // Frame handshake & byte read port (sys_clk)
    output logic        frame_ready,     // 1 = new 16 KB frame available
    output logic [15:0] frame_seq_o,
    input  wire         frame_ack,       // 1-cycle pulse when TCP finished reading frame
    input  wire [13:0]  rd_addr,         // 0..16383 byte address
    output logic [7:0]  rd_data,

    // Telemetry (sys_clk)
    output logic [31:0] frame_cnt_o,
    output logic [15:0] fps_o,
    output logic [15:0] last_lines_o,
    output logic [17:0] mipi_err_sticky_o
);

    localparam int BEATS_PER_LINE = WIDTH_PIX / 8; // 16 beats
    localparam int GAP_CYCLES     = 10;
    localparam int HSYNC_TO_CYC   = (CLK_HZ / 1_000_000) * 128; // 128 us
    localparam int TP_FRAME_CYC   = SIM_FAST ? 200 : (CLK_HZ / 100); // 100 Hz synthetic

    // =========================================================================
    // Ping-Pong Dual-Clock BRAM Frame Buffers (2 x 2048 x 64-bit = 32 KB)
    // =========================================================================
    (* ram_style = "block" *) logic [63:0] buf_a [0:2047];
    (* ram_style = "block" *) logic [63:0] buf_b [0:2047];

    logic        wr_we_a, wr_we_b;
    logic [10:0] wr_addr;
    logic [63:0] wr_data;

    always_ff @(posedge mipi_clk) begin
        if (wr_we_a) buf_a[wr_addr] <= wr_data;
        if (wr_we_b) buf_b[wr_addr] <= wr_data;
    end

    logic [63:0] rd_word_a, rd_word_b;
    logic [2:0]  rd_byte_sel_d1;
    logic        rd_buf_sel; // 0 = read buf_a, 1 = read buf_b

    always_ff @(posedge sys_clk) begin
        rd_word_a      <= buf_a[rd_addr[13:3]];
        rd_word_b      <= buf_b[rd_addr[13:3]];
        rd_byte_sel_d1 <= rd_addr[2:0];
    end

    // =========================================================================
    // MIPI Capture FSM (mipi_clk domain)
    // =========================================================================
    wire good_dt = (mipi_type == 6'h2A) | (mipi_type == 6'h2B);

    logic hsync0_q, vsync0_q;
    wire  hsync0_rise = mipi_hsync[0] & ~hsync0_q;

    typedef enum logic [1:0] {
        CAP_WAIT_FRAME = 2'd0,
        CAP_LINE       = 2'd1,
        CAP_GAP        = 2'd2
    } cap_st_t;

    cap_st_t     cap_st;
    logic        wr_buf_sel;         // 0 = writing buf_a, 1 = writing buf_b
    logic [7:0]  line_idx;
    logic [4:0]  beat_idx;
    logic [7:0]  gap_cnt;
    logic [15:0] hsync_to_cnt;
    logic        mipi_frame_tog;     // toggles on every completed frame
    logic        mipi_done_buf_sel;  // which buffer holds the completed frame
    logic [15:0] mipi_last_lines;
    logic [17:0] mipi_err_acc;

    always_ff @(posedge mipi_clk or negedge mipi_rst_n) begin
        if (!mipi_rst_n) begin
            hsync0_q          <= 1'b0;
            vsync0_q          <= 1'b0;
            cap_st            <= CAP_WAIT_FRAME;
            wr_buf_sel        <= 1'b0;
            line_idx          <= 8'd0;
            beat_idx          <= 5'd0;
            gap_cnt           <= 8'd0;
            hsync_to_cnt      <= 16'd0;
            wr_we_a           <= 1'b0;
            wr_we_b           <= 1'b0;
            wr_addr           <= 11'd0;
            wr_data           <= 64'd0;
            mipi_frame_tog    <= 1'b0;
            mipi_done_buf_sel <= 1'b0;
            mipi_last_lines   <= 16'd0;
            mipi_err_acc      <= 18'd0;
        end else begin
            hsync0_q <= mipi_hsync[0];
            vsync0_q <= mipi_vsync[0];
            wr_we_a  <= 1'b0;
            wr_we_b  <= 1'b0;
            mipi_err_acc <= mipi_err_acc | mipi_error;

            if (hsync0_rise || cap_st == CAP_WAIT_FRAME)
                hsync_to_cnt <= 16'd0;
            else if (hsync_to_cnt < 16'hFFFF)
                hsync_to_cnt <= hsync_to_cnt + 16'd1;

            case (cap_st)
                CAP_WAIT_FRAME: begin
                    if (mipi_valid && good_dt && mipi_cnt > 4'd0) begin
                        wr_we_a  <= ~wr_buf_sel;
                        wr_we_b  <=  wr_buf_sel;
                        wr_addr  <= 11'd0;
                        wr_data  <= mipi_data;
                        line_idx <= 8'd0;
                        beat_idx <= 5'd1;
                        gap_cnt  <= 8'd0;
                        cap_st   <= CAP_LINE;
                    end
                end

                CAP_LINE: begin
                    if (mipi_valid && good_dt && mipi_cnt > 4'd0) begin
                        gap_cnt <= 8'd0;
                        if (beat_idx < BEATS_PER_LINE[4:0]) begin
                            wr_we_a  <= ~wr_buf_sel;
                            wr_we_b  <=  wr_buf_sel;
                            wr_addr  <= {line_idx[6:0], beat_idx[3:0]};
                            wr_data  <= mipi_data;
                            beat_idx <= beat_idx + 5'd1;
                        end
                    end else begin
                        if (beat_idx >= BEATS_PER_LINE[4:0]) begin
                            // Line complete!
                            if (line_idx + 8'd1 >= HEIGHT_LINES[7:0]) begin
                                // Full 128x128 frame complete!
                                mipi_done_buf_sel <= wr_buf_sel;
                                mipi_frame_tog    <= ~mipi_frame_tog;
                                mipi_last_lines   <= {8'd0, line_idx} + 16'd1;
                                wr_buf_sel        <= ~wr_buf_sel;
                                cap_st            <= CAP_WAIT_FRAME;
                            end else begin
                                line_idx <= line_idx + 8'd1;
                                beat_idx <= 5'd0;
                                gap_cnt  <= 8'd0;
                                cap_st   <= CAP_GAP;
                            end
                        end else if (gap_cnt >= GAP_CYCLES[7:0]) begin
                            // Short line ended early -> advance line
                            if (line_idx + 8'd1 >= HEIGHT_LINES[7:0]) begin
                                mipi_done_buf_sel <= wr_buf_sel;
                                mipi_frame_tog    <= ~mipi_frame_tog;
                                mipi_last_lines   <= {8'd0, line_idx} + 16'd1;
                                wr_buf_sel        <= ~wr_buf_sel;
                                cap_st            <= CAP_WAIT_FRAME;
                            end else begin
                                line_idx <= line_idx + 8'd1;
                                beat_idx <= 5'd0;
                                gap_cnt  <= 8'd0;
                                cap_st   <= CAP_GAP;
                            end
                        end else begin
                            gap_cnt <= gap_cnt + 8'd1;
                        end
                    end
                end

                CAP_GAP: begin
                    if (mipi_valid && good_dt && mipi_cnt > 4'd0) begin
                        wr_we_a  <= ~wr_buf_sel;
                        wr_we_b  <=  wr_buf_sel;
                        wr_addr  <= {line_idx[6:0], 4'd0};
                        wr_data  <= mipi_data;
                        beat_idx <= 5'd1;
                        gap_cnt  <= 8'd0;
                        cap_st   <= CAP_LINE;
                    end else if (hsync_to_cnt >= HSYNC_TO_CYC[15:0]) begin
                        // Line timeout -> flush partial frame and resync
                        mipi_last_lines <= {8'd0, line_idx};
                        cap_st          <= CAP_WAIT_FRAME;
                    end
                end

                default: cap_st <= CAP_WAIT_FRAME;
            endcase
        end
    end

    // =========================================================================
    // CDC to sys_clk + 100 Hz Synthetic Color Bayer Test Pattern Generator
    // =========================================================================
    logic        tog_s1, tog_s2, tog_prev;
    logic [23:0] tp_timer;
    logic [25:0] sec_timer;
    logic [15:0] fps_accum;
    logic [13:0] rd_addr_d1;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tog_s1            <= 1'b0;
            tog_s2            <= 1'b0;
            tog_prev          <= 1'b0;
            rd_buf_sel        <= 1'b0;
            frame_ready       <= 1'b0;
            frame_seq_o       <= 16'd0;
            frame_cnt_o       <= 32'd0;
            fps_o             <= 16'd0;
            fps_accum         <= 16'd0;
            sec_timer         <= 26'd0;
            tp_timer          <= 24'd0;
            last_lines_o      <= 16'd0;
            mipi_err_sticky_o <= 18'd0;
            rd_addr_d1        <= 14'd0;
        end else begin
            tog_s1            <= mipi_frame_tog;
            tog_s2            <= tog_s1;
            tog_prev          <= tog_s2;
            last_lines_o      <= mipi_last_lines;
            mipi_err_sticky_o <= mipi_err_acc;
            rd_addr_d1        <= rd_addr;

            // 1-second FPS meter
            if (sec_timer >= (SIM_FAST ? 2000 : CLK_HZ) - 1) begin
                sec_timer <= 26'd0;
                fps_o     <= fps_accum;
                fps_accum <= 16'd0;
            end else begin
                sec_timer <= sec_timer + 26'd1;
            end

            if (frame_ack) begin
                frame_ready <= 1'b0;
            end

            if (test_pattern_en) begin
                if (tp_timer >= TP_FRAME_CYC - 1) begin
                    tp_timer    <= 24'd0;
                    frame_ready <= 1'b1;
                    frame_seq_o <= frame_seq_o + 16'd1;
                    frame_cnt_o <= frame_cnt_o + 32'd1;
                    fps_accum   <= fps_accum + 16'd1;
                end else begin
                    tp_timer <= tp_timer + 24'd1;
                end
            end else begin
                tp_timer <= 24'd0;
                if (tog_s2 != tog_prev) begin
                    rd_buf_sel  <= mipi_done_buf_sel;
                    frame_ready <= 1'b1;
                    frame_seq_o <= frame_seq_o + 16'd1;
                    frame_cnt_o <= frame_cnt_o + 32'd1;
                    fps_accum   <= fps_accum + 16'd1;
                end
            end
        end
    end

    // Read data mux: live MIPI BRAM or animated RGGB Bayer color bars
    logic [7:0] bram_byte;
    logic [7:0] tp_byte;
    wire  [6:0] tp_x = rd_addr_d1[6:0];
    wire  [6:0] tp_y = rd_addr_d1[13:7];
    wire  [6:0] tp_x_scroll = tp_x + frame_seq_o[6:0];

    always_comb begin
        logic [63:0] w;
        w = rd_buf_sel ? rd_word_b : rd_word_a;
        bram_byte = w[{rd_byte_sel_d1, 3'b000} +: 8];

        // Synthetic RGGB Bayer animated color bars:
        // (y[0]=0, x[0]=0)=R, (0,1)=Gr, (1,0)=Gb, (1,1)=B
        case (tp_x_scroll[6:5])
            2'd0: // Red bar
                tp_byte = ({tp_y[0], tp_x[0]} == 2'b00) ? 8'hF0 : 8'h18;
            2'd1: // Green bar
                tp_byte = (tp_y[0] ^ tp_x[0]) ? 8'hF0 : 8'h18;
            2'd2: // Blue bar
                tp_byte = ({tp_y[0], tp_x[0]} == 2'b11) ? 8'hF0 : 8'h18;
            default: // White/gray gradient
                tp_byte = {tp_y, 1'b0};
        endcase

        rd_data = test_pattern_en ? tp_byte : bram_byte;
    end

endmodule
`default_nettype wire
