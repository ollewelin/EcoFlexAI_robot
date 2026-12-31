// =============================================================================
// eth_rgmii_100m.sv : Pure SystemVerilog 100BASE-TX RGMII Ethernet MAC
// =============================================================================
// - TX runs in 50 MHz sys_clk domain with 2-phase 25 MHz clock generation:
//     * tx_phase == 0: F2_TXC <= 0, drive new F2_TXCTL & F2_TXD[3:0]
//     * tx_phase == 1: F2_TXC <= 1, hold F2_TXCTL & F2_TXD[3:0] (20ns setup/hold!)
//     * Matches T120F324_A.peri.xml IOB register_option="register" on T120_GCLK!
// - RX runs on negedge rgmii_rxc (25 MHz SDR, 20 ns hold margin, verified on
//   RTL8211F-CG with RXDLY enabled).
// - Hardware Preamble + SFD, automatic padding to 60B, IEEE 802.3 CRC32 FCS.
// - Byte-addressed dual-port BRAM packet buffers (2048 B TX, 2048 B RX).
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module eth_rgmii_100m (
    input  wire         sys_clk,       // 50 MHz
    input  wire         tx_clk_100m,   // 100 MHz PLL clock for 4-phase 25 MHz RGMII TX
    input  wire         sys_rst_n,

    // TX Packet Buffer Write Port (sys_clk)
    input  wire         tx_buf_we,
    input  wire [10:0]  tx_buf_waddr,
    input  wire [7:0]   tx_buf_wdata,
    input  wire         tx_start,
    input  wire [10:0]  tx_len,        // payload length without FCS (14..1514)
    output logic        tx_busy,

    // RX Packet Buffer Read Port (sys_clk)
    output logic        rx_valid,      // 1 = valid frame waiting in rx_buf
    output logic [10:0] rx_len,        // payload length without FCS
    input  wire         rx_ack,        // 1-cycle pulse to release RX buffer
    input  wire [10:0]  rx_buf_raddr,
    output logic [7:0]  rx_buf_rdata,

    // Diagnostic counters (sys_clk)
    output logic [31:0] tx_frame_cnt,
    output logic [31:0] rx_frame_cnt,
    output logic [31:0] rx_crc_err_cnt,

    // Physical RGMII pins
    output logic        rgmii_txc,
    output logic        rgmii_txctl,
    output logic [3:0]  rgmii_txd,

    input  wire         rgmii_rxc,
    input  wire         rgmii_rxctl,
    input  wire [3:0]   rgmii_rxd
);

    // =========================================================================
    // IEEE 802.3 CRC32 (4-bit nibble step, LSB-first)
    // =========================================================================
    function automatic logic [31:0] crc32_nibble(input logic [31:0] crc, input logic [3:0] nib);
        logic [31:0] c;
        c = crc;
        for (int i = 0; i < 4; i++) begin
            if ((c[0] ^ nib[i]) == 1'b1)
                c = (c >> 1) ^ 32'hEDB88320;
            else
                c = (c >> 1);
        end
        return c;
    endfunction

    // =========================================================================
    // TX Packet Buffer (2048 bytes, dual-clock: sys_clk write, tx_clk_100m read)
    // =========================================================================
    (* ram_style = "block" *) logic [7:0] tx_mem [0:2047];
    logic [10:0] tx_rd_addr;
    logic [7:0]  tx_rd_data;

    always_ff @(posedge sys_clk) begin
        if (tx_buf_we) begin
            tx_mem[tx_buf_waddr] <= tx_buf_wdata;
        end
    end

    always_ff @(posedge tx_clk_100m) begin
        tx_rd_data <= tx_mem[tx_rd_addr];
    end

    // CDC: sys_clk <-> tx_clk_100m for tx_start / tx_busy
    logic        tx_start_tog_sys;
    logic [10:0] tx_len_lat_sys;
    logic        tx_done_tog_100m;
    logic        tx_done_s1, tx_done_s2, tx_done_prev;
    logic        tx_busy_sys;

    assign tx_busy = tx_busy_sys;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_start_tog_sys <= 1'b0;
            tx_len_lat_sys   <= 11'd60;
            tx_busy_sys      <= 1'b0;
            tx_done_s1       <= 1'b0;
            tx_done_s2       <= 1'b0;
            tx_done_prev     <= 1'b0;
            tx_frame_cnt     <= 32'd0;
        end else begin
            tx_done_s1   <= tx_done_tog_100m;
            tx_done_s2   <= tx_done_s1;
            tx_done_prev <= tx_done_s2;

            if (!tx_busy_sys && tx_start) begin
                tx_busy_sys      <= 1'b1;
                tx_len_lat_sys   <= (tx_len < 11'd14) ? 11'd14 : tx_len;
                tx_start_tog_sys <= ~tx_start_tog_sys;
                tx_frame_cnt     <= tx_frame_cnt + 32'd1;
            end else if (tx_busy_sys && (tx_done_s2 != tx_done_prev)) begin
                tx_busy_sys <= 1'b0;
            end
        end
    end

    // =========================================================================
    // TX State Machine (100 MHz tx_clk_100m, 4-phase 25 MHz RGMII output)
    //   qphase 0 (t= 0ns): TXC=0, update TXCTL & TXD[3:0]
    //   qphase 1 (t=10ns): TXC=1 (10 ns setup before rising edge!)
    //   qphase 2 (t=20ns): TXC=1 (data steady)
    //   qphase 3 (t=30ns): TXC=0 (30 ns setup / 10 ns hold around falling edge!)
    // =========================================================================
    typedef enum logic [2:0] {
        TX_IDLE     = 3'd0,
        TX_PREAMBLE = 3'd1,
        TX_DATA     = 3'd2,
        TX_PAD      = 3'd3,
        TX_FCS      = 3'd4,
        TX_IFG      = 3'd5
    } tx_state_t;

    tx_state_t   tx_state;
    logic [1:0]  tx_qphase;
    logic        tx_st_s1, tx_st_s2, tx_st_prev;
    logic        tx_pending_100m;
    logic [10:0] tx_target_len;
    logic [10:0] tx_byte_idx;
    logic        tx_at_end;      // pre-registered (tx_byte_idx + 1 >= tx_target_len)
    logic        tx_at_min_pad;  // pre-registered (tx_byte_idx + 1 >= 60)
    logic        tx_hi_nib;      // 0 = low nibble [3:0], 1 = high nibble [7:4]
    logic [4:0]  tx_cnt;
    logic [31:0] tx_crc;
    logic [31:0] tx_fcs_word;
    logic [7:0]  tx_cur_byte;

    always_ff @(posedge tx_clk_100m or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            tx_qphase        <= 2'd0;
            tx_st_s1         <= 1'b0;
            tx_st_s2         <= 1'b0;
            tx_st_prev       <= 1'b0;
            tx_pending_100m  <= 1'b0;
            tx_done_tog_100m <= 1'b0;
            rgmii_txc        <= 1'b0;
            rgmii_txctl      <= 1'b0;
            rgmii_txd        <= 4'h0;
            tx_state         <= TX_IDLE;
            tx_target_len    <= 11'd60;
            tx_byte_idx      <= 11'd0;
            tx_at_end        <= 1'b0;
            tx_at_min_pad    <= 1'b0;
            tx_rd_addr       <= 11'd0;
            tx_hi_nib        <= 1'b0;
            tx_cnt           <= 5'd0;
            tx_crc           <= 32'hFFFF_FFFF;
            tx_fcs_word      <= 32'h0;
            tx_cur_byte      <= 8'h00;
        end else begin
            tx_qphase  <= tx_qphase + 2'd1;
            tx_st_s1   <= tx_start_tog_sys;
            tx_st_s2   <= tx_st_s1;
            tx_st_prev <= tx_st_s2;

            if (tx_st_s2 != tx_st_prev) begin
                tx_pending_100m <= 1'b1;
            end

            // Drive 25 MHz TXC with 90-degree phase shift relative to TXD/TXCTL
            if (tx_qphase == 2'd1 || tx_qphase == 2'd2)
                rgmii_txc <= 1'b1;
            else
                rgmii_txc <= 1'b0;

            // Update TXCTL & TXD[3:0] ONLY at qphase == 0 (10ns before TXC rise, 10ns after TXC fall!)
            if (tx_qphase == 2'd0) begin
                case (tx_state)
                    TX_IDLE: begin
                        rgmii_txctl <= 1'b0;
                        rgmii_txd   <= 4'h0;
                        if (tx_pending_100m) begin
                            tx_pending_100m <= 1'b0;
                            tx_target_len   <= tx_len_lat_sys;
                            tx_byte_idx     <= 11'd0;
                            tx_rd_addr      <= 11'd0;
                            tx_at_end       <= 1'b0;
                            tx_at_min_pad   <= 1'b0;
                            tx_hi_nib       <= 1'b0;
                            tx_cnt          <= 5'd0;
                            tx_crc          <= 32'hFFFF_FFFF;
                            tx_state        <= TX_PREAMBLE;
                        end
                    end

                    TX_PREAMBLE: begin
                        rgmii_txctl <= 1'b1;
                        if (tx_cnt < 5'd15) begin
                            rgmii_txd <= 4'h5; // 15 nibbles of 0x5
                            tx_cnt    <= tx_cnt + 5'd1;
                        end else begin
                            rgmii_txd   <= 4'hD; // SFD high nibble (0xD5)
                            tx_cur_byte <= tx_rd_data;
                            tx_rd_addr  <= 11'd1;
                            tx_byte_idx <= 11'd0;
                            tx_hi_nib   <= 1'b0;
                            tx_state    <= TX_DATA;
                        end
                    end

                    TX_DATA: begin
                        rgmii_txctl <= 1'b1;
                        if (!tx_hi_nib) begin
                            rgmii_txd     <= tx_cur_byte[3:0];
                            tx_crc        <= crc32_nibble(tx_crc, tx_cur_byte[3:0]);
                            tx_at_end     <= (tx_byte_idx + 11'd1 >= tx_target_len);
                            tx_at_min_pad <= (tx_byte_idx + 11'd1 >= 11'd60);
                            tx_hi_nib     <= 1'b1;
                        end else begin
                            logic [31:0] next_crc;
                            next_crc   = crc32_nibble(tx_crc, tx_cur_byte[7:4]);
                            rgmii_txd <= tx_cur_byte[7:4];
                            tx_crc    <= next_crc;
                            tx_hi_nib <= 1'b0;

                            if (tx_at_end) begin
                                if (!tx_at_min_pad) begin
                                    tx_byte_idx <= tx_byte_idx + 11'd1;
                                    tx_state    <= TX_PAD;
                                end else begin
                                    tx_fcs_word <= ~next_crc;
                                    tx_cnt      <= 5'd0;
                                    tx_state    <= TX_FCS;
                                end
                            end else begin
                                tx_byte_idx <= tx_byte_idx + 11'd1;
                                tx_cur_byte <= tx_rd_data;
                                tx_rd_addr  <= tx_byte_idx + 11'd2;
                            end
                        end
                    end

                    TX_PAD: begin
                        rgmii_txctl <= 1'b1;
                        rgmii_txd   <= 4'h0;
                        if (!tx_hi_nib) begin
                            tx_crc        <= crc32_nibble(tx_crc, 4'h0);
                            tx_at_min_pad <= (tx_byte_idx + 11'd1 >= 11'd60);
                            tx_hi_nib     <= 1'b1;
                        end else begin
                            logic [31:0] next_crc;
                            next_crc   = crc32_nibble(tx_crc, 4'h0);
                            tx_crc    <= next_crc;
                            tx_hi_nib <= 1'b0;
                            if (tx_at_min_pad) begin
                                tx_fcs_word <= ~next_crc;
                                tx_cnt      <= 5'd0;
                                tx_state    <= TX_FCS;
                            end else begin
                                tx_byte_idx <= tx_byte_idx + 11'd1;
                            end
                        end
                    end

                    TX_FCS: begin
                        rgmii_txctl <= 1'b1;
                        rgmii_txd   <= tx_fcs_word[3:0];
                        tx_fcs_word <= {4'h0, tx_fcs_word[31:4]};
                        if (tx_cnt == 5'd7) begin
                            tx_cnt   <= 5'd0;
                            tx_state <= TX_IFG;
                        end else begin
                            tx_cnt <= tx_cnt + 5'd1;
                        end
                    end

                    TX_IFG: begin
                        rgmii_txctl <= 1'b0;
                        rgmii_txd   <= 4'h0;
                        if (tx_cnt == 5'd23) begin // 24 nibbles = 12 bytes IFG
                            tx_done_tog_100m <= ~tx_done_tog_100m;
                            tx_state         <= TX_IDLE;
                        end else begin
                            tx_cnt <= tx_cnt + 5'd1;
                        end
                    end

                    default: tx_state <= TX_IDLE;
                endcase
            end
        end
    end

    // =========================================================================
    // RX Packet Buffer (2048 bytes, dual-clock: write on negedge rgmii_rxc,
    // read on posedge sys_clk)
    // =========================================================================
    (* ram_style = "block" *) logic [7:0] rx_mem [0:2047];

    logic        rx_mem_we;
    logic [10:0] rx_mem_waddr;
    logic [7:0]  rx_mem_wdata;

    always_ff @(posedge rgmii_rxc) begin
        if (rx_mem_we) begin
            rx_mem[rx_mem_waddr] <= rx_mem_wdata;
        end
    end

    always_ff @(posedge sys_clk) begin
        rx_buf_rdata <= rx_mem[rx_buf_raddr];
    end

    // =========================================================================
    // RX State Machine (negedge rgmii_rxc — 20 ns hold margin in 100M mode)
    // =========================================================================
    typedef enum logic [2:0] {
        RX_IDLE     = 3'd0,
        RX_PREAMBLE = 3'd1,
        RX_DATA     = 3'd2,
        RX_WAIT_ACK = 3'd3
    } rx_state_t;

    rx_state_t   rx_state;
    logic        rx_hi_nib;
    logic [3:0]  rx_lo_nib;
    logic [10:0] rx_byte_cnt;
    logic [31:0] rx_crc;
    logic        rx_ready_tog;       // toggles in rx_clk domain when frame ready
    logic        rx_crc_err_tog;     // toggles in rx_clk domain on CRC error
    logic [10:0] rx_frame_len_lat;

    // CDC: sys_clk -> rgmii_rxc (rx_ack_tog)
    logic        rx_ack_tog_sys;
    logic        rx_ack_s1, rx_ack_s2, rx_ack_prev;

    always_ff @(posedge rgmii_rxc or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_state         <= RX_IDLE;
            rx_hi_nib        <= 1'b0;
            rx_lo_nib        <= 4'h0;
            rx_byte_cnt      <= 11'd0;
            rx_crc           <= 32'hFFFF_FFFF;
            rx_mem_we        <= 1'b0;
            rx_mem_waddr     <= 11'd0;
            rx_mem_wdata     <= 8'h00;
            rx_ready_tog     <= 1'b0;
            rx_crc_err_tog   <= 1'b0;
            rx_frame_len_lat <= 11'd0;
            rx_ack_s1        <= 1'b0;
            rx_ack_s2        <= 1'b0;
            rx_ack_prev      <= 1'b0;
        end else begin
            rx_ack_s1   <= rx_ack_tog_sys;
            rx_ack_s2   <= rx_ack_s1;
            rx_ack_prev <= rx_ack_s2;
            rx_mem_we   <= 1'b0;

            case (rx_state)
                RX_IDLE: begin
                    if (rgmii_rxctl && rgmii_rxd == 4'h5) begin
                        rx_state <= RX_PREAMBLE;
                    end
                end

                RX_PREAMBLE: begin
                    if (!rgmii_rxctl) begin
                        rx_state <= RX_IDLE;
                    end else if (rgmii_rxd == 4'hD) begin
                        rx_state    <= RX_DATA;
                        rx_hi_nib   <= 1'b0;
                        rx_byte_cnt <= 11'd0;
                        rx_crc      <= 32'hFFFF_FFFF;
                    end else if (rgmii_rxd != 4'h5) begin
                        rx_state <= RX_IDLE;
                    end
                end

                RX_DATA: begin
                    if (rgmii_rxctl) begin
                        rx_crc <= crc32_nibble(rx_crc, rgmii_rxd);
                        if (!rx_hi_nib) begin
                            rx_lo_nib <= rgmii_rxd;
                            rx_hi_nib <= 1'b1;
                        end else begin
                            rx_hi_nib <= 1'b0;
                            if (rx_byte_cnt < 11'd1530) begin
                                rx_mem_we    <= 1'b1;
                                rx_mem_waddr <= rx_byte_cnt;
                                rx_mem_wdata <= {rgmii_rxd, rx_lo_nib};
                                rx_byte_cnt  <= rx_byte_cnt + 11'd1;
                            end
                        end
                    end else begin
                        // End of frame: verify minimum length and IEEE 802.3 CRC residue
                        if (rx_byte_cnt >= 11'd64 && rx_crc == 32'hDEBB20E3) begin
                            rx_frame_len_lat <= rx_byte_cnt - 11'd4; // strip 4-byte FCS
                            rx_ready_tog     <= ~rx_ready_tog;
                            rx_state         <= RX_WAIT_ACK;
                        end else begin
                            if (rx_byte_cnt >= 11'd14) begin
                                rx_crc_err_tog <= ~rx_crc_err_tog;
                            end
                            rx_state <= RX_IDLE;
                        end
                    end
                end

                RX_WAIT_ACK: begin
                    if (rx_ack_s2 != rx_ack_prev) begin
                        rx_state <= RX_IDLE;
                    end
                end

                default: rx_state <= RX_IDLE;
            endcase
        end
    end

    // =========================================================================
    // CDC: rgmii_rxc -> sys_clk (rx_ready_tog, rx_crc_err_tog)
    // =========================================================================
    logic rx_rdy_s1, rx_rdy_s2, rx_rdy_prev;
    logic rx_err_s1, rx_err_s2, rx_err_prev;

    always_ff @(posedge sys_clk or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            rx_rdy_s1      <= 1'b0;
            rx_rdy_s2      <= 1'b0;
            rx_rdy_prev    <= 1'b0;
            rx_err_s1      <= 1'b0;
            rx_err_s2      <= 1'b0;
            rx_err_prev    <= 1'b0;
            rx_valid       <= 1'b0;
            rx_len         <= 11'd0;
            rx_ack_tog_sys <= 1'b0;
            rx_frame_cnt   <= 32'd0;
            rx_crc_err_cnt <= 32'd0;
        end else begin
            rx_rdy_s1   <= rx_ready_tog;
            rx_rdy_s2   <= rx_rdy_s1;
            rx_rdy_prev <= rx_rdy_s2;

            rx_err_s1   <= rx_crc_err_tog;
            rx_err_s2   <= rx_err_s1;
            rx_err_prev <= rx_err_s2;

            if (rx_err_s2 != rx_err_prev) begin
                rx_crc_err_cnt <= rx_crc_err_cnt + 32'd1;
            end

            if (rx_rdy_s2 != rx_rdy_prev) begin
                rx_valid     <= 1'b1;
                rx_len       <= rx_frame_len_lat;
                rx_frame_cnt <= rx_frame_cnt + 32'd1;
            end else if (rx_valid && rx_ack) begin
                rx_valid       <= 1'b0;
                rx_ack_tog_sys <= ~rx_ack_tog_sys;
            end
        end
    end

endmodule
`default_nettype wire
