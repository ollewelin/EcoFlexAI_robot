// =============================================================================
// uart_diag_tx.sv : Lightweight 115200-baud Pure-SV Status Printer (1 Hz)
// =============================================================================
// Prints 1 compact ASCII line every 1 second on fpga_uart_tx:
//   P=01 B=796D S=0018 T=000A R=0012 E=0000 C=34/00 F=0064\r\n
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module uart_diag_tx #(
    parameter int CLK_HZ = 50_000_000,
    parameter int BAUD   = 115200
) (
    input  wire        clk,
    input  wire        rst_n,
    output logic       uart_tx,

    input  wire [4:0]  phy_addr,
    input  wire [15:0] phy_bmsr,
    input  wire [15:0] phy_physr,
    input  wire [15:0] tx_cnt,
    input  wire [15:0] rx_cnt,
    input  wire [15:0] crc_cnt,
    input  wire [7:0]  cam_acks,
    input  wire [7:0]  cam_nacks,
    input  wire [15:0] cam_fps
);

    localparam int BIT_CYC = CLK_HZ / BAUD; // 434 cycles @ 50 MHz

    function automatic logic [7:0] hex_ch(input logic [3:0] n);
        return (n < 4'd10) ? (8'h30 + {4'd0, n}) : (8'h37 + {4'd0, n});
    endfunction

    logic [7:0]  msg [0:55];
    logic [5:0]  msg_idx;
    logic        sending;
    logic [25:0] sec_cnt;

    logic [9:0]  shreg;
    logic [3:0]  bit_cnt;
    logic [15:0] baud_cnt;
    logic        tx_active;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            uart_tx   <= 1'b1;
            sending   <= 1'b0;
            msg_idx   <= 6'd0;
            sec_cnt   <= 26'd0;
            tx_active <= 1'b0;
            bit_cnt   <= 4'd0;
            baud_cnt  <= 16'd0;
            shreg     <= 10'h3FF;
        end else begin
            // Low-level UART shifter
            if (tx_active) begin
                uart_tx <= shreg[0];
                if (baud_cnt >= BIT_CYC - 1) begin
                    baud_cnt <= 16'd0;
                    shreg    <= {1'b1, shreg[9:1]};
                    if (bit_cnt == 4'd9) begin
                        tx_active <= 1'b0;
                    end else begin
                        bit_cnt <= bit_cnt + 4'd1;
                    end
                end else begin
                    baud_cnt <= baud_cnt + 16'd1;
                end
            end else begin
                uart_tx <= 1'b1;
            end

            // 1 Hz message trigger
            if (!sending) begin
                if (sec_cnt >= CLK_HZ - 1) begin
                    sec_cnt <= 26'd0;
                    // "P=XX B=XXXX S=XXXX T=XXXX R=XXXX E=XXXX C=XX/XX F=XXXX\r\n" (56 chars)
                    msg[0]  <= "P"; msg[1]  <= "="; msg[2]  <= hex_ch({3'b0, phy_addr[4]}); msg[3]  <= hex_ch(phy_addr[3:0]); msg[4]  <= " ";
                    msg[5]  <= "B"; msg[6]  <= "="; msg[7]  <= hex_ch(phy_bmsr[15:12]); msg[8]  <= hex_ch(phy_bmsr[11:8]); msg[9]  <= hex_ch(phy_bmsr[7:4]); msg[10] <= hex_ch(phy_bmsr[3:0]); msg[11] <= " ";
                    msg[12] <= "S"; msg[13] <= "="; msg[14] <= hex_ch(phy_physr[15:12]); msg[15] <= hex_ch(phy_physr[11:8]); msg[16] <= hex_ch(phy_physr[7:4]); msg[17] <= hex_ch(phy_physr[3:0]); msg[18] <= " ";
                    msg[19] <= "T"; msg[20] <= "="; msg[21] <= hex_ch(tx_cnt[15:12]); msg[22] <= hex_ch(tx_cnt[11:8]); msg[23] <= hex_ch(tx_cnt[7:4]); msg[24] <= hex_ch(tx_cnt[3:0]); msg[25] <= " ";
                    msg[26] <= "R"; msg[27] <= "="; msg[28] <= hex_ch(rx_cnt[15:12]); msg[29] <= hex_ch(rx_cnt[11:8]); msg[30] <= hex_ch(rx_cnt[7:4]); msg[31] <= hex_ch(rx_cnt[3:0]); msg[32] <= " ";
                    msg[33] <= "E"; msg[34] <= "="; msg[35] <= hex_ch(crc_cnt[15:12]); msg[36] <= hex_ch(crc_cnt[11:8]); msg[37] <= hex_ch(crc_cnt[7:4]); msg[38] <= hex_ch(crc_cnt[3:0]); msg[39] <= " ";
                    msg[40] <= "C"; msg[41] <= "="; msg[42] <= hex_ch(cam_acks[7:4]); msg[43] <= hex_ch(cam_acks[3:0]); msg[44] <= "/"; msg[45] <= hex_ch(cam_nacks[7:4]); msg[46] <= hex_ch(cam_nacks[3:0]); msg[47] <= " ";
                    msg[48] <= "F"; msg[49] <= "="; msg[50] <= hex_ch(cam_fps[15:12]); msg[51] <= hex_ch(cam_fps[11:8]); msg[52] <= hex_ch(cam_fps[7:4]); msg[53] <= hex_ch(cam_fps[3:0]);
                    msg[54] <= 8'h0D; msg[55] <= 8'h0A;
                    msg_idx <= 6'd0;
                    sending <= 1'b1;
                end else begin
                    sec_cnt <= sec_cnt + 26'd1;
                end
            end else if (!tx_active) begin
                shreg     <= {1'b1, msg[msg_idx], 1'b0};
                tx_active <= 1'b1;
                bit_cnt   <= 4'd0;
                baud_cnt  <= 16'd0;
                if (msg_idx == 6'd55) begin
                    sending <= 1'b0;
                end else begin
                    msg_idx <= msg_idx + 6'd1;
                end
            end
        end
    end

endmodule
`default_nettype wire
