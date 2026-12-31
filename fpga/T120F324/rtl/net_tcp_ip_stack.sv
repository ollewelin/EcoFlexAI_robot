// =============================================================================
// net_tcp_ip_stack.sv : Pure SystemVerilog ARP + ICMP Ping + TCP/IP Server
// =============================================================================
// Full hardware TCP/IP server (no CPU / no lwIP) at 50 MHz sys_clk:
//   - ARP Responder (EtherType 0x0806)
//   - ICMP Echo Responder (ping 192.168.1.50)
//   - Bidirectional TCP Server on TCP_PORT (default 5000):
//       * Full 3-way handshake (SYN -> SYN-ACK with MSS=1024 -> ACK)
//       * 4 KB BRAM TX sliding-window ring buffer (up to 3x 1024B in flight,
//         avoiding Linux 40 ms Delayed-ACK stall -> >50 Mbit/s throughput!)
//       * Automatic retransmission on 30 ms timeout
//       * Clean FIN / RST handling and seamless reconnect on new SYN
//       * Full IPv4 header checksum + TCP pseudo-header & payload checksum
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module net_tcp_ip_stack #(
    parameter logic [47:0] MY_MAC         = 48'h00_12_34_56_78_9A,
    parameter logic [31:0] MY_IP          = {8'd192, 8'd168, 8'd1, 8'd50},
    parameter logic [15:0] TCP_PORT       = 16'd5000,
    parameter logic [15:0] UDP_VIDEO_PORT = 16'd5002,
    parameter int          CLK_HZ         = 50_000_000,
    parameter bit          SIM_FAST       = 1'b0
) (
    input  wire         clk,
    input  wire         rst_n,

    // MAC RX Buffer interface
    input  wire         mac_rx_valid,
    input  wire [10:0]  mac_rx_len,
    output logic        mac_rx_ack,
    output logic [10:0] mac_rx_raddr,
    input  wire [7:0]   mac_rx_rdata,

    // MAC TX Buffer interface
    output logic        mac_tx_we,
    output logic [10:0] mac_tx_waddr,
    output logic [7:0]  mac_tx_wdata,
    output logic        mac_tx_start,
    output logic [10:0] mac_tx_len,
    input  wire         mac_tx_busy,

    // Application Bidirectional TCP Stream Interface
    output logic        tcp_connected,
    output logic        app_rx_valid,
    output logic [7:0]  app_rx_data,

    input  wire         app_tx_valid,
    input  wire [7:0]   app_tx_data,
    input  wire         app_tx_flush,   // assert to flush short packets immediately
    output logic        app_tx_ready,

    // Diagnostic counters
    output logic [31:0] tcp_tx_bytes_cnt,
    output logic [31:0] tcp_rx_bytes_cnt,
    output logic [15:0] tcp_rtx_cnt,

    // Optional 1 Hz UDP broadcast telemetry beacon (255.255.255.255:5001)
    input  wire         beacon_en,
    input  wire [127:0] beacon_payload,

    // Fast UDP Video TX Stream Interface (to connected TCP peer on UDP_VIDEO_PORT)
    input  wire         udp_tx_req,      // hold high when a UDP packet is ready
    input  wire [10:0]  udp_tx_len,      // UDP payload length (bytes, e.g. 1040)
    output logic        udp_tx_grant,    // 1-cycle pulse when stack accepts packet
    output logic [10:0] udp_tx_idx,      // requested payload byte index 0..len-1
    input  wire [7:0]   udp_tx_data      // payload byte (1-cycle latency allowed)
);

    localparam int RTX_TIMEOUT_CYCLES   = SIM_FAST ? 5000 : ((CLK_HZ / 1000) * 60); // 60 ms (>40ms Linux Delayed ACK)
    localparam int FLUSH_TIMEOUT_CYCLES = SIM_FAST ? 3000 : ((CLK_HZ / 1000) * 1);  // 1 ms
    localparam int MAX_SEG_SIZE         = 1024;
    localparam int MAX_IN_FLIGHT        = 3072; // 3 segments in flight -> defeats Delayed ACK

    // =========================================================================
    // 4 KB TCP TX Ring Buffer (BRAM)
    // =========================================================================
    (* ram_style = "block" *) logic [7:0] tx_ring [0:4095];
    logic [31:0] wr_ptr;     // next byte sequence number to write from app
    logic [31:0] snd_una;    // oldest unacknowledged sequence number
    logic [31:0] snd_nxt;    // next sequence number to transmit
    logic [11:0] ring_raddr;
    logic [7:0]  ring_rdata;

    logic [31:0] ring_used;
    assign ring_used    = wr_ptr - snd_una;
    assign app_tx_ready = tcp_connected && (ring_used < 32'd3840);

    always_ff @(posedge clk) begin
        if (app_tx_valid && app_tx_ready) begin
            tx_ring[wr_ptr[11:0]] <= app_tx_data;
        end
        ring_rdata <= tx_ring[ring_raddr];
    end

    // =========================================================================
    // TCP Connection State
    // =========================================================================
    typedef enum logic [1:0] {
        TCP_LISTEN      = 2'd0,
        TCP_SYN_RCVD    = 2'd1,
        TCP_ESTABLISHED = 2'd2
    } tcp_state_t;

    tcp_state_t  tcp_state;
    logic [47:0] peer_mac;
    logic [31:0] peer_ip;
    logic [15:0] peer_port;
    logic [15:0] peer_wnd;
    logic [31:0] rcv_nxt;
    logic [31:0] tick_cnt;
    logic [15:0] ip_id_cnt;

    // Pending TX control flags
    logic        pend_arp_reply;
    logic [47:0] arp_req_mac;
    logic [31:0] arp_req_ip;

    logic        pend_icmp_reply;
    logic [47:0] icmp_req_mac;
    logic [31:0] icmp_req_ip;
    logic [10:0] icmp_total_len;

    logic        pend_tcp_synack;
    logic        pend_tcp_ack;
    logic        pend_tcp_finack;
    logic        pend_beacon;
    logic [25:0] beacon_timer;
    logic        flush_latched;
    logic [23:0] flush_timer;
    logic [23:0] rtx_timer;
    logic [7:0]  rtx_retries;

    assign tcp_connected = (tcp_state == TCP_ESTABLISHED);

    // =========================================================================
    // RX Packet Parser (reads headers from MAC RX BRAM)
    // =========================================================================
    typedef enum logic [3:0] {
        P_IDLE,
        P_HDR_READ,
        P_HDR_WAIT,
        P_CLASSIFY,
        P_TCP_RX_PAYLOAD,
        P_ICMP_COPY,
        P_DONE
    } parse_state_t;

    parse_state_t p_state;
    logic [6:0]   hdr_idx;
    logic [7:0]   hdr [0:63];     // First 64 bytes of RX Ethernet frame
    logic [10:0]  rx_pay_off;
    logic [10:0]  rx_pay_rem;
    logic [10:0]  icmp_copy_idx;
    logic         rx_read_wait;

    // Parsed header fields (combinatorial from hdr[])
    wire [15:0] rx_eth_type = {hdr[12], hdr[13]};
    wire [47:0] rx_src_mac  = {hdr[6], hdr[7], hdr[8], hdr[9], hdr[10], hdr[11]};
    wire [3:0]  rx_ip_ver   = hdr[14][7:4];
    wire [5:0]  rx_ip_ihl   = {hdr[14][3:0], 2'b00}; // IHL in bytes (normally 20)
    wire [15:0] rx_ip_len   = {hdr[16], hdr[17]};
    wire [7:0]  rx_ip_proto = hdr[23];
    wire [31:0] rx_src_ip   = {hdr[26], hdr[27], hdr[28], hdr[29]};
    wire [31:0] rx_dst_ip   = {hdr[30], hdr[31], hdr[32], hdr[33]};

    // ARP fields
    wire [15:0] rx_arp_op   = {hdr[20], hdr[21]};
    wire [47:0] rx_arp_sha  = {hdr[22], hdr[23], hdr[24], hdr[25], hdr[26], hdr[27]};
    wire [31:0] rx_arp_spa  = {hdr[28], hdr[29], hdr[30], hdr[31]};
    wire [31:0] rx_arp_tpa  = {hdr[38], hdr[39], hdr[40], hdr[41]};

    // TCP fields (assuming standard 20-byte IPv4 header: offset 34)
    wire [15:0] rx_tcp_sport = {hdr[34], hdr[35]};
    wire [15:0] rx_tcp_dport = {hdr[36], hdr[37]};
    wire [31:0] rx_tcp_seq   = {hdr[38], hdr[39], hdr[40], hdr[41]};
    wire [31:0] rx_tcp_ack   = {hdr[42], hdr[43], hdr[44], hdr[45]};
    wire [5:0]  rx_tcp_doff  = {hdr[46][7:4], 2'b00}; // TCP header len in bytes
    wire [7:0]  rx_tcp_flags = hdr[47];
    wire [15:0] rx_tcp_wnd   = {hdr[48], hdr[49]};

    localparam logic [7:0] TCP_FIN = 8'h01;
    localparam logic [7:0] TCP_SYN = 8'h02;
    localparam logic [7:0] TCP_RST = 8'h04;
    localparam logic [7:0] TCP_PSH = 8'h08;
    localparam logic [7:0] TCP_ACK = 8'h10;

    // ICMP scratch buffer (holds up to 128-byte ping payload)
    logic [7:0] icmp_buf [0:127];

    // =========================================================================
    // TX Frame Builder (ARP / ICMP / TCP with on-the-fly IP & TCP checksums)
    // =========================================================================
    typedef enum logic [3:0] {
        T_IDLE,
        T_ARP_BUILD,
        T_ICMP_BUILD,
        T_BEACON_BUILD,
        T_UDP_HDR,
        T_UDP_DATA_WAIT,
        T_UDP_DATA,
        T_TCP_HDR,
        T_TCP_DATA_WAIT,
        T_TCP_DATA,
        T_PATCH_IP_CSUM0,
        T_PATCH_IP_CSUM1,
        T_PATCH_TCP_CSUM0,
        T_PATCH_TCP_CSUM1,
        T_LAUNCH
    } tx_build_t;

    tx_build_t   t_state;
    logic [10:0] t_idx;
    logic [10:0] t_frame_len;
    logic [10:0] t_tcp_hdr_len;
    logic [10:0] t_tcp_pay_len;
    logic [10:0] t_tcp_tot_len;
    logic [15:0] t_ip_tot_len;
    logic [7:0]  t_tcp_flags;
    logic [31:0] t_tcp_seq;
    logic [31:0] t_tcp_ack;
    logic        t_is_tcp;
    logic        t_is_icmp;
    logic [31:0] ip_csum_acc;
    logic [31:0] tcp_csum_acc;
    logic [7:0]  csum_hi_byte;
    logic [15:0] ip_csum_final;
    logic [15:0] tcp_csum_final;

    function automatic logic [15:0] fold_csum(input logic [31:0] acc);
        logic [31:0] s1, s2;
        s1 = {16'd0, acc[15:0]} + {16'd0, acc[31:16]};
        s2 = {16'd0, s1[15:0]}  + {16'd0, s1[31:16]};
        return ~s2[15:0];
    endfunction

    // Helper: byte of ARP reply (42 bytes)
    function automatic logic [7:0] arp_reply_byte(input logic [5:0] idx);
        case (idx)
            6'd0:  return arp_req_mac[47:40];
            6'd1:  return arp_req_mac[39:32];
            6'd2:  return arp_req_mac[31:24];
            6'd3:  return arp_req_mac[23:16];
            6'd4:  return arp_req_mac[15:8];
            6'd5:  return arp_req_mac[7:0];
            6'd6:  return MY_MAC[47:40];
            6'd7:  return MY_MAC[39:32];
            6'd8:  return MY_MAC[31:24];
            6'd9:  return MY_MAC[23:16];
            6'd10: return MY_MAC[15:8];
            6'd11: return MY_MAC[7:0];
            6'd12: return 8'h08;
            6'd13: return 8'h06;
            6'd14: return 8'h00;
            6'd15: return 8'h01;
            6'd16: return 8'h08;
            6'd17: return 8'h00;
            6'd18: return 8'h06;
            6'd19: return 8'h04;
            6'd20: return 8'h00;
            6'd21: return 8'h02; // Reply
            6'd22: return MY_MAC[47:40];
            6'd23: return MY_MAC[39:32];
            6'd24: return MY_MAC[31:24];
            6'd25: return MY_MAC[23:16];
            6'd26: return MY_MAC[15:8];
            6'd27: return MY_MAC[7:0];
            6'd28: return MY_IP[31:24];
            6'd29: return MY_IP[23:16];
            6'd30: return MY_IP[15:8];
            6'd31: return MY_IP[7:0];
            6'd32: return arp_req_mac[47:40];
            6'd33: return arp_req_mac[39:32];
            6'd34: return arp_req_mac[31:24];
            6'd35: return arp_req_mac[23:16];
            6'd36: return arp_req_mac[15:8];
            6'd37: return arp_req_mac[7:0];
            6'd38: return arp_req_ip[31:24];
            6'd39: return arp_req_ip[23:16];
            6'd40: return arp_req_ip[15:8];
            6'd41: return arp_req_ip[7:0];
            default: return 8'h00;
        endcase
    endfunction

    // Helper: byte of TCP/IP/Ethernet header (bytes 0..57; 54..57 = MSS=1024 on SYN)
    function automatic logic [7:0] tcp_hdr_byte(input logic [5:0] idx);
        case (idx)
            // Ethernet (0..13)
            6'd0:  return peer_mac[47:40];
            6'd1:  return peer_mac[39:32];
            6'd2:  return peer_mac[31:24];
            6'd3:  return peer_mac[23:16];
            6'd4:  return peer_mac[15:8];
            6'd5:  return peer_mac[7:0];
            6'd6:  return MY_MAC[47:40];
            6'd7:  return MY_MAC[39:32];
            6'd8:  return MY_MAC[31:24];
            6'd9:  return MY_MAC[23:16];
            6'd10: return MY_MAC[15:8];
            6'd11: return MY_MAC[7:0];
            6'd12: return 8'h08;
            6'd13: return 8'h00;
            // IPv4 (14..33)
            6'd14: return 8'h45;
            6'd15: return 8'h00;
            6'd16: return t_ip_tot_len[15:8];
            6'd17: return t_ip_tot_len[7:0];
            6'd18: return ip_id_cnt[15:8];
            6'd19: return ip_id_cnt[7:0];
            6'd20: return 8'h40; // DF
            6'd21: return 8'h00;
            6'd22: return 8'd64; // TTL
            6'd23: return 8'd6;  // TCP
            6'd24: return 8'h00; // IP csum placeholder
            6'd25: return 8'h00;
            6'd26: return MY_IP[31:24];
            6'd27: return MY_IP[23:16];
            6'd28: return MY_IP[15:8];
            6'd29: return MY_IP[7:0];
            6'd30: return peer_ip[31:24];
            6'd31: return peer_ip[23:16];
            6'd32: return peer_ip[15:8];
            6'd33: return peer_ip[7:0];
            // TCP (34..53, + optional 54..57 MSS=1024)
            6'd34: return TCP_PORT[15:8];
            6'd35: return TCP_PORT[7:0];
            6'd36: return peer_port[15:8];
            6'd37: return peer_port[7:0];
            6'd38: return t_tcp_seq[31:24];
            6'd39: return t_tcp_seq[23:16];
            6'd40: return t_tcp_seq[15:8];
            6'd41: return t_tcp_seq[7:0];
            6'd42: return t_tcp_ack[31:24];
            6'd43: return t_tcp_ack[23:16];
            6'd44: return t_tcp_ack[15:8];
            6'd45: return t_tcp_ack[7:0];
            6'd46: return (t_tcp_hdr_len == 11'd24) ? 8'h60 : 8'h50;
            6'd47: return t_tcp_flags;
            6'd48: return 8'h10; // Window = 4096 bytes
            6'd49: return 8'h00;
            6'd50: return 8'h00; // TCP csum placeholder
            6'd51: return 8'h00;
            6'd52: return 8'h00;
            6'd53: return 8'h00;
            // MSS = 1024 option (only for SYN-ACK)
            6'd54: return 8'h02;
            6'd55: return 8'h04;
            6'd56: return 8'h04;
            6'd57: return 8'h00;
            default: return 8'h00;
        endcase
    endfunction

    // =========================================================================
    // Main Sequential Logic (RX Parser + TCP State + TX Builder)
    // =========================================================================
    logic [31:0] unsent_bytes;
    logic [31:0] in_flight_bytes;
    assign unsent_bytes    = wr_ptr - snd_nxt;
    assign in_flight_bytes = snd_nxt - snd_una;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            tick_cnt         <= 32'h1234_5678;
            ip_id_cnt        <= 16'd1;
            tcp_state        <= TCP_LISTEN;
            peer_mac         <= 48'd0;
            peer_ip          <= 32'd0;
            peer_port        <= 16'd0;
            peer_wnd         <= 16'd4096;
            rcv_nxt          <= 32'd0;
            wr_ptr           <= 32'd0;
            snd_una          <= 32'd0;
            snd_nxt          <= 32'd0;
            ring_raddr       <= 12'd0;

            pend_arp_reply   <= 1'b0;
            arp_req_mac      <= 48'd0;
            arp_req_ip       <= 32'd0;
            pend_icmp_reply  <= 1'b0;
            icmp_req_mac     <= 48'd0;
            icmp_req_ip      <= 32'd0;
            icmp_total_len   <= 11'd0;
            pend_tcp_synack  <= 1'b0;
            pend_tcp_ack     <= 1'b0;
            pend_tcp_finack  <= 1'b0;
            pend_beacon      <= 1'b0;
            beacon_timer     <= 26'd0;
            flush_latched    <= 1'b0;
            flush_timer      <= 24'd0;
            rtx_timer        <= 24'd0;
            rtx_retries      <= 8'd0;

            p_state          <= P_IDLE;
            hdr_idx          <= 7'd0;
            rx_pay_off       <= 11'd0;
            rx_pay_rem       <= 11'd0;
            icmp_copy_idx    <= 11'd0;
            rx_read_wait     <= 1'b0;
            mac_rx_ack       <= 1'b0;
            mac_rx_raddr     <= 11'd0;
            app_rx_valid     <= 1'b0;
            app_rx_data      <= 8'h00;

            t_state          <= T_IDLE;
            t_idx            <= 11'd0;
            t_frame_len      <= 11'd0;
            t_tcp_hdr_len    <= 11'd20;
            t_tcp_pay_len    <= 11'd0;
            t_tcp_tot_len    <= 11'd20;
            t_ip_tot_len     <= 16'd40;
            t_tcp_flags      <= 8'h00;
            t_tcp_seq        <= 32'd0;
            t_tcp_ack        <= 32'd0;
            t_is_tcp         <= 1'b0;
            t_is_icmp        <= 1'b0;
            ip_csum_acc      <= 32'd0;
            tcp_csum_acc     <= 32'd0;
            csum_hi_byte     <= 8'h00;
            mac_tx_we        <= 1'b0;
            mac_tx_waddr     <= 11'd0;
            mac_tx_wdata     <= 8'h00;
            mac_tx_start     <= 1'b0;
            mac_tx_len       <= 11'd0;
            udp_tx_grant     <= 1'b0;
            udp_tx_idx       <= 11'd0;

            tcp_tx_bytes_cnt <= 32'd0;
            tcp_rx_bytes_cnt <= 32'd0;
            tcp_rtx_cnt      <= 16'd0;
        end else begin
            tick_cnt     <= tick_cnt + 32'd1;
            mac_rx_ack   <= 1'b0;
            mac_tx_we    <= 1'b0;
            mac_tx_start <= 1'b0;
            app_rx_valid <= 1'b0;
            udp_tx_grant <= 1'b0;

            // Application TX write pointer advance
            if (app_tx_valid && app_tx_ready) begin
                wr_ptr <= wr_ptr + 32'd1;
            end
            if (app_tx_flush && tcp_connected) begin
                flush_latched <= 1'b1;
            end

            // 1 Hz UDP broadcast diagnostic beacon
            if (beacon_en && !SIM_FAST) begin
                if (beacon_timer >= CLK_HZ - 1) begin
                    beacon_timer <= 26'd0;
                    pend_beacon  <= 1'b1;
                end else begin
                    beacon_timer <= beacon_timer + 26'd1;
                end
            end

            // Flush timer for partial segments (< 1024 B)
            if (tcp_connected && unsent_bytes > 32'd0) begin
                if (flush_timer < FLUSH_TIMEOUT_CYCLES)
                    flush_timer <= flush_timer + 24'd1;
            end else begin
                flush_timer <= 24'd0;
            end

            // Retransmit timer
            if ((tcp_state == TCP_ESTABLISHED && snd_una != snd_nxt) || (tcp_state == TCP_SYN_RCVD)) begin
                if (rtx_timer >= RTX_TIMEOUT_CYCLES) begin
                    rtx_timer <= 24'd0;
                    if (rtx_retries >= 8'd50) begin
                        // Peer gone -> reset to LISTEN
                        tcp_state   <= TCP_LISTEN;
                        rtx_retries <= 8'd0;
                    end else begin
                        rtx_retries <= rtx_retries + 8'd1;
                        tcp_rtx_cnt <= tcp_rtx_cnt + 16'd1;
                        if (tcp_state == TCP_SYN_RCVD) begin
                            pend_tcp_synack <= 1'b1;
                        end else begin
                            snd_nxt <= snd_una; // Rewind and retransmit!
                        end
                    end
                end else begin
                    rtx_timer <= rtx_timer + 24'd1;
                end
            end else begin
                rtx_timer   <= 24'd0;
                rtx_retries <= 8'd0;
            end

            // =================================================================
            // 1. RX Packet Parser FSM
            // =================================================================
            case (p_state)
                P_IDLE: begin
                    if (mac_rx_valid && !mac_rx_ack) begin
                        hdr_idx      <= 7'd0;
                        mac_rx_raddr <= 11'd0;
                        p_state      <= P_HDR_WAIT;
                    end
                end

                P_HDR_WAIT: begin
                    // Prime pipeline: addr 0 is being read, request addr 1
                    mac_rx_raddr <= 11'd1;
                    p_state      <= P_HDR_READ;
                end

                P_HDR_READ: begin
                    // Pipelined 1 byte/cycle: store byte hdr_idx, request hdr_idx+2
                    hdr[hdr_idx[5:0]] <= mac_rx_rdata;
                    if (hdr_idx == 7'd53 || {4'd0, hdr_idx} + 11'd1 >= mac_rx_len) begin
                        p_state <= P_CLASSIFY;
                    end else begin
                        hdr_idx      <= hdr_idx + 7'd1;
                        mac_rx_raddr <= {4'd0, hdr_idx} + 11'd2;
                    end
                end

                P_CLASSIFY: begin
                    // ARP Request for MY_IP
                    if (rx_eth_type == 16'h0806 && mac_rx_len >= 11'd42 &&
                        rx_arp_op == 16'h0001 && rx_arp_tpa == MY_IP) begin
                        arp_req_mac    <= rx_arp_sha;
                        arp_req_ip     <= rx_arp_spa;
                        pend_arp_reply <= 1'b1;
                        p_state        <= P_DONE;
                    end
                    // IPv4 to MY_IP (IHL == 20 bytes)
                    else if (rx_eth_type == 16'h0800 && rx_ip_ver == 4'd4 &&
                             rx_ip_ihl == 6'd20 && rx_dst_ip == MY_IP) begin
                        // ICMP Echo Request (proto 1, type 8)
                        if (rx_ip_proto == 8'd1 && hdr[34] == 8'd8 && hdr[35] == 8'd0 &&
                            rx_ip_len <= 16'd148 && !pend_icmp_reply) begin
                            icmp_req_mac   <= rx_src_mac;
                            icmp_req_ip    <= rx_src_ip;
                            icmp_total_len <= rx_ip_len[10:0] - 11'd20; // ICMP len
                            icmp_copy_idx  <= 11'd0;
                            mac_rx_raddr   <= 11'd34;
                            rx_read_wait   <= 1'b1;
                            p_state        <= P_ICMP_COPY;
                        end
                        // TCP to TCP_PORT (proto 6)
                        else if (rx_ip_proto == 8'd6 && rx_tcp_dport == TCP_PORT &&
                                 rx_tcp_doff >= 6'd20) begin
                            logic [15:0] calc_pay_len;
                            calc_pay_len = (rx_ip_len > (16'd20 + {10'd0, rx_tcp_doff})) ?
                                           (rx_ip_len - 16'd20 - {10'd0, rx_tcp_doff}) : 16'd0;

                            // RST -> drop connection
                            if ((rx_tcp_flags & TCP_RST) != 8'h00) begin
                                if (tcp_state != TCP_LISTEN && rx_src_ip == peer_ip && rx_tcp_sport == peer_port) begin
                                    tcp_state <= TCP_LISTEN;
                                end
                                p_state <= P_DONE;
                            end
                            // SYN -> start new connection (also allows clean reconnect)
                            else if ((rx_tcp_flags & TCP_SYN) != 8'h00) begin
                                peer_mac        <= rx_src_mac;
                                peer_ip         <= rx_src_ip;
                                peer_port       <= rx_tcp_sport;
                                peer_wnd        <= (rx_tcp_wnd == 16'd0) ? 16'd1024 : rx_tcp_wnd;
                                rcv_nxt         <= rx_tcp_seq + 32'd1;
                                snd_una         <= tick_cnt;
                                snd_nxt         <= tick_cnt;
                                wr_ptr          <= tick_cnt + 32'd1;
                                tcp_state       <= TCP_SYN_RCVD;
                                pend_tcp_synack <= 1'b1;
                                pend_tcp_ack    <= 1'b0;
                                pend_tcp_finack <= 1'b0;
                                rtx_timer       <= 24'd0;
                                rtx_retries     <= 8'd0;
                                p_state         <= P_DONE;
                            end
                            // ACK in SYN_RCVD -> complete handshake
                            else if (tcp_state == TCP_SYN_RCVD &&
                                     rx_src_ip == peer_ip && rx_tcp_sport == peer_port &&
                                     ((rx_tcp_flags & TCP_ACK) != 8'h00)) begin
                                if (rx_tcp_ack == snd_una + 32'd1) begin
                                    snd_una     <= snd_una + 32'd1;
                                    snd_nxt     <= snd_una + 32'd1;
                                    wr_ptr      <= snd_una + 32'd1;
                                    peer_wnd    <= (rx_tcp_wnd == 16'd0) ? 16'd1024 : rx_tcp_wnd;
                                    tcp_state   <= TCP_ESTABLISHED;
                                    rtx_timer   <= 24'd0;
                                    rtx_retries <= 8'd0;
                                end
                                p_state <= P_DONE;
                            end
                            // Established traffic
                            else if (tcp_state == TCP_ESTABLISHED &&
                                     rx_src_ip == peer_ip && rx_tcp_sport == peer_port) begin
                                // Update peer window
                                peer_wnd <= rx_tcp_wnd;

                                // Process ACK
                                if ((rx_tcp_flags & TCP_ACK) != 8'h00) begin
                                    logic [31:0] ack_adv;
                                    ack_adv = rx_tcp_ack - snd_una;
                                    if (ack_adv > 32'd0 && ack_adv <= (snd_nxt - snd_una)) begin
                                        snd_una     <= rx_tcp_ack;
                                        rtx_timer   <= 24'd0;
                                        rtx_retries <= 8'd0;
                                    end
                                end

                                // Process FIN
                                if ((rx_tcp_flags & TCP_FIN) != 8'h00) begin
                                    rcv_nxt         <= rx_tcp_seq + {16'd0, calc_pay_len} + 32'd1;
                                    pend_tcp_finack <= 1'b1;
                                    tcp_state       <= TCP_LISTEN;
                                    p_state         <= P_DONE;
                                end
                                // Process in-order payload
                                else if (calc_pay_len > 16'd0 && rx_tcp_seq == rcv_nxt) begin
                                    rx_pay_off   <= 11'd34 + {5'd0, rx_tcp_doff};
                                    rx_pay_rem   <= calc_pay_len[10:0];
                                    mac_rx_raddr <= 11'd34 + {5'd0, rx_tcp_doff};
                                    rx_read_wait <= 1'b1;
                                    p_state      <= P_TCP_RX_PAYLOAD;
                                end else if (calc_pay_len > 16'd0) begin
                                    // Out-of-order / duplicate -> send dup ACK
                                    pend_tcp_ack <= 1'b1;
                                    p_state      <= P_DONE;
                                end else begin
                                    p_state <= P_DONE;
                                end
                            end else begin
                                p_state <= P_DONE;
                            end
                        end else begin
                            p_state <= P_DONE;
                        end
                    end else begin
                        p_state <= P_DONE;
                    end
                end

                P_ICMP_COPY: begin
                    if (rx_read_wait) begin
                        rx_read_wait <= 1'b0;
                    end else begin
                        icmp_buf[icmp_copy_idx[6:0]] <= mac_rx_rdata;
                        if (icmp_copy_idx + 11'd1 >= icmp_total_len || icmp_copy_idx == 11'd127) begin
                            pend_icmp_reply <= 1'b1;
                            p_state         <= P_DONE;
                        end else begin
                            icmp_copy_idx <= icmp_copy_idx + 11'd1;
                            mac_rx_raddr  <= 11'd34 + icmp_copy_idx + 11'd1;
                            rx_read_wait  <= 1'b1;
                        end
                    end
                end

                P_TCP_RX_PAYLOAD: begin
                    if (rx_read_wait) begin
                        rx_read_wait <= 1'b0;
                    end else begin
                        app_rx_valid     <= 1'b1;
                        app_rx_data      <= mac_rx_rdata;
                        rcv_nxt          <= rcv_nxt + 32'd1;
                        tcp_rx_bytes_cnt <= tcp_rx_bytes_cnt + 32'd1;
                        if (rx_pay_rem <= 11'd1) begin
                            pend_tcp_ack <= 1'b1;
                            p_state      <= P_DONE;
                        end else begin
                            rx_pay_rem   <= rx_pay_rem - 11'd1;
                            rx_pay_off   <= rx_pay_off + 11'd1;
                            mac_rx_raddr <= rx_pay_off + 11'd1;
                            rx_read_wait <= 1'b1;
                        end
                    end
                end

                P_DONE: begin
                    mac_rx_ack <= 1'b1;
                    p_state    <= P_IDLE;
                end

                default: p_state <= P_IDLE;
            endcase

            // =================================================================
            // 2. TX Frame Builder FSM
            // =================================================================
            case (t_state)
                T_IDLE: begin
                    if (!mac_tx_busy && !mac_tx_start) begin
                        // Priority 1: ARP Reply
                        if (pend_arp_reply) begin
                            pend_arp_reply <= 1'b0;
                            t_idx          <= 11'd0;
                            t_frame_len    <= 11'd42;
                            t_state        <= T_ARP_BUILD;
                        end
                        // Priority 2: ICMP Echo Reply
                        else if (pend_icmp_reply) begin
                            pend_icmp_reply <= 1'b0;
                            t_idx           <= 11'd0;
                            t_ip_tot_len    <= 16'd20 + {5'd0, icmp_total_len};
                            t_frame_len     <= 11'd34 + icmp_total_len;
                            ip_csum_acc     <= 32'd0;
                            tcp_csum_acc    <= 32'd0; // reused for ICMP checksum
                            ip_id_cnt       <= ip_id_cnt + 16'd1;
                            t_is_icmp       <= 1'b1;
                            t_is_tcp        <= 1'b0;
                            t_state         <= T_ICMP_BUILD;
                        end
                        // Priority 3: TCP SYN-ACK
                        else if (pend_tcp_synack) begin
                            pend_tcp_synack <= 1'b0;
                            t_idx           <= 11'd0;
                            t_tcp_hdr_len   <= 11'd24; // includes MSS=1024
                            t_tcp_pay_len   <= 11'd0;
                            t_tcp_tot_len   <= 11'd24;
                            t_ip_tot_len    <= 16'd44;
                            t_frame_len     <= 11'd58;
                            t_tcp_flags     <= TCP_SYN | TCP_ACK;
                            t_tcp_seq       <= snd_una;
                            t_tcp_ack       <= rcv_nxt;
                            ip_csum_acc     <= 32'd0;
                            // Seed TCP checksum with IPv4 pseudo-header
                            tcp_csum_acc    <= {16'd0, MY_IP[31:16]} + {16'd0, MY_IP[15:0]} +
                                               {16'd0, peer_ip[31:16]} + {16'd0, peer_ip[15:0]} +
                                               32'd6 + 32'd24;
                            ip_id_cnt       <= ip_id_cnt + 16'd1;
                            t_is_tcp        <= 1'b1;
                            t_is_icmp       <= 1'b0;
                            t_state         <= T_TCP_HDR;
                        end
                        // Priority 4: TCP FIN-ACK
                        else if (pend_tcp_finack) begin
                            pend_tcp_finack <= 1'b0;
                            t_idx           <= 11'd0;
                            t_tcp_hdr_len   <= 11'd20;
                            t_tcp_pay_len   <= 11'd0;
                            t_tcp_tot_len   <= 11'd20;
                            t_ip_tot_len    <= 16'd40;
                            t_frame_len     <= 11'd54;
                            t_tcp_flags     <= TCP_FIN | TCP_ACK;
                            t_tcp_seq       <= snd_nxt;
                            t_tcp_ack       <= rcv_nxt;
                            ip_csum_acc     <= 32'd0;
                            tcp_csum_acc    <= {16'd0, MY_IP[31:16]} + {16'd0, MY_IP[15:0]} +
                                               {16'd0, peer_ip[31:16]} + {16'd0, peer_ip[15:0]} +
                                               32'd6 + 32'd20;
                            ip_id_cnt       <= ip_id_cnt + 16'd1;
                            t_is_tcp        <= 1'b1;
                            t_is_icmp       <= 1'b0;
                            t_state         <= T_TCP_HDR;
                        end
                        // Priority 5: TCP Data Segment (or piggybacked ACK)
                        else if (tcp_state == TCP_ESTABLISHED &&
                                 unsent_bytes > 32'd0 &&
                                 in_flight_bytes < MAX_IN_FLIGHT &&
                                 in_flight_bytes < {16'd0, peer_wnd} &&
                                 (unsent_bytes >= MAX_SEG_SIZE || flush_latched || flush_timer >= FLUSH_TIMEOUT_CYCLES)) begin
                            logic [10:0] seg_len;
                            logic [31:0] wnd_rem;
                            wnd_rem = ({16'd0, peer_wnd} > in_flight_bytes) ? ({16'd0, peer_wnd} - in_flight_bytes) : 32'd0;
                            if (unsent_bytes >= MAX_SEG_SIZE && wnd_rem >= MAX_SEG_SIZE)
                                seg_len = 11'd1024;
                            else if (unsent_bytes <= wnd_rem)
                                seg_len = unsent_bytes[10:0];
                            else
                                seg_len = wnd_rem[10:0];

                            if (seg_len > 11'd0) begin
                                pend_tcp_ack     <= 1'b0;
                                flush_latched    <= 1'b0;
                                flush_timer      <= 24'd0;
                                t_idx            <= 11'd0;
                                t_tcp_hdr_len    <= 11'd20;
                                t_tcp_pay_len    <= seg_len;
                                t_tcp_tot_len    <= 11'd20 + seg_len;
                                t_ip_tot_len     <= 16'd40 + {5'd0, seg_len};
                                t_frame_len      <= 11'd54 + seg_len;
                                t_tcp_flags      <= TCP_ACK | TCP_PSH;
                                t_tcp_seq        <= snd_nxt;
                                t_tcp_ack        <= rcv_nxt;
                                ring_raddr       <= snd_nxt[11:0];
                                snd_nxt          <= snd_nxt + {21'd0, seg_len};
                                tcp_tx_bytes_cnt <= tcp_tx_bytes_cnt + {21'd0, seg_len};
                                ip_csum_acc      <= 32'd0;
                                tcp_csum_acc     <= {16'd0, MY_IP[31:16]} + {16'd0, MY_IP[15:0]} +
                                                    {16'd0, peer_ip[31:16]} + {16'd0, peer_ip[15:0]} +
                                                    32'd6 + {21'd0, (11'd20 + seg_len)};
                                ip_id_cnt        <= ip_id_cnt + 16'd1;
                                t_is_tcp         <= 1'b1;
                                t_is_icmp        <= 1'b0;
                                t_state          <= T_TCP_HDR;
                            end
                        end
                        // Priority 6: Pure TCP ACK
                        else if (tcp_state == TCP_ESTABLISHED && pend_tcp_ack) begin
                            pend_tcp_ack  <= 1'b0;
                            t_idx         <= 11'd0;
                            t_tcp_hdr_len <= 11'd20;
                            t_tcp_pay_len <= 11'd0;
                            t_tcp_tot_len <= 11'd20;
                            t_ip_tot_len  <= 16'd40;
                            t_frame_len   <= 11'd54;
                            t_tcp_flags   <= TCP_ACK;
                            t_tcp_seq     <= snd_nxt;
                            t_tcp_ack     <= rcv_nxt;
                            ip_csum_acc   <= 32'd0;
                            tcp_csum_acc  <= {16'd0, MY_IP[31:16]} + {16'd0, MY_IP[15:0]} +
                                             {16'd0, peer_ip[31:16]} + {16'd0, peer_ip[15:0]} +
                                             32'd6 + 32'd20;
                            ip_id_cnt     <= ip_id_cnt + 16'd1;
                            t_is_tcp      <= 1'b1;
                            t_is_icmp     <= 1'b0;
                            t_state       <= T_TCP_HDR;
                        end
                        // Priority 7: High-Speed UDP Video Packet (to TCP peer:5002)
                        else if (tcp_state == TCP_ESTABLISHED && udp_tx_req) begin
                            udp_tx_grant  <= 1'b1;
                            udp_tx_idx    <= 11'd0;
                            t_idx         <= 11'd0;
                            t_tcp_pay_len <= udp_tx_len;
                            t_tcp_tot_len <= 11'd8 + udp_tx_len;
                            t_ip_tot_len  <= 16'd28 + {5'd0, udp_tx_len};
                            t_frame_len   <= 11'd42 + udp_tx_len;
                            ip_csum_acc   <= 32'd0;
                            ip_id_cnt     <= ip_id_cnt + 16'd1;
                            t_is_tcp      <= 1'b0;
                            t_is_icmp     <= 1'b0;
                            t_state       <= T_UDP_HDR;
                        end
                    end
                end

                T_UDP_HDR: begin
                    logic [7:0] b;
                    if (t_idx < 11'd14) begin
                        case (t_idx[3:0])
                            4'd0:  b = peer_mac[47:40];
                            4'd1:  b = peer_mac[39:32];
                            4'd2:  b = peer_mac[31:24];
                            4'd3:  b = peer_mac[23:16];
                            4'd4:  b = peer_mac[15:8];
                            4'd5:  b = peer_mac[7:0];
                            4'd6:  b = MY_MAC[47:40];
                            4'd7:  b = MY_MAC[39:32];
                            4'd8:  b = MY_MAC[31:24];
                            4'd9:  b = MY_MAC[23:16];
                            4'd10: b = MY_MAC[15:8];
                            4'd11: b = MY_MAC[7:0];
                            4'd12: b = 8'h08;
                            4'd13: b = 8'h00;
                            default: b = 8'h00;
                        endcase
                    end else if (t_idx < 11'd34) begin
                        case (t_idx - 11'd14)
                            11'd0:  b = 8'h45;
                            11'd1:  b = 8'h00;
                            11'd2:  b = t_ip_tot_len[15:8];
                            11'd3:  b = t_ip_tot_len[7:0];
                            11'd4:  b = ip_id_cnt[15:8];
                            11'd5:  b = ip_id_cnt[7:0];
                            11'd6:  b = 8'h00;
                            11'd7:  b = 8'h00;
                            11'd8:  b = 8'd64;
                            11'd9:  b = 8'd17; // UDP
                            11'd10: b = 8'h00;
                            11'd11: b = 8'h00;
                            11'd12: b = MY_IP[31:24];
                            11'd13: b = MY_IP[23:16];
                            11'd14: b = MY_IP[15:8];
                            11'd15: b = MY_IP[7:0];
                            11'd16: b = peer_ip[31:24];
                            11'd17: b = peer_ip[23:16];
                            11'd18: b = peer_ip[15:8];
                            11'd19: b = peer_ip[7:0];
                            default: b = 8'h00;
                        endcase
                        if (t_idx[0] == 1'b0) csum_hi_byte <= b;
                        else ip_csum_acc <= ip_csum_acc + {16'd0, csum_hi_byte, b};
                    end else begin
                        case (t_idx - 11'd34)
                            11'd0: b = UDP_VIDEO_PORT[15:8];
                            11'd1: b = UDP_VIDEO_PORT[7:0];
                            11'd2: b = UDP_VIDEO_PORT[15:8];
                            11'd3: b = UDP_VIDEO_PORT[7:0];
                            11'd4: b = {5'd0, t_tcp_tot_len[10:8]};
                            11'd5: b = t_tcp_tot_len[7:0];
                            default: b = 8'h00; // IPv4 UDP checksum optional
                        endcase
                    end

                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= b;
                    if (t_idx == 11'd41) begin
                        t_idx      <= 11'd42;
                        udp_tx_idx <= 11'd0;
                        t_state    <= T_UDP_DATA_WAIT;
                    end else begin
                        t_idx <= t_idx + 11'd1;
                    end
                end

                T_UDP_DATA_WAIT: begin
                    t_state <= T_UDP_DATA;
                end

                T_UDP_DATA: begin
                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= udp_tx_data;
                    if (udp_tx_idx + 11'd1 >= t_tcp_pay_len) begin
                        t_state <= T_PATCH_IP_CSUM0;
                    end else begin
                        t_idx      <= t_idx + 11'd1;
                        udp_tx_idx <= udp_tx_idx + 11'd1;
                        t_state    <= T_UDP_DATA_WAIT;
                    end
                end

                T_BEACON_BUILD: begin
                    logic [7:0] b;
                    if (t_idx < 11'd14) begin
                        case (t_idx[3:0])
                            4'd0,4'd1,4'd2,4'd3,4'd4,4'd5: b = 8'hFF; // Broadcast MAC
                            4'd6:  b = MY_MAC[47:40];
                            4'd7:  b = MY_MAC[39:32];
                            4'd8:  b = MY_MAC[31:24];
                            4'd9:  b = MY_MAC[23:16];
                            4'd10: b = MY_MAC[15:8];
                            4'd11: b = MY_MAC[7:0];
                            4'd12: b = 8'h08;
                            4'd13: b = 8'h00;
                            default: b = 8'h00;
                        endcase
                    end else if (t_idx < 11'd34) begin
                        case (t_idx - 11'd14)
                            11'd0:  b = 8'h45;
                            11'd1:  b = 8'h00;
                            11'd2:  b = 8'h00;
                            11'd3:  b = 8'd44;
                            11'd4:  b = ip_id_cnt[15:8];
                            11'd5:  b = ip_id_cnt[7:0];
                            11'd6:  b = 8'h00;
                            11'd7:  b = 8'h00;
                            11'd8:  b = 8'd64;
                            11'd9:  b = 8'd17; // UDP
                            11'd10: b = 8'h00;
                            11'd11: b = 8'h00;
                            11'd12: b = MY_IP[31:24];
                            11'd13: b = MY_IP[23:16];
                            11'd14: b = MY_IP[15:8];
                            11'd15: b = MY_IP[7:0];
                            11'd16,11'd17,11'd18,11'd19: b = 8'hFF; // 255.255.255.255
                            default: b = 8'h00;
                        endcase
                        if (t_idx[0] == 1'b0) csum_hi_byte <= b;
                        else ip_csum_acc <= ip_csum_acc + {16'd0, csum_hi_byte, b};
                    end else if (t_idx < 11'd42) begin
                        // UDP header: src=5001 (0x1389), dst=5001 (0x1389), len=24, csum=0
                        case (t_idx - 11'd34)
                            11'd0: b = 8'h13; 11'd1: b = 8'h89;
                            11'd2: b = 8'h13; 11'd3: b = 8'h89;
                            11'd4: b = 8'h00; 11'd5: b = 8'd24;
                            default: b = 8'h00;
                        endcase
                    end else begin
                        logic [3:0] pidx;
                        pidx = t_idx[3:0] - 4'd10; // t_idx 42..57 -> 0..15
                        b = beacon_payload[{pidx, 3'b000} +: 8];
                    end

                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= b;
                    if (t_idx == 11'd57) begin
                        t_state <= T_PATCH_IP_CSUM0;
                    end else begin
                        t_idx <= t_idx + 11'd1;
                    end
                end

                T_ARP_BUILD: begin
                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= arp_reply_byte(t_idx[5:0]);
                    if (t_idx == 11'd41) begin
                        t_state <= T_LAUNCH;
                    end else begin
                        t_idx <= t_idx + 11'd1;
                    end
                end

                T_ICMP_BUILD: begin
                    logic [7:0] b;
                    if (t_idx < 11'd14) begin
                        case (t_idx[3:0])
                            4'd0:  b = icmp_req_mac[47:40];
                            4'd1:  b = icmp_req_mac[39:32];
                            4'd2:  b = icmp_req_mac[31:24];
                            4'd3:  b = icmp_req_mac[23:16];
                            4'd4:  b = icmp_req_mac[15:8];
                            4'd5:  b = icmp_req_mac[7:0];
                            4'd6:  b = MY_MAC[47:40];
                            4'd7:  b = MY_MAC[39:32];
                            4'd8:  b = MY_MAC[31:24];
                            4'd9:  b = MY_MAC[23:16];
                            4'd10: b = MY_MAC[15:8];
                            4'd11: b = MY_MAC[7:0];
                            4'd12: b = 8'h08;
                            4'd13: b = 8'h00;
                            default: b = 8'h00;
                        endcase
                    end else if (t_idx < 11'd34) begin
                        case (t_idx - 11'd14)
                            11'd0:  b = 8'h45;
                            11'd1:  b = 8'h00;
                            11'd2:  b = t_ip_tot_len[15:8];
                            11'd3:  b = t_ip_tot_len[7:0];
                            11'd4:  b = ip_id_cnt[15:8];
                            11'd5:  b = ip_id_cnt[7:0];
                            11'd6:  b = 8'h00;
                            11'd7:  b = 8'h00;
                            11'd8:  b = 8'd64;
                            11'd9:  b = 8'd1; // ICMP
                            11'd10: b = 8'h00;
                            11'd11: b = 8'h00;
                            11'd12: b = MY_IP[31:24];
                            11'd13: b = MY_IP[23:16];
                            11'd14: b = MY_IP[15:8];
                            11'd15: b = MY_IP[7:0];
                            11'd16: b = icmp_req_ip[31:24];
                            11'd17: b = icmp_req_ip[23:16];
                            11'd18: b = icmp_req_ip[15:8];
                            11'd19: b = icmp_req_ip[7:0];
                            default: b = 8'h00;
                        endcase
                        if (t_idx[0] == 1'b0)
                            csum_hi_byte <= b;
                        else
                            ip_csum_acc  <= ip_csum_acc + {16'd0, csum_hi_byte, b};
                    end else begin
                        logic [10:0] ioff;
                        ioff = t_idx - 11'd34;
                        if (ioff == 11'd0)      b = 8'h00; // Echo Reply type = 0
                        else if (ioff == 11'd2) b = 8'h00; // ICMP csum placeholder
                        else if (ioff == 11'd3) b = 8'h00;
                        else                    b = icmp_buf[ioff[6:0]];

                        if (ioff[0] == 1'b0) begin
                            csum_hi_byte <= b;
                            if (t_idx + 11'd1 >= t_frame_len)
                                tcp_csum_acc <= tcp_csum_acc + {16'd0, b, 8'h00};
                        end else begin
                            tcp_csum_acc <= tcp_csum_acc + {16'd0, csum_hi_byte, b};
                        end
                    end

                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= b;

                    if (t_idx + 11'd1 >= t_frame_len) begin
                        t_state <= T_PATCH_IP_CSUM0;
                    end else begin
                        t_idx <= t_idx + 11'd1;
                    end
                end

                T_TCP_HDR: begin
                    logic [7:0] b;
                    b = tcp_hdr_byte(t_idx[5:0]);
                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= b;

                    // Accumulate IPv4 header checksum (bytes 14..33)
                    if (t_idx >= 11'd14 && t_idx < 11'd34) begin
                        if (t_idx[0] == 1'b0)
                            csum_hi_byte <= b;
                        else
                            ip_csum_acc  <= ip_csum_acc + {16'd0, csum_hi_byte, b};
                    end
                    // Accumulate TCP header checksum (bytes 34..34+t_tcp_hdr_len-1)
                    if (t_idx >= 11'd34) begin
                        if (t_idx[0] == 1'b0)
                            csum_hi_byte <= b;
                        else
                            tcp_csum_acc <= tcp_csum_acc + {16'd0, csum_hi_byte, b};
                    end

                    if (t_idx + 11'd1 >= (11'd34 + t_tcp_hdr_len)) begin
                        if (t_tcp_pay_len > 11'd0) begin
                            t_idx   <= t_idx + 11'd1;
                            t_state <= T_TCP_DATA;
                        end else begin
                            t_state <= T_PATCH_IP_CSUM0;
                        end
                    end else begin
                        t_idx <= t_idx + 11'd1;
                    end
                end

                T_TCP_DATA: begin
                    logic [7:0]  b;
                    logic [10:0] pay_pos;
                    b       = ring_rdata;
                    pay_pos = t_idx - 11'd54;

                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_idx;
                    mac_tx_wdata <= b;

                    if (pay_pos[0] == 1'b0) begin
                        csum_hi_byte <= b;
                        if (pay_pos + 11'd1 >= t_tcp_pay_len)
                            tcp_csum_acc <= tcp_csum_acc + {16'd0, b, 8'h00};
                    end else begin
                        tcp_csum_acc <= tcp_csum_acc + {16'd0, csum_hi_byte, b};
                    end

                    if (pay_pos + 11'd1 >= t_tcp_pay_len) begin
                        t_state <= T_PATCH_IP_CSUM0;
                    end else begin
                        t_idx      <= t_idx + 11'd1;
                        ring_raddr <= ring_raddr + 12'd1;
                        t_state    <= T_TCP_DATA_WAIT;
                    end
                end

                T_TCP_DATA_WAIT: begin
                    // 1-cycle BRAM read latency for ring_rdata
                    t_state <= T_TCP_DATA;
                end

                T_PATCH_IP_CSUM0: begin
                    logic [15:0] ip_c, tcp_c;
                    ip_c           = fold_csum(ip_csum_acc);
                    tcp_c          = fold_csum(tcp_csum_acc);
                    ip_csum_final  <= ip_c;
                    tcp_csum_final <= tcp_c;
                    mac_tx_we      <= 1'b1;
                    mac_tx_waddr   <= 11'd24;
                    mac_tx_wdata   <= ip_c[15:8];
                    t_state        <= T_PATCH_IP_CSUM1;
                end

                T_PATCH_IP_CSUM1: begin
                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= 11'd25;
                    mac_tx_wdata <= ip_csum_final[7:0];
                    t_state      <= (t_is_tcp || t_is_icmp) ? T_PATCH_TCP_CSUM0 : T_LAUNCH;
                end

                T_PATCH_TCP_CSUM0: begin
                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_is_icmp ? 11'd36 : 11'd50;
                    mac_tx_wdata <= tcp_csum_final[15:8];
                    t_state      <= T_PATCH_TCP_CSUM1;
                end

                T_PATCH_TCP_CSUM1: begin
                    mac_tx_we    <= 1'b1;
                    mac_tx_waddr <= t_is_icmp ? 11'd37 : 11'd51;
                    mac_tx_wdata <= tcp_csum_final[7:0];
                    t_state      <= T_LAUNCH;
                end

                T_LAUNCH: begin
                    mac_tx_start <= 1'b1;
                    mac_tx_len   <= t_frame_len;
                    t_state      <= T_IDLE;
                end

                default: t_state <= T_IDLE;
            endcase
        end
    end

endmodule
`default_nettype wire
