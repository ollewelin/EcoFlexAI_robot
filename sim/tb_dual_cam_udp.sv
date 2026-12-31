// =============================================================================
// tb_dual_cam_udp.sv : End-to-End Dual-Camera TCP Telemetry + 100Hz UDP Video
// =============================================================================
`timescale 1ns / 1ps

module tb_dual_cam_udp;
    localparam logic [47:0] FPGA_MAC = 48'h00_12_34_56_78_9A;
    localparam logic [31:0] FPGA_IP  = {8'd192, 8'd168, 8'd1, 8'd50};
    localparam logic [47:0] PC_MAC   = 48'hAA_BB_CC_DD_EE_FF;
    localparam logic [31:0] PC_IP    = {8'd192, 8'd168, 8'd1, 8'd129};
    localparam logic [15:0] PC_PORT  = 16'd44321;
    localparam logic [15:0] DST_PORT = 16'd5000;

    logic sys_clk = 0, clk_100 = 0, rxc = 0, rst_n = 0;
    always #10 sys_clk = ~sys_clk;
    always #5  clk_100 = ~clk_100;
    always #20 rxc     = ~rxc;

    logic       rgmii_txc, rgmii_txctl, rgmii_rxctl = 0;
    logic [3:0] rgmii_txd, rgmii_rxd = 0;

    logic        mac_tx_we, mac_tx_start, mac_tx_busy, mac_rx_valid, mac_rx_ack;
    logic [10:0] mac_tx_waddr, mac_tx_len, mac_rx_len, mac_rx_raddr;
    logic [7:0]  mac_tx_wdata, mac_rx_rdata;
    logic [31:0] eth_tx_cnt, eth_rx_cnt, eth_crc_err;

    logic        tcp_connected, app_rx_valid, app_tx_valid, app_tx_flush, app_tx_ready;
    logic [7:0]  app_rx_data, app_tx_data, udp_tx_data;
    logic        udp_tx_req, udp_tx_grant;
    logic [10:0] udp_tx_len, udp_tx_idx;
    logic [31:0] tcp_tx_bytes, tcp_rx_bytes;
    logic [15:0] tcp_rtx_cnt;

    logic        test_pattern_en;
    logic        c0_rdy, c0_ack, c1_rdy, c1_ack;
    logic [15:0] c0_seq, c1_seq, c0_fps, c1_fps, c0_ll, c1_ll;
    logic [13:0] c0_ra, c1_ra;
    logic [7:0]  c0_rd, c1_rd;
    logic [31:0] c0_cnt, c1_cnt;
    logic [17:0] c0_err, c1_err;

    eth_rgmii_100m u_mac (
        .sys_clk(sys_clk), .tx_clk_100m(clk_100), .sys_rst_n(rst_n),
        .tx_buf_we(mac_tx_we), .tx_buf_waddr(mac_tx_waddr), .tx_buf_wdata(mac_tx_wdata),
        .tx_start(mac_tx_start), .tx_len(mac_tx_len), .tx_busy(mac_tx_busy),
        .rx_valid(mac_rx_valid), .rx_len(mac_rx_len), .rx_ack(mac_rx_ack),
        .rx_buf_raddr(mac_rx_raddr), .rx_buf_rdata(mac_rx_rdata),
        .tx_frame_cnt(eth_tx_cnt), .rx_frame_cnt(eth_rx_cnt), .rx_crc_err_cnt(eth_crc_err),
        .rgmii_txc(rgmii_txc), .rgmii_txctl(rgmii_txctl), .rgmii_txd(rgmii_txd),
        .rgmii_rxc(rxc), .rgmii_rxctl(rgmii_rxctl), .rgmii_rxd(rgmii_rxd)
    );

    net_tcp_ip_stack #(.MY_MAC(FPGA_MAC), .MY_IP(FPGA_IP), .TCP_PORT(DST_PORT), .UDP_VIDEO_PORT(16'd5002), .SIM_FAST(1'b1)) u_net (
        .clk(sys_clk), .rst_n(rst_n),
        .mac_rx_valid(mac_rx_valid), .mac_rx_len(mac_rx_len), .mac_rx_ack(mac_rx_ack),
        .mac_rx_raddr(mac_rx_raddr), .mac_rx_rdata(mac_rx_rdata),
        .mac_tx_we(mac_tx_we), .mac_tx_waddr(mac_tx_waddr), .mac_tx_wdata(mac_tx_wdata),
        .mac_tx_start(mac_tx_start), .mac_tx_len(mac_tx_len), .mac_tx_busy(mac_tx_busy),
        .tcp_connected(tcp_connected), .app_rx_valid(app_rx_valid), .app_rx_data(app_rx_data),
        .app_tx_valid(app_tx_valid), .app_tx_data(app_tx_data), .app_tx_flush(app_tx_flush),
        .app_tx_ready(app_tx_ready), .tcp_tx_bytes_cnt(tcp_tx_bytes), .tcp_rx_bytes_cnt(tcp_rx_bytes),
        .tcp_rtx_cnt(tcp_rtx_cnt), .beacon_en(1'b0), .beacon_payload(128'd0),
        .udp_tx_req(udp_tx_req), .udp_tx_len(udp_tx_len), .udp_tx_grant(udp_tx_grant),
        .udp_tx_idx(udp_tx_idx), .udp_tx_data(udp_tx_data)
    );

    mipi_cam_capture #(.SIM_FAST(1'b1)) u_c0 (
        .mipi_clk(sys_clk), .mipi_rst_n(rst_n), .mipi_data(64'd0), .mipi_valid(1'b0),
        .mipi_type(6'd0), .mipi_cnt(4'd0), .mipi_hsync(4'd0), .mipi_vsync(4'd0), .mipi_error(18'd0),
        .sys_clk(sys_clk), .sys_rst_n(rst_n), .test_pattern_en(test_pattern_en),
        .frame_ready(c0_rdy), .frame_seq_o(c0_seq), .frame_ack(c0_ack),
        .rd_addr(c0_ra), .rd_data(c0_rd), .frame_cnt_o(c0_cnt), .fps_o(c0_fps),
        .last_lines_o(c0_ll), .mipi_err_sticky_o(c0_err)
    );

    mipi_cam_capture #(.SIM_FAST(1'b1)) u_c1 (
        .mipi_clk(sys_clk), .mipi_rst_n(rst_n), .mipi_data(64'd0), .mipi_valid(1'b0),
        .mipi_type(6'd0), .mipi_cnt(4'd0), .mipi_hsync(4'd0), .mipi_vsync(4'd0), .mipi_error(18'd0),
        .sys_clk(sys_clk), .sys_rst_n(rst_n), .test_pattern_en(test_pattern_en),
        .frame_ready(c1_rdy), .frame_seq_o(c1_seq), .frame_ack(c1_ack),
        .rd_addr(c1_ra), .rd_data(c1_rd), .frame_cnt_o(c1_cnt), .fps_o(c1_fps),
        .last_lines_o(c1_ll), .mipi_err_sticky_o(c1_err)
    );

    ecoflex_app #(.SIM_FAST(1'b1)) u_app (
        .clk(sys_clk), .rst_n(rst_n),
        .tcp_connected(tcp_connected), .tcp_rx_valid(app_rx_valid), .tcp_rx_data(app_rx_data),
        .tcp_tx_valid(app_tx_valid), .tcp_tx_data(app_tx_data), .tcp_tx_flush(app_tx_flush), .tcp_tx_ready(app_tx_ready),
        .udp_tx_req(udp_tx_req), .udp_tx_len(udp_tx_len), .udp_tx_grant(udp_tx_grant), .udp_tx_idx(udp_tx_idx), .udp_tx_data(udp_tx_data),
        .cam0_frame_ready(c0_rdy), .cam0_frame_seq(c0_seq), .cam0_frame_ack(c0_ack), .cam0_rd_addr(c0_ra), .cam0_rd_data(c0_rd),
        .cam1_frame_ready(c1_rdy), .cam1_frame_seq(c1_seq), .cam1_frame_ack(c1_ack), .cam1_rd_addr(c1_ra), .cam1_rd_data(c1_rd),
        .cam0_i2c_wr_req(), .cam0_i2c_reg_addr(), .cam0_i2c_reg_data(), .cam0_i2c_wr_busy(1'b0),
        .cam1_i2c_wr_req(), .cam1_i2c_reg_addr(), .cam1_i2c_reg_data(), .cam1_i2c_wr_busy(1'b0),
        .test_pattern_en(test_pattern_en), .led_ctrl(),
        .phy_init_done(1'b1), .phy_addr(5'd1), .phy_link_up(1'b1), .phy_speed(2'd1), .phy_duplex(1'b1),
        .phy_bmsr(16'h796D), .phy_physr(16'h0018),
        .eth_tx_frames(eth_tx_cnt), .eth_rx_frames(eth_rx_cnt), .eth_rx_crc_err(eth_crc_err),
        .tcp_tx_bytes(tcp_tx_bytes), .tcp_rx_bytes(tcp_rx_bytes), .tcp_rtx_cnt(tcp_rtx_cnt),
        .cam0_init_done(1'b1), .cam0_i2c_acks(8'd52), .cam0_i2c_nacks(8'd0), .cam0_frame_cnt(c0_cnt), .cam0_fps(c0_fps), .cam0_last_lines(c0_ll), .cam0_mipi_err(c0_err),
        .cam1_init_done(1'b1), .cam1_i2c_acks(8'd52), .cam1_i2c_nacks(8'd0), .cam1_frame_cnt(c1_cnt), .cam1_fps(c1_fps), .cam1_last_lines(c1_ll), .cam1_mipi_err(c1_err)
    );

    function automatic logic [31:0] crc32_byte(input logic [31:0] crc, input logic [7:0] b);
        logic [31:0] c; integer i; c = crc;
        for (i = 0; i < 8; i = i + 1) c = (c[0] ^ b[i]) ? ((c >> 1) ^ 32'hEDB88320) : (c >> 1);
        return c;
    endfunction

    logic [7:0] tx_pkt_buf [0:1535];
    logic [7:0] rx_cap_buf [0:1535];
    integer rx_cap_len; logic rx_cap_done = 0;

    always @(posedge rgmii_txc) begin : mon
        static integer st = 0, hi = 0, cnt = 0;
        static logic [3:0] lo_n = 0;
        static logic [31:0] crc = 32'hFFFF_FFFF;
        if (!rst_n) begin st = 0; hi = 0; cnt = 0; rx_cap_done <= 0; end
        else begin
            rx_cap_done <= 0;
            if (rgmii_txctl) begin
                if (st == 0 && rgmii_txd == 4'h5) st = 1;
                else if (st == 1 && rgmii_txd == 4'hD) begin st = 2; hi = 0; cnt = 0; crc = 32'hFFFF_FFFF; end
                else if (st == 2) begin
                    if (!hi) begin lo_n = rgmii_txd; hi = 1; end
                    else begin rx_cap_buf[cnt] = {rgmii_txd, lo_n}; crc = crc32_byte(crc, {rgmii_txd, lo_n}); cnt = cnt + 1; hi = 0; end
                end
            end else begin
                if (st == 2) begin
                    rx_cap_len = cnt - 4;
                    if (crc != 32'hDEBB20E3) begin $display("FAIL: BAD CRC32"); $fatal; end
                    rx_cap_done <= 1;
                end
                st = 0;
            end
        end
    end

    task automatic send_rgmii_frame(input integer len);
        integer i, pad_len; logic [31:0] crc, fcs;
        begin
            pad_len = (len < 60) ? 60 : len;
            for (i = len; i < pad_len; i = i + 1) tx_pkt_buf[i] = 0;
            crc = 32'hFFFF_FFFF; for (i = 0; i < pad_len; i = i + 1) crc = crc32_byte(crc, tx_pkt_buf[i]); fcs = ~crc;
            for (i = 0; i < 15; i = i + 1) begin @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= 4'h5; end
            @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= 4'hD;
            for (i = 0; i < pad_len; i = i + 1) begin
                @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= tx_pkt_buf[i][3:0];
                @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= tx_pkt_buf[i][7:4];
            end
            for (i = 0; i < 8; i = i + 1) begin @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= fcs[i*4 +: 4]; end
            for (i = 0; i < 24; i = i + 1) begin @(negedge rxc); rgmii_rxctl <= 0; rgmii_rxd <= 0; end
        end
    endtask

    task automatic wait_tx_frame(input integer to);
        integer t; begin t = 0;
            while (rx_cap_done && t < to) begin @(posedge sys_clk); t = t + 1; end
            while (!rx_cap_done && t < to) begin @(posedge sys_clk); t = t + 1; end
            if (!rx_cap_done) begin $display("FAIL: timeout"); $fatal; end
        end
    endtask

    function automatic logic [15:0] verify_ip_csum();
        logic [31:0] sum; integer i; sum = 0;
        for (i = 14; i < 34; i = i + 2) sum = sum + {rx_cap_buf[i], rx_cap_buf[i+1]};
        while (sum >> 16) sum = (sum & 16'hFFFF) + (sum >> 16);
        return ~sum[15:0];
    endfunction

    task automatic build_tcp_pkt(input logic [31:0] seq, input logic [31:0] ack, input logic [7:0] flags, input integer pay_len);
        integer tot_ip; tot_ip = 40 + pay_len;
        {tx_pkt_buf[0],tx_pkt_buf[1],tx_pkt_buf[2],tx_pkt_buf[3],tx_pkt_buf[4],tx_pkt_buf[5]} = FPGA_MAC;
        {tx_pkt_buf[6],tx_pkt_buf[7],tx_pkt_buf[8],tx_pkt_buf[9],tx_pkt_buf[10],tx_pkt_buf[11]} = PC_MAC;
        tx_pkt_buf[12] = 8'h08; tx_pkt_buf[13] = 8'h00; tx_pkt_buf[14] = 8'h45; tx_pkt_buf[15] = 8'h00;
        {tx_pkt_buf[16],tx_pkt_buf[17]} = tot_ip[15:0];
        tx_pkt_buf[18] = 0; tx_pkt_buf[19] = 1; tx_pkt_buf[20] = 8'h40; tx_pkt_buf[21] = 0; tx_pkt_buf[22] = 64; tx_pkt_buf[23] = 6;
        tx_pkt_buf[24] = 0; tx_pkt_buf[25] = 0;
        {tx_pkt_buf[26],tx_pkt_buf[27],tx_pkt_buf[28],tx_pkt_buf[29]} = PC_IP;
        {tx_pkt_buf[30],tx_pkt_buf[31],tx_pkt_buf[32],tx_pkt_buf[33]} = FPGA_IP;
        {tx_pkt_buf[34],tx_pkt_buf[35]} = PC_PORT; {tx_pkt_buf[36],tx_pkt_buf[37]} = DST_PORT;
        {tx_pkt_buf[38],tx_pkt_buf[39],tx_pkt_buf[40],tx_pkt_buf[41]} = seq;
        {tx_pkt_buf[42],tx_pkt_buf[43],tx_pkt_buf[44],tx_pkt_buf[45]} = ack;
        tx_pkt_buf[46] = 8'h50; tx_pkt_buf[47] = flags;
        tx_pkt_buf[48] = 8'hFF; tx_pkt_buf[49] = 8'hFF;
        tx_pkt_buf[50] = 0; tx_pkt_buf[51] = 0; tx_pkt_buf[52] = 0; tx_pkt_buf[53] = 0;
    endtask

    logic [31:0] fpga_isn, pc_seq;
    integer ip_tot, k;
    initial begin
        rst_n = 0; repeat(20) @(posedge sys_clk); rst_n = 1; repeat(20) @(posedge sys_clk);
        pc_seq = 32'h1000;
        build_tcp_pkt(pc_seq, 0, 8'h02, 0); send_rgmii_frame(54); wait_tx_frame(20000);
        fpga_isn = {rx_cap_buf[38],rx_cap_buf[39],rx_cap_buf[40],rx_cap_buf[41]};
        pc_seq = pc_seq + 1;
        build_tcp_pkt(pc_seq, fpga_isn + 1, 8'h10, 0); send_rgmii_frame(54);
        repeat(500) @(posedge sys_clk);
        if (!tcp_connected) begin $display("FAIL: TCP not connected"); $fatal; end
        $display("PASS: TCP Connected!");

        // Send STAT + TPON + VON!
        build_tcp_pkt(pc_seq, fpga_isn + 1, 8'h18, 12);
        tx_pkt_buf[54]="S"; tx_pkt_buf[55]="T"; tx_pkt_buf[56]="A"; tx_pkt_buf[57]="T";
        tx_pkt_buf[58]="T"; tx_pkt_buf[59]="P"; tx_pkt_buf[60]="O"; tx_pkt_buf[61]="N";
        tx_pkt_buf[62]="V"; tx_pkt_buf[63]="O"; tx_pkt_buf[64]="N"; tx_pkt_buf[65]="!";
        send_rgmii_frame(66);

        // Wait for 64-byte Telemetry reply (len=118 Eth bytes) and 2 UDP video chunks (len=1082 Eth bytes)
        k = 0;
        repeat (5) begin
            wait_tx_frame(50000);
            ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
            if (rx_cap_buf[23] == 8'd6 && ip_tot == 112 && rx_cap_buf[54]=="E" && rx_cap_buf[55]=="F" && rx_cap_buf[56]==8'h01)
                $display("PASS: Dual-Cam 64B Telemetry OK (ip_csum=0x%04x)!", verify_ip_csum());
            else if (rx_cap_buf[23] == 8'd17 && rx_cap_buf[42]=="E" && rx_cap_buf[43]=="V" && verify_ip_csum()==0) begin
                $display("PASS: UDP Video Chunk cam=%0d chunk=%0d/%0d len=%0d ip_csum=0x0000!", rx_cap_buf[44], rx_cap_buf[48], rx_cap_buf[49], rx_cap_len);
                k = k + 1;
            end
        end
        if (k < 2) begin $display("FAIL: Expected >=2 UDP video chunks, got %0d", k); $fatal; end
        $display("=== DUAL-CAM TCP+UDP SIMULATION PASSED! ===");
        $finish;
    end
endmodule
