// =============================================================================
// tb_tcp_ip_stack.sv : Full End-to-End RGMII -> MAC -> TCP/IP -> App Testbench
// =============================================================================
`timescale 1ns / 1ps

module tb_tcp_ip_stack;

    localparam logic [47:0] FPGA_MAC = 48'h00_12_34_56_78_9A;
    localparam logic [31:0] FPGA_IP  = {8'd192, 8'd168, 8'd1, 8'd50};
    localparam logic [47:0] PC_MAC   = 48'hAA_BB_CC_DD_EE_FF;
    localparam logic [31:0] PC_IP    = {8'd192, 8'd168, 8'd1, 8'd129};
    localparam logic [15:0] PC_PORT  = 16'd44321;
    localparam logic [15:0] DST_PORT = 16'd5000;

    logic sys_clk = 0;
    logic clk_100 = 0;
    logic rxc     = 0;
    logic rst_n   = 0;

    always #10 sys_clk = ~sys_clk; // 50 MHz
    always #5  clk_100 = ~clk_100; // 100 MHz
    always #20 rxc     = ~rxc;     // 25 MHz

    // RGMII wires
    logic       rgmii_txc, rgmii_txctl;
    logic [3:0] rgmii_txd;
    logic       rgmii_rxctl = 0;
    logic [3:0] rgmii_rxd   = 0;

    // Interconnect
    logic        mac_tx_we, mac_tx_start, mac_tx_busy;
    logic [10:0] mac_tx_waddr, mac_tx_len;
    logic [7:0]  mac_tx_wdata;
    logic        mac_rx_valid, mac_rx_ack;
    logic [10:0] mac_rx_len, mac_rx_raddr;
    logic [7:0]  mac_rx_rdata;
    logic [31:0] eth_tx_cnt, eth_rx_cnt, eth_crc_err;

    logic        tcp_connected, app_rx_valid, app_tx_valid, app_tx_flush, app_tx_ready;
    logic [7:0]  app_rx_data, app_tx_data;
    logic [31:0] tcp_tx_bytes, tcp_rx_bytes;
    logic [15:0] tcp_rtx_cnt;

    logic        test_pattern_en, cam_frame_ready, cam_frame_ack;
    logic [15:0] cam_frame_seq, cam_fps, cam_last_lines;
    logic [13:0] cam_rd_addr;
    logic [7:0]  cam_rd_data;
    logic [31:0] cam_frame_cnt;
    logic [17:0] mipi_err;
    logic [7:0]  led_ctrl;

    eth_rgmii_100m u_mac (
        .sys_clk        (sys_clk),
        .tx_clk_100m    (clk_100),
        .sys_rst_n      (rst_n),
        .tx_buf_we      (mac_tx_we),
        .tx_buf_waddr   (mac_tx_waddr),
        .tx_buf_wdata   (mac_tx_wdata),
        .tx_start       (mac_tx_start),
        .tx_len         (mac_tx_len),
        .tx_busy        (mac_tx_busy),
        .rx_valid       (mac_rx_valid),
        .rx_len         (mac_rx_len),
        .rx_ack         (mac_rx_ack),
        .rx_buf_raddr   (mac_rx_raddr),
        .rx_buf_rdata   (mac_rx_rdata),
        .tx_frame_cnt   (eth_tx_cnt),
        .rx_frame_cnt   (eth_rx_cnt),
        .rx_crc_err_cnt (eth_crc_err),
        .rgmii_txc      (rgmii_txc),
        .rgmii_txctl    (rgmii_txctl),
        .rgmii_txd      (rgmii_txd),
        .rgmii_rxc      (rxc),
        .rgmii_rxctl    (rgmii_rxctl),
        .rgmii_rxd      (rgmii_rxd)
    );

    net_tcp_ip_stack #(
        .MY_MAC   (FPGA_MAC),
        .MY_IP    (FPGA_IP),
        .TCP_PORT (DST_PORT),
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b1)
    ) u_net (
        .clk              (sys_clk),
        .rst_n            (rst_n),
        .mac_rx_valid     (mac_rx_valid),
        .mac_rx_len       (mac_rx_len),
        .mac_rx_ack       (mac_rx_ack),
        .mac_rx_raddr     (mac_rx_raddr),
        .mac_rx_rdata     (mac_rx_rdata),
        .mac_tx_we        (mac_tx_we),
        .mac_tx_waddr     (mac_tx_waddr),
        .mac_tx_wdata     (mac_tx_wdata),
        .mac_tx_start     (mac_tx_start),
        .mac_tx_len       (mac_tx_len),
        .mac_tx_busy      (mac_tx_busy),
        .tcp_connected    (tcp_connected),
        .app_rx_valid     (app_rx_valid),
        .app_rx_data      (app_rx_data),
        .app_tx_valid     (app_tx_valid),
        .app_tx_data      (app_tx_data),
        .app_tx_flush     (app_tx_flush),
        .app_tx_ready     (app_tx_ready),
        .tcp_tx_bytes_cnt (tcp_tx_bytes),
        .tcp_rx_bytes_cnt (tcp_rx_bytes),
        .tcp_rtx_cnt      (tcp_rtx_cnt),
        .beacon_en        (1'b0),
        .beacon_payload   (128'd0)
    );

    mipi_cam_capture #(
        .WIDTH_PIX    (128),
        .HEIGHT_LINES (128),
        .CLK_HZ       (50_000_000),
        .SIM_FAST     (1'b1)
    ) u_cap (
        .mipi_clk          (sys_clk),
        .mipi_rst_n        (rst_n),
        .mipi_data         (64'd0),
        .mipi_valid        (1'b0),
        .mipi_type         (6'd0),
        .mipi_cnt          (4'd0),
        .mipi_hsync        (4'd0),
        .mipi_vsync        (4'd0),
        .mipi_error        (18'd0),
        .sys_clk           (sys_clk),
        .sys_rst_n         (rst_n),
        .test_pattern_en   (test_pattern_en),
        .frame_ready       (cam_frame_ready),
        .frame_seq_o       (cam_frame_seq),
        .frame_ack         (cam_frame_ack),
        .rd_addr           (cam_rd_addr),
        .rd_data           (cam_rd_data),
        .frame_cnt_o       (cam_frame_cnt),
        .fps_o             (cam_fps),
        .last_lines_o      (cam_last_lines),
        .mipi_err_sticky_o (mipi_err)
    );

    ecoflex_app #(
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b1)
    ) u_app (
        .clk              (sys_clk),
        .rst_n            (rst_n),
        .tcp_connected    (tcp_connected),
        .tcp_rx_valid     (app_rx_valid),
        .tcp_rx_data      (app_rx_data),
        .tcp_tx_valid     (app_tx_valid),
        .tcp_tx_data      (app_tx_data),
        .tcp_tx_flush     (app_tx_flush),
        .tcp_tx_ready     (app_tx_ready),
        .cam_frame_ready  (cam_frame_ready),
        .cam_frame_seq    (cam_frame_seq),
        .cam_frame_ack    (cam_frame_ack),
        .cam_rd_addr      (cam_rd_addr),
        .cam_rd_data      (cam_rd_data),
        .cam_i2c_wr_req   (),
        .cam_i2c_reg_addr (),
        .cam_i2c_reg_data (),
        .cam_i2c_wr_busy  (1'b0),
        .test_pattern_en  (test_pattern_en),
        .led_ctrl         (led_ctrl),
        .phy_init_done    (1'b1),
        .phy_addr         (5'd1),
        .phy_link_up      (1'b1),
        .phy_speed        (2'd1),
        .phy_duplex       (1'b1),
        .phy_bmsr         (16'h796D),
        .phy_physr        (16'h0018),
        .eth_tx_frames    (eth_tx_cnt),
        .eth_rx_frames    (eth_rx_cnt),
        .eth_rx_crc_err   (eth_crc_err),
        .tcp_tx_bytes     (tcp_tx_bytes),
        .tcp_rx_bytes     (tcp_rx_bytes),
        .tcp_rtx_cnt      (tcp_rtx_cnt),
        .cam_init_done    (1'b1),
        .cam_i2c_acks     (8'd52),
        .cam_i2c_nacks    (8'd0),
        .cam_frame_cnt    (cam_frame_cnt),
        .cam_fps          (cam_fps),
        .cam_last_lines   (cam_last_lines),
        .mipi_err_sticky  (mipi_err)
    );

    // =========================================================================
    // Helper: CRC32 & RGMII Frame Injection / Capture
    // =========================================================================
    function automatic logic [31:0] crc32_byte(input logic [31:0] crc, input logic [7:0] b);
        logic [31:0] c;
        integer i;
        c = crc;
        for (i = 0; i < 8; i = i + 1) begin
            if ((c[0] ^ b[i]) == 1'b1)
                c = (c >> 1) ^ 32'hEDB88320;
            else
                c = (c >> 1);
        end
        return c;
    endfunction

    logic [7:0] tx_pkt_buf [0:1535];
    logic [7:0] rx_cap_buf [0:1535];
    integer     rx_cap_len;
    logic       rx_cap_done = 0;

    // Background capture of FPGA RGMII TX frames (sampled on posedge rgmii_txc!)
    always @(posedge rgmii_txc) begin : tx_monitor
        static integer st = 0; // 0=idle, 1=pre, 2=data
        static integer hi = 0;
        static logic [3:0] lo_n = 0;
        static integer cnt = 0;
        static logic [31:0] crc = 32'hFFFF_FFFF;

        if (!rst_n) begin
            st = 0; hi = 0; cnt = 0; rx_cap_done <= 0;
        end else begin
            rx_cap_done <= 0;
            if (rgmii_txctl) begin
                if (st == 0) begin
                    if (rgmii_txd == 4'h5) st = 1;
                end else if (st == 1) begin
                    if (rgmii_txd == 4'hD) begin
                        st = 2; hi = 0; cnt = 0; crc = 32'hFFFF_FFFF;
                    end
                end else if (st == 2) begin
                    if (!hi) begin
                        lo_n = rgmii_txd;
                        hi = 1;
                    end else begin
                        rx_cap_buf[cnt] = {rgmii_txd, lo_n};
                        crc = crc32_byte(crc, {rgmii_txd, lo_n});
                        cnt = cnt + 1;
                        hi = 0;
                    end
                end
            end else begin
                if (st == 2) begin
                    rx_cap_len = cnt - 4;
                    if (crc != 32'hDEBB20E3) begin
                        $display("FAIL: Captured FPGA TX frame has BAD CRC32 (0x%08x), len=%0d", crc, cnt);
                        $fatal;
                    end
                    rx_cap_done <= 1;
                end
                st = 0;
            end
        end
    end

    task automatic send_rgmii_frame(input integer len);
        integer i, pad_len;
        logic [31:0] crc, fcs;
        begin
            pad_len = (len < 60) ? 60 : len;
            for (i = len; i < pad_len; i = i + 1) tx_pkt_buf[i] = 8'h00;
            crc = 32'hFFFF_FFFF;
            for (i = 0; i < pad_len; i = i + 1) crc = crc32_byte(crc, tx_pkt_buf[i]);
            fcs = ~crc;

            // Preamble + SFD (drive on negedge rxc so posedge rxc samples cleanly)
            for (i = 0; i < 15; i = i + 1) begin
                @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= 4'h5;
            end
            @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= 4'hD;

            // Payload
            for (i = 0; i < pad_len; i = i + 1) begin
                @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= tx_pkt_buf[i][3:0];
                @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= tx_pkt_buf[i][7:4];
            end
            // FCS
            for (i = 0; i < 8; i = i + 1) begin
                @(negedge rxc); rgmii_rxctl <= 1; rgmii_rxd <= fcs[i*4 +: 4];
            end
            // IFG
            for (i = 0; i < 24; i = i + 1) begin
                @(negedge rxc); rgmii_rxctl <= 0; rgmii_rxd <= 4'h0;
            end
        end
    endtask

    task automatic wait_tx_frame(input integer timeout_cycles);
        integer t;
        begin
            t = 0;
            while (rx_cap_done && t < timeout_cycles) begin
                @(posedge sys_clk);
                t = t + 1;
            end
            while (!rx_cap_done && t < timeout_cycles) begin
                @(posedge sys_clk);
                t = t + 1;
            end
            if (!rx_cap_done) begin
                $display("FAIL: Timeout waiting for FPGA TX frame!");
                $fatal;
            end
        end
    endtask

    function automatic logic [15:0] verify_ip_csum();
        logic [31:0] sum;
        integer i;
        sum = 0;
        for (i = 14; i < 34; i = i + 2) sum = sum + {rx_cap_buf[i], rx_cap_buf[i+1]};
        while (sum >> 16) sum = (sum & 16'hFFFF) + (sum >> 16);
        return ~sum[15:0];
    endfunction

    function automatic logic [15:0] verify_tcp_csum(input integer ip_tot);
        logic [31:0] sum;
        integer i, tcp_len;
        tcp_len = ip_tot - 20;
        sum = {rx_cap_buf[26], rx_cap_buf[27]} + {rx_cap_buf[28], rx_cap_buf[29]} +
              {rx_cap_buf[30], rx_cap_buf[31]} + {rx_cap_buf[32], rx_cap_buf[33]} +
              32'd6 + tcp_len;
        for (i = 34; i < 34 + tcp_len; i = i + 2) begin
            if (i + 1 < 34 + tcp_len)
                sum = sum + {rx_cap_buf[i], rx_cap_buf[i+1]};
            else
                sum = sum + {rx_cap_buf[i], 8'h00};
        end
        while (sum >> 16) sum = (sum & 16'hFFFF) + (sum >> 16);
        return ~sum[15:0];
    endfunction

    task automatic build_tcp_pkt(
        input logic [31:0] seq,
        input logic [31:0] ack,
        input logic [7:0]  flags,
        input integer      pay_len
    );
        integer tot_ip;
        begin
            tot_ip = 40 + pay_len;
            // Eth
            {tx_pkt_buf[0],tx_pkt_buf[1],tx_pkt_buf[2],tx_pkt_buf[3],tx_pkt_buf[4],tx_pkt_buf[5]} = FPGA_MAC;
            {tx_pkt_buf[6],tx_pkt_buf[7],tx_pkt_buf[8],tx_pkt_buf[9],tx_pkt_buf[10],tx_pkt_buf[11]} = PC_MAC;
            tx_pkt_buf[12] = 8'h08; tx_pkt_buf[13] = 8'h00;
            // IPv4
            tx_pkt_buf[14] = 8'h45; tx_pkt_buf[15] = 8'h00;
            tx_pkt_buf[16] = tot_ip[15:8]; tx_pkt_buf[17] = tot_ip[7:0];
            tx_pkt_buf[18] = 8'h00; tx_pkt_buf[19] = 8'h01;
            tx_pkt_buf[20] = 8'h40; tx_pkt_buf[21] = 8'h00;
            tx_pkt_buf[22] = 8'd64; tx_pkt_buf[23] = 8'd6;
            tx_pkt_buf[24] = 8'h00; tx_pkt_buf[25] = 8'h00;
            {tx_pkt_buf[26],tx_pkt_buf[27],tx_pkt_buf[28],tx_pkt_buf[29]} = PC_IP;
            {tx_pkt_buf[30],tx_pkt_buf[31],tx_pkt_buf[32],tx_pkt_buf[33]} = FPGA_IP;
            // TCP
            {tx_pkt_buf[34],tx_pkt_buf[35]} = PC_PORT;
            {tx_pkt_buf[36],tx_pkt_buf[37]} = DST_PORT;
            {tx_pkt_buf[38],tx_pkt_buf[39],tx_pkt_buf[40],tx_pkt_buf[41]} = seq;
            {tx_pkt_buf[42],tx_pkt_buf[43],tx_pkt_buf[44],tx_pkt_buf[45]} = ack;
            tx_pkt_buf[46] = 8'h50;
            tx_pkt_buf[47] = flags;
            tx_pkt_buf[48] = 8'hFF; tx_pkt_buf[49] = 8'hFF;
            tx_pkt_buf[50] = 8'h00; tx_pkt_buf[51] = 8'h00;
            tx_pkt_buf[52] = 8'h00; tx_pkt_buf[53] = 8'h00;
        end
    endtask

    logic [31:0] fpga_isn, pc_seq;
    integer ip_tot, pay_len;

    initial begin
        rst_n = 0;
        repeat (20) @(posedge sys_clk);
        rst_n = 1;
        repeat (20) @(posedge sys_clk);

        // ---------------------------------------------------------------------
        // TEST 1: ARP Request -> ARP Reply
        // ---------------------------------------------------------------------
        $display("=== TEST 1: ARP ===");
        {tx_pkt_buf[0],tx_pkt_buf[1],tx_pkt_buf[2],tx_pkt_buf[3],tx_pkt_buf[4],tx_pkt_buf[5]} = 48'hFF_FF_FF_FF_FF_FF;
        {tx_pkt_buf[6],tx_pkt_buf[7],tx_pkt_buf[8],tx_pkt_buf[9],tx_pkt_buf[10],tx_pkt_buf[11]} = PC_MAC;
        tx_pkt_buf[12] = 8'h08; tx_pkt_buf[13] = 8'h06;
        tx_pkt_buf[14] = 8'h00; tx_pkt_buf[15] = 8'h01;
        tx_pkt_buf[16] = 8'h08; tx_pkt_buf[17] = 8'h00;
        tx_pkt_buf[18] = 8'h06; tx_pkt_buf[19] = 8'h04;
        tx_pkt_buf[20] = 8'h00; tx_pkt_buf[21] = 8'h01;
        {tx_pkt_buf[22],tx_pkt_buf[23],tx_pkt_buf[24],tx_pkt_buf[25],tx_pkt_buf[26],tx_pkt_buf[27]} = PC_MAC;
        {tx_pkt_buf[28],tx_pkt_buf[29],tx_pkt_buf[30],tx_pkt_buf[31]} = PC_IP;
        {tx_pkt_buf[32],tx_pkt_buf[33],tx_pkt_buf[34],tx_pkt_buf[35],tx_pkt_buf[36],tx_pkt_buf[37]} = 48'd0;
        {tx_pkt_buf[38],tx_pkt_buf[39],tx_pkt_buf[40],tx_pkt_buf[41]} = FPGA_IP;
        send_rgmii_frame(42);
        wait_tx_frame(20000);
        if (rx_cap_buf[12] == 8'h08 && rx_cap_buf[13] == 8'h06 && rx_cap_buf[21] == 8'h02)
            $display("PASS: ARP Reply received (len=%0d)!", rx_cap_len);
        else begin
            $display("FAIL: Unexpected ARP reply!"); $fatal;
        end

        // ---------------------------------------------------------------------
        // TEST 2: TCP 3-Way Handshake
        // ---------------------------------------------------------------------
        $display("=== TEST 2: TCP 3-Way Handshake ===");
        pc_seq = 32'h0000_1000;
        build_tcp_pkt(pc_seq, 32'd0, 8'h02, 0); // SYN
        send_rgmii_frame(54);
        wait_tx_frame(20000);
        ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
        if (rx_cap_buf[47] != 8'h12 || verify_ip_csum() != 16'h0000 || verify_tcp_csum(ip_tot) != 16'h0000) begin
            $display("FAIL: Bad SYN-ACK! flags=0x%02x ip_csum=0x%04x tcp_csum=0x%04x",
                     rx_cap_buf[47], verify_ip_csum(), verify_tcp_csum(ip_tot));
            $fatal;
        end
        fpga_isn = {rx_cap_buf[38], rx_cap_buf[39], rx_cap_buf[40], rx_cap_buf[41]};
        $display("PASS: Valid SYN-ACK (FPGA ISN=0x%08x, IP+TCP checksums OK)!", fpga_isn);

        pc_seq = pc_seq + 32'd1;
        build_tcp_pkt(pc_seq, fpga_isn + 32'd1, 8'h10, 0); // ACK
        send_rgmii_frame(54);
        repeat (500) @(posedge sys_clk);
        if (!tcp_connected) begin
            $display("FAIL: tcp_connected did not go HIGH!"); $fatal;
        end
        $display("PASS: TCP ESTABLISHED!");

        // ---------------------------------------------------------------------
        // TEST 3: Bidirectional Telemetry Command ("STAT") -> 56B Reply
        // ---------------------------------------------------------------------
        $display("=== TEST 3: Bidirectional TCP Telemetry (STAT) ===");
        build_tcp_pkt(pc_seq, fpga_isn + 32'd1, 8'h18, 4); // PSH+ACK
        tx_pkt_buf[54] = "S"; tx_pkt_buf[55] = "T"; tx_pkt_buf[56] = "A"; tx_pkt_buf[57] = "T";
        send_rgmii_frame(58);
        pc_seq = pc_seq + 32'd4;

        // First packet might be pure ACK or piggybacked PSH+ACK with 56B telemetry
        wait_tx_frame(30000);
        ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
        if (ip_tot == 40) begin
            $display("  Got pure ACK, waiting for Telemetry PSH+ACK...");
            wait_tx_frame(30000);
            ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
        end
        pay_len = ip_tot - 40;
        if (verify_ip_csum() != 16'h0000 || verify_tcp_csum(ip_tot) != 16'h0000 ||
            pay_len != 56 || rx_cap_buf[54] != "E" || rx_cap_buf[55] != "F" || rx_cap_buf[56] != 8'h01) begin
            $display("DEBUG hdr14..59: %02x%02x %02x%02x csum=%02x%02x pay0..7=%02x %02x %02x %02x %02x %02x %02x %02x", rx_cap_buf[14],rx_cap_buf[15],rx_cap_buf[16],rx_cap_buf[17],rx_cap_buf[24],rx_cap_buf[25],rx_cap_buf[54],rx_cap_buf[55],rx_cap_buf[56],rx_cap_buf[57],rx_cap_buf[58],rx_cap_buf[59],rx_cap_buf[60],rx_cap_buf[61]);
            $display("FAIL: Bad Telemetry packet! pay_len=%0d magic=%c%c type=0x%02x ip_csum=0x%04x tcp_csum=0x%04x",
                     pay_len, rx_cap_buf[54], rx_cap_buf[55], rx_cap_buf[56],
                     verify_ip_csum(), verify_tcp_csum(ip_tot));
            $fatal;
        end
        $display("PASS: Received valid 56-byte Telemetry Packet (magic='EF', type=0x01, checksums OK)!");

        // ACK the 56 telemetry bytes
        build_tcp_pkt(pc_seq, fpga_isn + 32'd1 + 32'd56, 8'h10, 0);
        send_rgmii_frame(54);

        // ---------------------------------------------------------------------
        // TEST 4: Enable Test Pattern ("TPON") + Start Video ("VON!")
        // ---------------------------------------------------------------------
        $display("=== TEST 4: 128x128 Video Stream over TCP (TPON + VON!) ===");
        build_tcp_pkt(pc_seq, fpga_isn + 32'd57, 8'h18, 8);
        tx_pkt_buf[54] = "T"; tx_pkt_buf[55] = "P"; tx_pkt_buf[56] = "O"; tx_pkt_buf[57] = "N";
        tx_pkt_buf[58] = "V"; tx_pkt_buf[59] = "O"; tx_pkt_buf[60] = "N"; tx_pkt_buf[61] = "!";
        send_rgmii_frame(62);
        pc_seq = pc_seq + 32'd8;

        // Capture first 2 back-to-back 1024-byte video TCP segments!
        wait_tx_frame(50000);
        ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
        if (ip_tot == 40) begin
            wait_tx_frame(50000);
            ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
        end
        pay_len = ip_tot - 40;
        if (verify_ip_csum() != 16'h0000 || verify_tcp_csum(ip_tot) != 16'h0000 ||
            pay_len != 1024 || rx_cap_buf[54] != "E" || rx_cap_buf[55] != "F" || rx_cap_buf[56] != 8'h02) begin
            $display("FAIL: Bad Video Segment 1! pay_len=%0d magic=%c%c type=0x%02x ip_csum=0x%04x tcp_csum=0x%04x",
                     pay_len, rx_cap_buf[54], rx_cap_buf[55], rx_cap_buf[56],
                     verify_ip_csum(), verify_tcp_csum(ip_tot));
            $fatal;
        end
        $display("PASS: Video Segment 1 received (1024B, magic='EF', type=0x02, checksums OK)!");

        // Verify sliding window sends Segment 2 WITHOUT waiting for ACK (beats Linux Delayed ACK!)
        wait_tx_frame(50000);
        ip_tot = {rx_cap_buf[16], rx_cap_buf[17]};
        pay_len = ip_tot - 40;
        if (verify_ip_csum() != 16'h0000 || verify_tcp_csum(ip_tot) != 16'h0000 || pay_len != 1024) begin
            $display("FAIL: Bad Video Segment 2! pay_len=%0d ip_csum=0x%04x tcp_csum=0x%04x",
                     pay_len, verify_ip_csum(), verify_tcp_csum(ip_tot));
            $fatal;
        end
        $display("PASS: Video Segment 2 sent back-to-back in sliding window (1024B, checksums OK)!");

        $display("=== ALL SIMULATION TESTS PASSED! ===");
        $finish;
    end

endmodule
