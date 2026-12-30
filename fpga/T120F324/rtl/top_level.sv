// =============================================================================
// top_level.sv : EcoFlexAI T120F324 — 100% Pure SystemVerilog Top Level
// =============================================================================
// Architecture (zero RISC-V CPU / zero proprietary IP):
//   1. phy_mdio_ctrl    : Autonomous RTL8211F-CG init (100M FD + RGMII delays)
//   2. eth_rgmii_100m   : 100BASE-TX RGMII MAC (50 MHz 2-phase TX, negedge RX)
//   3. net_tcp_ip_stack : Hardware ARP + ICMP Ping + Bidirectional TCP/IP (5000)
//   4. imx219_i2c_ctrl  : Autonomous IMX219 I2C init (128x128 RAW8 @ 100 Hz)
//   5. mipi_cam_capture : MIPI CSI-2 2-lane double-buffered 128x128 capture
//   6. ecoflex_app      : Bidirectional TCP telemetry + 128x128 video streamer
//
// Network defaults:
//   IP  : 192.168.1.50
//   MAC : 00:12:34:56:78:9A
//   TCP : Port 5000
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module top_level (
    // Clocks (from T120_GCLK 50 MHz & PLL_BR0)
    input  wire         T120_GCLK,
    input  wire         pll_clk_50Mhz,
    input  wire         pll_clk_100Mhz,
    input  wire         pll_clk_80Mhz,
    input  wire         pll_inst1_LOCKED,

    // Debug UART pins (held idle HIGH)
    output wire         fpga_uart_tx,
    output wire         uart_tx_xb3_pin5,

    // Ethernet PHY (RTL8211F-CG)
    output wire         F2_MDC,
    input  wire         F2_MDIO_IN,
    output wire         F2_MDIO_OUT,
    output wire         F2_MDIO_OE,
    output wire         F2_RSTB,

    input  wire         F2_RXC,
    input  wire         F2_RXCTL,
    input  wire         F2_RXD0,
    input  wire         F2_RXD1,
    input  wire         F2_RXD2,
    input  wire         F2_RXD3,

    output wire         F2_TXC,
    output wire         F2_TXCTL,
    output wire         F2_TXD0,
    output wire         F2_TXD1,
    output wire         F2_TXD2,
    output wire         F2_TXD3,

    input  wire         F2_INTB,
    input  wire         F2_EXT_CLK,

    // Debug / Status LEDs (CAM3 pins used as LEDs on board)
    output wire         CAM3_SCL,
    output wire         CAM3_SDA_OUT,
    output wire         CAM3_SDA_OE,
    input  wire         CAM3_SDA_IN,
    output wire         CAM3_EN,

    // CAM2 IMX219 I2C & Enable
    output wire         CAM2_SCL,
    output wire         CAM2_SDA_OUT,
    output wire         CAM2_SDA_OE,
    input  wire         CAM2_SDA_IN,
    output wire         CAM2_EN,

    // MIPI CSI-2 Receiver (CAM2, MIPI_RX0)
    input  wire [63:0]  mipi_rx_inst1_DATA,
    input  wire         mipi_rx_inst1_VALID,
    input  wire [5:0]   mipi_rx_inst1_TYPE,
    input  wire [1:0]   mipi_rx_inst1_VC,
    input  wire [3:0]   mipi_rx_inst1_CNT,
    input  wire [3:0]   mipi_rx_inst1_HSYNC,
    input  wire [3:0]   mipi_rx_inst1_VSYNC,
    input  wire [17:0]  mipi_rx_inst1_ERROR,
    input  wire         mipi_rx_inst1_ULPS_CLK,
    input  wire [3:0]   mipi_rx_inst1_ULPS,

    output wire         mipi_rx_inst1_DPHY_RSTN,
    output wire         mipi_rx_inst1_RSTN,
    output wire [3:0]   mipi_rx_inst1_VC_ENA,
    output wire [1:0]   mipi_rx_inst1_LANES,
    output wire         mipi_rx_inst1_CLEAR
);

    // =========================================================================
    // Power-On Reset Synchronizers
    // =========================================================================
    logic [15:0] por_cnt = 16'd0;
    logic        sys_rst_n = 1'b0;

    always_ff @(posedge T120_GCLK) begin
        if (por_cnt != 16'hFFFF) begin
            por_cnt   <= por_cnt + 16'd1;
            sys_rst_n <= 1'b0;
        end else begin
            sys_rst_n <= 1'b1;
        end
    end

    logic mipi_rst_s1, mipi_rst_n;
    always_ff @(posedge pll_clk_50Mhz or negedge sys_rst_n) begin
        if (!sys_rst_n) begin
            mipi_rst_s1 <= 1'b0;
            mipi_rst_n  <= 1'b0;
        end else begin
            mipi_rst_s1 <= 1'b1;
            mipi_rst_n  <= mipi_rst_s1;
        end
    end

    // Hold secondary UART output idle HIGH (fpga_uart_tx driven by uart_diag_tx)
    assign uart_tx_xb3_pin5 = 1'b1;

    // MIPI RX control (2 lanes, VC0 only)
    assign mipi_rx_inst1_DPHY_RSTN = mipi_rst_n;
    assign mipi_rx_inst1_RSTN      = mipi_rst_n;
    assign mipi_rx_inst1_VC_ENA    = 4'b0001;
    assign mipi_rx_inst1_LANES     = 2'b01; // 2 lanes
    assign mipi_rx_inst1_CLEAR     = 1'b0;

    // =========================================================================
    // 1. RTL8211F PHY MDIO Auto-Init & Link Monitor
    // =========================================================================
    logic        phy_init_done;
    logic [4:0]  phy_addr;
    logic        phy_link_up;
    logic [1:0]  phy_speed;
    logic        phy_duplex;
    logic [15:0] phy_bmsr;
    logic [15:0] phy_physr;

    phy_mdio_ctrl #(
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b0)
    ) u_phy_mdio (
        .clk         (T120_GCLK),
        .rst_n       (sys_rst_n),
        .phy_rst_n   (F2_RSTB),
        .mdc         (F2_MDC),
        .mdio_out    (F2_MDIO_OUT),
        .mdio_oe     (F2_MDIO_OE),
        .mdio_in     (F2_MDIO_IN),
        .init_done   (phy_init_done),
        .phy_addr_o  (phy_addr),
        .link_up     (phy_link_up),
        .link_speed  (phy_speed),
        .link_duplex (phy_duplex),
        .bmsr_o      (phy_bmsr),
        .physr_o     (phy_physr)
    );

    // =========================================================================
    // 2. 100BASE-TX RGMII Ethernet MAC
    // =========================================================================
    logic        mac_tx_we;
    logic [10:0] mac_tx_waddr;
    logic [7:0]  mac_tx_wdata;
    logic        mac_tx_start;
    logic [10:0] mac_tx_len;
    logic        mac_tx_busy;

    logic        mac_rx_valid;
    logic [10:0] mac_rx_len;
    logic        mac_rx_ack;
    logic [10:0] mac_rx_raddr;
    logic [7:0]  mac_rx_rdata;

    logic [31:0] eth_tx_frames;
    logic [31:0] eth_rx_frames;
    logic [31:0] eth_rx_crc_err;

    logic [3:0]  rgmii_txd_bus;
    assign {F2_TXD3, F2_TXD2, F2_TXD1, F2_TXD0} = rgmii_txd_bus;

    eth_rgmii_100m u_eth_mac (
        .sys_clk        (T120_GCLK),
        .tx_clk_100m    (pll_clk_100Mhz),
        .sys_rst_n      (sys_rst_n),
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
        .tx_frame_cnt   (eth_tx_frames),
        .rx_frame_cnt   (eth_rx_frames),
        .rx_crc_err_cnt (eth_rx_crc_err),
        .rgmii_txc      (F2_TXC),
        .rgmii_txctl    (F2_TXCTL),
        .rgmii_txd      (rgmii_txd_bus),
        .rgmii_rxc      (F2_RXC),
        .rgmii_rxctl    (F2_RXCTL),
        .rgmii_rxd      ({F2_RXD3, F2_RXD2, F2_RXD1, F2_RXD0})
    );

    // =========================================================================
    // 3. Pure SystemVerilog ARP + ICMP + Bidirectional TCP/IP Stack
    // =========================================================================
    logic        tcp_connected;
    logic        app_rx_valid;
    logic [7:0]  app_rx_data;
    logic        app_tx_valid;
    logic [7:0]  app_tx_data;
    logic        app_tx_flush;
    logic        app_tx_ready;
    logic [31:0] tcp_tx_bytes;
    logic [31:0] tcp_rx_bytes;
    logic [15:0] tcp_rtx_cnt;

    net_tcp_ip_stack #(
        .MY_MAC   (48'h00_12_34_56_78_9A),
        .MY_IP    ({8'd192, 8'd168, 8'd1, 8'd50}),
        .TCP_PORT (16'd5000),
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b0)
    ) u_net_stack (
        .clk              (T120_GCLK),
        .rst_n            (sys_rst_n),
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
        .beacon_en        (1'b1),
        .beacon_payload   ({
            cam_fps,                // [127:112]
            cam_i2c_nacks,          // [111:104]
            cam_i2c_acks,           // [103:96]
            eth_rx_crc_err[15:0],   // [95:80]
            eth_rx_frames[15:0],    // [79:64]
            eth_tx_frames[15:0],    // [63:48]
            phy_physr,              // [47:32]
            phy_bmsr,               // [31:16]
            {3'b0, phy_addr},       // [15:8]
            8'hEF                   // [7:0] magic
        })
    );

    // =========================================================================
    // 4. IMX219 I2C Auto-Initializer (128x128 RAW8 @ 100 Hz)
    // =========================================================================
    logic        cam_i2c_wr_req;
    logic [15:0] cam_i2c_reg_addr;
    logic [7:0]  cam_i2c_reg_data;
    logic        cam_i2c_wr_busy;
    logic        cam_init_done;
    logic [7:0]  cam_i2c_acks;
    logic [7:0]  cam_i2c_nacks;

    imx219_i2c_ctrl #(
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b0)
    ) u_imx219_i2c (
        .clk          (T120_GCLK),
        .rst_n        (sys_rst_n),
        .cam_en_n     (CAM2_EN),
        .i2c_scl      (CAM2_SCL),
        .i2c_sda_out  (CAM2_SDA_OUT),
        .i2c_sda_oe   (CAM2_SDA_OE),
        .i2c_sda_in   (CAM2_SDA_IN),
        .ext_wr_req   (cam_i2c_wr_req),
        .ext_reg_addr (cam_i2c_reg_addr),
        .ext_reg_data (cam_i2c_reg_data),
        .ext_wr_busy  (cam_i2c_wr_busy),
        .init_done    (cam_init_done),
        .i2c_ack_cnt  (cam_i2c_acks),
        .i2c_nack_cnt (cam_i2c_nacks)
    );

    // =========================================================================
    // 5. MIPI CSI-2 128x128 RAW8 Double-Buffered Frame Capture
    // =========================================================================
    logic        test_pattern_en;
    logic        cam_frame_ready;
    logic [15:0] cam_frame_seq;
    logic        cam_frame_ack;
    logic [13:0] cam_rd_addr;
    logic [7:0]  cam_rd_data;
    logic [31:0] cam_frame_cnt;
    logic [15:0] cam_fps;
    logic [15:0] cam_last_lines;
    logic [17:0] mipi_err_sticky;

    mipi_cam_capture #(
        .WIDTH_PIX    (128),
        .HEIGHT_LINES (128),
        .CLK_HZ       (50_000_000),
        .SIM_FAST     (1'b0)
    ) u_mipi_cap (
        .mipi_clk          (pll_clk_50Mhz),
        .mipi_rst_n        (mipi_rst_n),
        .mipi_data         (mipi_rx_inst1_DATA),
        .mipi_valid        (mipi_rx_inst1_VALID),
        .mipi_type         (mipi_rx_inst1_TYPE),
        .mipi_cnt          (mipi_rx_inst1_CNT),
        .mipi_hsync        (mipi_rx_inst1_HSYNC),
        .mipi_vsync        (mipi_rx_inst1_VSYNC),
        .mipi_error        (mipi_rx_inst1_ERROR),
        .sys_clk           (T120_GCLK),
        .sys_rst_n         (sys_rst_n),
        .test_pattern_en   (test_pattern_en),
        .frame_ready       (cam_frame_ready),
        .frame_seq_o       (cam_frame_seq),
        .frame_ack         (cam_frame_ack),
        .rd_addr           (cam_rd_addr),
        .rd_data           (cam_rd_data),
        .frame_cnt_o       (cam_frame_cnt),
        .fps_o             (cam_fps),
        .last_lines_o      (cam_last_lines),
        .mipi_err_sticky_o (mipi_err_sticky)
    );

    // =========================================================================
    // 6. EcoFlexAI Telemetry & Video Streaming Application
    // =========================================================================
    logic [7:0] led_ctrl;

    ecoflex_app #(
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b0)
    ) u_app (
        .clk              (T120_GCLK),
        .rst_n            (sys_rst_n),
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
        .cam_i2c_wr_req   (cam_i2c_wr_req),
        .cam_i2c_reg_addr (cam_i2c_reg_addr),
        .cam_i2c_reg_data (cam_i2c_reg_data),
        .cam_i2c_wr_busy  (cam_i2c_wr_busy),
        .test_pattern_en  (test_pattern_en),
        .led_ctrl         (led_ctrl),
        .phy_init_done    (phy_init_done),
        .phy_addr         (phy_addr),
        .phy_link_up      (phy_link_up),
        .phy_speed        (phy_speed),
        .phy_duplex       (phy_duplex),
        .phy_bmsr         (phy_bmsr),
        .phy_physr        (phy_physr),
        .eth_tx_frames    (eth_tx_frames),
        .eth_rx_frames    (eth_rx_frames),
        .eth_rx_crc_err   (eth_rx_crc_err),
        .tcp_tx_bytes     (tcp_tx_bytes),
        .tcp_rx_bytes     (tcp_rx_bytes),
        .tcp_rtx_cnt      (tcp_rtx_cnt),
        .cam_init_done    (cam_init_done),
        .cam_i2c_acks     (cam_i2c_acks),
        .cam_i2c_nacks    (cam_i2c_nacks),
        .cam_frame_cnt    (cam_frame_cnt),
        .cam_fps          (cam_fps),
        .cam_last_lines   (cam_last_lines),
        .mipi_err_sticky  (mipi_err_sticky)
    );

    // =========================================================================
    // 7. 1 Hz Diagnostic UART Printer (115200 baud on fpga_uart_tx)
    // =========================================================================
    uart_diag_tx #(
        .CLK_HZ (50_000_000),
        .BAUD   (115200)
    ) u_uart_diag (
        .clk       (T120_GCLK),
        .rst_n     (sys_rst_n),
        .uart_tx   (fpga_uart_tx),
        .phy_addr  (phy_addr),
        .phy_bmsr  (phy_bmsr),
        .phy_physr (phy_physr),
        .tx_cnt    (eth_tx_frames[15:0]),
        .rx_cnt    (eth_rx_frames[15:0]),
        .crc_cnt   (eth_rx_crc_err[15:0]),
        .cam_acks  (cam_i2c_acks),
        .cam_nacks (cam_i2c_nacks),
        .cam_fps   (cam_fps)
    );

    // =========================================================================
    // Status LEDs (heartbeat + link/TCP status)
    // =========================================================================
    logic [25:0] hb_cnt;
    always_ff @(posedge T120_GCLK or negedge sys_rst_n) begin
        if (!sys_rst_n) hb_cnt <= 26'd0;
        else            hb_cnt <= hb_cnt + 26'd1;
    end

    assign CAM3_SCL     = hb_cnt[24];                    // Heartbeat (~1.5 Hz)
    assign CAM3_SDA_OUT = phy_link_up | led_ctrl[1];     // Solid ON when 100M link up
    assign CAM3_SDA_OE  = 1'b1;
    assign CAM3_EN      = tcp_connected | led_ctrl[2];   // ON when TCP connected

endmodule
`default_nettype wire
