// =============================================================================
// top_level.sv : EcoFlexAI T120F324 — Dual-Camera 100Hz Pure SystemVerilog Top
// =============================================================================
// Architecture (zero RISC-V CPU / zero proprietary IP):
//   1. phy_mdio_ctrl     : Autonomous RTL8211F-CG init (100M FD + RGMII delays)
//   2. eth_rgmii_100m    : 100BASE-TX RGMII MAC (100 MHz 4-phase TX, posedge RX)
//   3. net_tcp_ip_stack  : Hardware ARP + ICMP + TCP/IP (5000) + UDP Video (5002)
//   4. imx219_i2c_ctrl x2: Autonomous IMX219 I2C init for CAM2 and CAM3 (100 Hz)
//   5. mipi_cam_capture x2: MIPI_RX0 (CAM2) + MIPI_RX1 (CAM3) Ping-Pong 128x128
//   6. ecoflex_app       : Bidirectional TCP telemetry + dual 100Hz UDP streamer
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

    // Diagnostic UART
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

    // CAM2 IMX219 I2C & Enable (MIPI_RX0)
    output wire         CAM2_SCL,
    output wire         CAM2_SDA_OUT,
    output wire         CAM2_SDA_OE,
    input  wire         CAM2_SDA_IN,
    output wire         CAM2_EN,

    // CAM3 IMX219 I2C & Enable (MIPI_RX1)
    output wire         CAM3_SCL,
    output wire         CAM3_SDA_OUT,
    output wire         CAM3_SDA_OE,
    input  wire         CAM3_SDA_IN,
    output wire         CAM3_EN,

    // MIPI CSI-2 Receiver 0 (CAM2, MIPI_RX0)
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
    output wire         mipi_rx_inst1_CLEAR,

    // MIPI CSI-2 Receiver 1 (CAM3, MIPI_RX1)
    input  wire [63:0]  mipi_rx_inst2_DATA,
    input  wire         mipi_rx_inst2_VALID,
    input  wire [5:0]   mipi_rx_inst2_TYPE,
    input  wire [1:0]   mipi_rx_inst2_VC,
    input  wire [3:0]   mipi_rx_inst2_CNT,
    input  wire [3:0]   mipi_rx_inst2_HSYNC,
    input  wire [3:0]   mipi_rx_inst2_VSYNC,
    input  wire [17:0]  mipi_rx_inst2_ERROR,
    input  wire         mipi_rx_inst2_ULPS_CLK,
    input  wire [3:0]   mipi_rx_inst2_ULPS,

    output wire         mipi_rx_inst2_DPHY_RSTN,
    output wire         mipi_rx_inst2_RSTN,
    output wire [3:0]   mipi_rx_inst2_VC_ENA,
    output wire [1:0]   mipi_rx_inst2_LANES,
    output wire         mipi_rx_inst2_CLEAR,

    // 3x DRV8304SRHAR FOC Motor Drivers (U34=M1, U38=M2, U42=M3)
    output wire         MX_ENABLE,
    input  wire         MX_NFAULT,
    output wire         MX_SCLK,
    output wire         MX_MOSI_SDI,
    input  wire         MX_MISO_SDO,
    output wire         M1_SSCS,
    output wire         M2_SSCS,
    output wire         M3_SSCS,
    output wire         GYRO_CS_1,

    output wire         M1_INHA, M1_INLA, M1_INHB, M1_INLB, M1_INHC, M1_INLC,
    output wire         M2_INHA, M2_INLA, M2_INHB, M2_INLB, M2_INHC, M2_INLC,
    output wire         M3_INHA, M3_INLA, M3_INHB, M3_INLB, M3_INHC, M3_INLC,

    // 3x MCP3208T-CI/SL 12-bit Parallel SPI ADCs (U66, U68, U69)
    output wire         ADC_CLK,
    output wire         ADC_SHDN,
    output wire         ADC_1_DIN,
    input  wire         ADC_1_DOUT,
    output wire         ADC_2_DIN,
    input  wire         ADC_2_DOUT,
    output wire         ADC_3_DIN,
    input  wire         ADC_3_DOUT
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

    assign uart_tx_xb3_pin5 = 1'b1;

    // MIPI RX controls (both 2 lanes, VC0 only)
    assign mipi_rx_inst1_DPHY_RSTN = mipi_rst_n;
    assign mipi_rx_inst1_RSTN      = mipi_rst_n;
    assign mipi_rx_inst1_VC_ENA    = 4'b0001;
    assign mipi_rx_inst1_LANES     = 2'b01;
    assign mipi_rx_inst1_CLEAR     = 1'b0;

    assign mipi_rx_inst2_DPHY_RSTN = mipi_rst_n;
    assign mipi_rx_inst2_RSTN      = mipi_rst_n;
    assign mipi_rx_inst2_VC_ENA    = 4'b0001;
    assign mipi_rx_inst2_LANES     = 2'b01;
    assign mipi_rx_inst2_CLEAR     = 1'b0;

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
    // 2. 100BASE-TX RGMII Ethernet MAC (100 MHz quadrature TX, posedge RX)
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
    // 3. Hardware ARP + ICMP + TCP/IP (5000) + High-Speed UDP Video (5002)
    // =========================================================================
    logic        tcp_connected;
    logic        app_rx_valid;
    logic [7:0]  app_rx_data;
    logic        app_tx_valid;
    logic [7:0]  app_tx_data;
    logic        app_tx_flush;
    logic        app_tx_ready;
    logic        udp_tx_req;
    logic [10:0] udp_tx_len;
    logic        udp_tx_grant;
    logic [10:0] udp_tx_idx;
    logic [7:0]  udp_tx_data;
    logic [31:0] tcp_tx_bytes;
    logic [31:0] tcp_rx_bytes;
    logic [15:0] tcp_rtx_cnt;

    net_tcp_ip_stack #(
        .MY_MAC         (48'h00_12_34_56_78_9A),
        .MY_IP          ({8'd192, 8'd168, 8'd1, 8'd50}),
        .TCP_PORT       (16'd5000),
        .UDP_VIDEO_PORT (16'd5002),
        .CLK_HZ         (50_000_000),
        .SIM_FAST       (1'b0)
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
        .beacon_en        (1'b0),
        .beacon_payload   (128'd0),
        .udp_tx_req       (udp_tx_req),
        .udp_tx_len       (udp_tx_len),
        .udp_tx_grant     (udp_tx_grant),
        .udp_tx_idx       (udp_tx_idx),
        .udp_tx_data      (udp_tx_data)
    );

    // =========================================================================
    // 4. IMX219 I2C Auto-Initializers (CAM2 and CAM3, 128x128 RAW8 @ 100 Hz)
    // =========================================================================
    logic        cam0_i2c_wr_req, cam1_i2c_wr_req;
    logic [15:0] cam0_i2c_reg_addr, cam1_i2c_reg_addr;
    logic [7:0]  cam0_i2c_reg_data, cam1_i2c_reg_data;
    logic        cam0_i2c_wr_busy, cam1_i2c_wr_busy;
    logic        cam0_init_done, cam1_init_done;
    logic [7:0]  cam0_i2c_acks, cam0_i2c_nacks;
    logic [7:0]  cam1_i2c_acks, cam1_i2c_nacks;

    imx219_i2c_ctrl #(.CLK_HZ(50_000_000), .SIM_FAST(1'b0)) u_imx219_i2c_cam2 (
        .clk          (T120_GCLK),
        .rst_n        (sys_rst_n),
        .cam_en_n     (CAM2_EN),
        .i2c_scl      (CAM2_SCL),
        .i2c_sda_out  (CAM2_SDA_OUT),
        .i2c_sda_oe   (CAM2_SDA_OE),
        .i2c_sda_in   (CAM2_SDA_IN),
        .ext_wr_req   (cam0_i2c_wr_req),
        .ext_reg_addr (cam0_i2c_reg_addr),
        .ext_reg_data (cam0_i2c_reg_data),
        .ext_wr_busy  (cam0_i2c_wr_busy),
        .init_done    (cam0_init_done),
        .i2c_ack_cnt  (cam0_i2c_acks),
        .i2c_nack_cnt (cam0_i2c_nacks)
    );

    imx219_i2c_ctrl #(.CLK_HZ(50_000_000), .SIM_FAST(1'b0)) u_imx219_i2c_cam3 (
        .clk          (T120_GCLK),
        .rst_n        (sys_rst_n),
        .cam_en_n     (CAM3_EN),
        .i2c_scl      (CAM3_SCL),
        .i2c_sda_out  (CAM3_SDA_OUT),
        .i2c_sda_oe   (CAM3_SDA_OE),
        .i2c_sda_in   (CAM3_SDA_IN),
        .ext_wr_req   (cam1_i2c_wr_req),
        .ext_reg_addr (cam1_i2c_reg_addr),
        .ext_reg_data (cam1_i2c_reg_data),
        .ext_wr_busy  (cam1_i2c_wr_busy),
        .init_done    (cam1_init_done),
        .i2c_ack_cnt  (cam1_i2c_acks),
        .i2c_nack_cnt (cam1_i2c_nacks)
    );

    // =========================================================================
    // 5. Dual MIPI CSI-2 128x128 RAW8 Ping-Pong Frame Captures
    // =========================================================================
    logic        test_pattern_en;
    logic        cam0_frame_ready, cam1_frame_ready;
    logic [15:0] cam0_frame_seq, cam1_frame_seq;
    logic        cam0_frame_ack, cam1_frame_ack;
    logic [13:0] cam0_rd_addr, cam1_rd_addr;
    logic [7:0]  cam0_rd_data, cam1_rd_data;
    logic [31:0] cam0_frame_cnt, cam1_frame_cnt;
    logic [15:0] cam0_fps, cam1_fps;
    logic [15:0] cam0_last_lines, cam1_last_lines;
    logic [17:0] cam0_mipi_err, cam1_mipi_err;

    mipi_cam_capture #(.WIDTH_PIX(128), .HEIGHT_LINES(128), .CLK_HZ(50_000_000), .SIM_FAST(1'b0)) u_mipi_cap_cam2 (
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
        .frame_ready       (cam0_frame_ready),
        .frame_seq_o       (cam0_frame_seq),
        .frame_ack         (cam0_frame_ack),
        .rd_addr           (cam0_rd_addr),
        .rd_data           (cam0_rd_data),
        .frame_cnt_o       (cam0_frame_cnt),
        .fps_o             (cam0_fps),
        .last_lines_o      (cam0_last_lines),
        .mipi_err_sticky_o (cam0_mipi_err)
    );

    mipi_cam_capture #(.WIDTH_PIX(128), .HEIGHT_LINES(128), .CLK_HZ(50_000_000), .SIM_FAST(1'b0)) u_mipi_cap_cam3 (
        .mipi_clk          (pll_clk_50Mhz),
        .mipi_rst_n        (mipi_rst_n),
        .mipi_data         (mipi_rx_inst2_DATA),
        .mipi_valid        (mipi_rx_inst2_VALID),
        .mipi_type         (mipi_rx_inst2_TYPE),
        .mipi_cnt          (mipi_rx_inst2_CNT),
        .mipi_hsync        (mipi_rx_inst2_HSYNC),
        .mipi_vsync        (mipi_rx_inst2_VSYNC),
        .mipi_error        (mipi_rx_inst2_ERROR),
        .sys_clk           (T120_GCLK),
        .sys_rst_n         (sys_rst_n),
        .test_pattern_en   (test_pattern_en),
        .frame_ready       (cam1_frame_ready),
        .frame_seq_o       (cam1_frame_seq),
        .frame_ack         (cam1_frame_ack),
        .rd_addr           (cam1_rd_addr),
        .rd_data           (cam1_rd_data),
        .frame_cnt_o       (cam1_frame_cnt),
        .fps_o             (cam1_fps),
        .last_lines_o      (cam1_last_lines),
        .mipi_err_sticky_o (cam1_mipi_err)
    );

    // =========================================================================
    // 6. Safety-Hardened 3x 3-Phase FOC Motor + DRV8304 SPI + MCP3208 ADC Core
    // =========================================================================
    logic        foc_reg_we;
    logic [7:0]  foc_reg_addr;
    logic [31:0] foc_reg_wdata;
    logic [31:0] foc_reg_rdata;
    logic        foc_irq_20khz;
    logic [7:0]  foc_motor_status;
    logic [10:0] foc_m1_fault1, foc_m2_fault1, foc_m3_fault1;
    logic [10:0] foc_m1_ocp,    foc_m2_ocp,    foc_m3_ocp;
    logic [10:0] foc_m1_csa,    foc_m2_csa,    foc_m3_csa;
    logic [10:0] foc_spi_last_rdata;
    logic [11:0] foc_m1_soa, foc_m1_sob, foc_m1_soc;
    logic [11:0] foc_m2_soa, foc_m2_sob, foc_m2_soc;
    logic [11:0] foc_m3_soa, foc_m3_sob, foc_m3_soc;
    logic [31:0] foc_adc_cnt;

    foc_motor_subsystem #(
        .CLK_HZ   (50_000_000),
        .SIM_FAST (1'b0)
    ) u_foc_motors (
        .clk              (T120_GCLK),
        .rst_n            (sys_rst_n),
        .reg_we           (foc_reg_we),
        .reg_re           (1'b0),
        .reg_addr         (foc_reg_addr),
        .reg_wdata        (foc_reg_wdata),
        .reg_rdata        (foc_reg_rdata),
        .foc_irq_20khz    (foc_irq_20khz),
        .motor_status_o   (foc_motor_status),
        .m1_fault1_o      (foc_m1_fault1), .m2_fault1_o (foc_m2_fault1), .m3_fault1_o (foc_m3_fault1),
        .m1_ocp_o         (foc_m1_ocp),    .m2_ocp_o    (foc_m2_ocp),    .m3_ocp_o    (foc_m3_ocp),
        .m1_csa_o         (foc_m1_csa),    .m2_csa_o    (foc_m2_csa),    .m3_csa_o    (foc_m3_csa),
        .spi_last_rdata_o (foc_spi_last_rdata),
        .m1_soa_o         (foc_m1_soa),    .m1_sob_o    (foc_m1_sob),    .m1_soc_o    (foc_m1_soc),
        .m2_soa_o         (foc_m2_soa),    .m2_sob_o    (foc_m2_sob),    .m2_soc_o    (foc_m2_soc),
        .m3_soa_o         (foc_m3_soa),    .m3_sob_o    (foc_m3_sob),    .m3_soc_o    (foc_m3_soc),
        .adc_sample_cnt_o (foc_adc_cnt),
        .m1_hall          (3'b000),
        .m2_hall          (3'b000),
        .m3_hall          (3'b000),
        .mx_enable        (MX_ENABLE),
        .mx_nfault_n      (MX_NFAULT),
        .mx_sclk          (MX_SCLK),
        .mx_mosi_sdi      (MX_MOSI_SDI),
        .mx_miso_sdo      (MX_MISO_SDO),
        .m1_sscs          (M1_SSCS),
        .m2_sscs          (M2_SSCS),
        .m3_sscs          (M3_SSCS),
        .gyro_cs_1        (GYRO_CS_1),
        .m1_inha (M1_INHA), .m1_inla (M1_INLA), .m1_inhb (M1_INHB),
        .m1_inlb (M1_INLB), .m1_inhc (M1_INHC), .m1_inlc (M1_INLC),
        .m2_inha (M2_INHA), .m2_inla (M2_INLA), .m2_inhb (M2_INHB),
        .m2_inlb (M2_INLB), .m2_inhc (M2_INHC), .m2_inlc (M2_INLC),
        .m3_inha (M3_INHA), .m3_inla (M3_INLA), .m3_inhb (M3_INHB),
        .m3_inlb (M3_INLB), .m3_inhc (M3_INHC), .m3_inlc (M3_INLC),
        .adc_clk          (ADC_CLK),
        .adc_shdn_n       (ADC_SHDN),
        .adc1_din         (ADC_1_DIN), .adc1_dout (ADC_1_DOUT),
        .adc2_din         (ADC_2_DIN), .adc2_dout (ADC_2_DOUT),
        .adc3_din         (ADC_3_DIN), .adc3_dout (ADC_3_DOUT)
    );

    // =========================================================================
    // 7. Dual-Camera + FOC Motor Telemetry & 100Hz UDP Video Application
    // =========================================================================
    logic [7:0] led_ctrl;

    ecoflex_app #(.CLK_HZ(50_000_000), .SIM_FAST(1'b0)) u_app (
        .clk               (T120_GCLK),
        .rst_n             (sys_rst_n),
        .tcp_connected     (tcp_connected),
        .tcp_rx_valid      (app_rx_valid),
        .tcp_rx_data       (app_rx_data),
        .tcp_tx_valid      (app_tx_valid),
        .tcp_tx_data       (app_tx_data),
        .tcp_tx_flush      (app_tx_flush),
        .tcp_tx_ready      (app_tx_ready),
        .udp_tx_req        (udp_tx_req),
        .udp_tx_len        (udp_tx_len),
        .udp_tx_grant      (udp_tx_grant),
        .udp_tx_idx        (udp_tx_idx),
        .udp_tx_data       (udp_tx_data),
        .cam0_frame_ready  (cam0_frame_ready),
        .cam0_frame_seq    (cam0_frame_seq),
        .cam0_frame_ack    (cam0_frame_ack),
        .cam0_rd_addr      (cam0_rd_addr),
        .cam0_rd_data      (cam0_rd_data),
        .cam1_frame_ready  (cam1_frame_ready),
        .cam1_frame_seq    (cam1_frame_seq),
        .cam1_frame_ack    (cam1_frame_ack),
        .cam1_rd_addr      (cam1_rd_addr),
        .cam1_rd_data      (cam1_rd_data),
        .cam0_i2c_wr_req   (cam0_i2c_wr_req),
        .cam0_i2c_reg_addr (cam0_i2c_reg_addr),
        .cam0_i2c_reg_data (cam0_i2c_reg_data),
        .cam0_i2c_wr_busy  (cam0_i2c_wr_busy),
        .cam1_i2c_wr_req   (cam1_i2c_wr_req),
        .cam1_i2c_reg_addr (cam1_i2c_reg_addr),
        .cam1_i2c_reg_data (cam1_i2c_reg_data),
        .cam1_i2c_wr_busy  (cam1_i2c_wr_busy),
        .test_pattern_en   (test_pattern_en),
        .led_ctrl          (led_ctrl),
        .phy_init_done     (phy_init_done),
        .phy_addr          (phy_addr),
        .phy_link_up       (phy_link_up),
        .phy_speed         (phy_speed),
        .phy_duplex        (phy_duplex),
        .phy_bmsr          (phy_bmsr),
        .phy_physr         (phy_physr),
        .eth_tx_frames     (eth_tx_frames),
        .eth_rx_frames     (eth_rx_frames),
        .eth_rx_crc_err    (eth_rx_crc_err),
        .tcp_tx_bytes      (tcp_tx_bytes),
        .tcp_rx_bytes      (tcp_rx_bytes),
        .tcp_rtx_cnt       (tcp_rtx_cnt),
        .cam0_init_done    (cam0_init_done),
        .cam0_i2c_acks     (cam0_i2c_acks),
        .cam0_i2c_nacks    (cam0_i2c_nacks),
        .cam0_frame_cnt    (cam0_frame_cnt),
        .cam0_fps          (cam0_fps),
        .cam0_last_lines   (cam0_last_lines),
        .cam0_mipi_err     (cam0_mipi_err),
        .cam1_init_done    (cam1_init_done),
        .cam1_i2c_acks     (cam1_i2c_acks),
        .cam1_i2c_nacks    (cam1_i2c_nacks),
        .cam1_frame_cnt    (cam1_frame_cnt),
        .cam1_fps          (cam1_fps),
        .cam1_last_lines   (cam1_last_lines),
        .cam1_mipi_err     (cam1_mipi_err),
        .foc_reg_we        (foc_reg_we),
        .foc_reg_addr      (foc_reg_addr),
        .foc_reg_wdata     (foc_reg_wdata),
        .foc_motor_status  (foc_motor_status),
        .foc_m1_fault1     (foc_m1_fault1), .foc_m2_fault1 (foc_m2_fault1), .foc_m3_fault1 (foc_m3_fault1),
        .foc_m1_ocp        (foc_m1_ocp),    .foc_m2_ocp    (foc_m2_ocp),    .foc_m3_ocp    (foc_m3_ocp),
        .foc_m1_csa        (foc_m1_csa),    .foc_m2_csa    (foc_m2_csa),    .foc_m3_csa    (foc_m3_csa),
        .foc_spi_last_rdata(foc_spi_last_rdata),
        .foc_m1_soa        (foc_m1_soa),    .foc_m1_sob    (foc_m1_sob),    .foc_m1_soc    (foc_m1_soc),
        .foc_m2_soa        (foc_m2_soa),    .foc_m2_sob    (foc_m2_sob),    .foc_m2_soc    (foc_m2_soc),
        .foc_m3_soa        (foc_m3_soa),    .foc_m3_sob    (foc_m3_sob),    .foc_m3_soc    (foc_m3_soc),
        .foc_adc_cnt       (foc_adc_cnt)
    );

    // =========================================================================
    // 7. 1 Hz Diagnostic UART Printer
    // =========================================================================
    uart_diag_tx #(.CLK_HZ(50_000_000), .BAUD(115200)) u_uart_diag (
        .clk       (T120_GCLK),
        .rst_n     (sys_rst_n),
        .uart_tx   (fpga_uart_tx),
        .phy_addr  (phy_addr),
        .phy_bmsr  (phy_bmsr),
        .phy_physr (phy_physr),
        .tx_cnt    (eth_tx_frames[15:0]),
        .rx_cnt    (eth_rx_frames[15:0]),
        .crc_cnt   (eth_rx_crc_err[15:0]),
        .cam_acks  (cam0_i2c_acks),
        .cam_nacks (cam1_i2c_acks),
        .cam_fps   (cam0_fps)
    );

endmodule
`default_nettype wire
