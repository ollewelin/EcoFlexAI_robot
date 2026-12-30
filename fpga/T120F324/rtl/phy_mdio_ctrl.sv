// =============================================================================
// phy_mdio_ctrl.sv : Autonomous RTL8211F-CG MDIO Initializer & Link Monitor
// =============================================================================
// Pure SystemVerilog — zero CPU/SoC required.
// Sequence (verified against AnalogAI T120 RTL8211F-CG reference):
//   1. Hardware reset pulse (F2_RSTB LOW 50 ms, HIGH 300 ms)
//   2. Scan PHY addresses 1..7 (fallback 0) for Realtek PHYID1 == 0x001C
//   3. Enable RGMII internal TX/RX delays (page 0x0D08, reg 0x11 & 0x15)
//   4. Disable Green Ethernet (page 0x0A43, reg 0x1B=0x8011, 0x1C=0x573F)
//   5. Advertise 100M/10M only (GBCR=0x0000, ANAR=0x01E1, BMCR=0x1200)
//   6. Continuously poll BMSR (reg 0x01) & PHYSR (page 0x0A43, reg 0x1A)
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module phy_mdio_ctrl #(
    parameter int CLK_HZ   = 50_000_000,
    parameter bit SIM_FAST = 1'b0
) (
    input  wire         clk,
    input  wire         rst_n,

    // Physical MDIO & Reset pins
    output logic        phy_rst_n,
    output logic        mdc,
    output logic        mdio_out,
    output logic        mdio_oe,
    input  wire         mdio_in,

    // Live status outputs (for telemetry & LEDs)
    output logic        init_done,
    output logic [4:0]  phy_addr_o,
    output logic        link_up,
    output logic [1:0]  link_speed,   // 0=10M, 1=100M, 2=1000M
    output logic        link_duplex,  // 1=Full Duplex
    output logic [15:0] bmsr_o,
    output logic [15:0] physr_o
);

    // -------------------------------------------------------------------------
    // Timing constants
    // -------------------------------------------------------------------------
    localparam int MDC_HALF_CYCLES = SIM_FAST ? 2 : 20;           // 50MHz / 40 = 1.25 MHz MDC
    localparam int DLY_50MS        = SIM_FAST ? 20 : (CLK_HZ / 20);
    localparam int DLY_300MS       = SIM_FAST ? 40 : ((CLK_HZ / 10) * 3);
    localparam int DLY_1MS         = SIM_FAST ? 5  : (CLK_HZ / 1000);
    localparam int DLY_100MS       = SIM_FAST ? 50 : (CLK_HZ / 10);

    // 2-FF synchronizer for mdio_in
    logic mdio_in_s1, mdio_in_s2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mdio_in_s1 <= 1'b1;
            mdio_in_s2 <= 1'b1;
        end else begin
            mdio_in_s1 <= mdio_in;
            mdio_in_s2 <= mdio_in_s1;
        end
    end

    // -------------------------------------------------------------------------
    // Low-level Clause 22 MDIO Shifter (64 bits: 32 preamble + 32 frame)
    // -------------------------------------------------------------------------
    logic        mdio_start;
    logic        mdio_is_write;
    logic [4:0]  mdio_phy;
    logic [4:0]  mdio_reg;
    logic [15:0] mdio_wdata;
    logic [15:0] mdio_rdata;
    logic        mdio_busy;
    logic        mdio_done;

    logic [5:0]  bit_idx;
    logic [7:0]  mdc_cnt;
    logic        mdc_phase; // 0 = low half, 1 = high half
    logic [63:0] tx_shift;
    logic [15:0] rx_shift;
    logic        active_write;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mdc          <= 1'b0;
            mdio_out     <= 1'b1;
            mdio_oe      <= 1'b0;
            mdio_busy    <= 1'b0;
            mdio_done    <= 1'b0;
            mdio_rdata   <= 16'h0000;
            bit_idx      <= 6'd0;
            mdc_cnt      <= 8'd0;
            mdc_phase    <= 1'b0;
            tx_shift     <= 64'hFFFF_FFFF_FFFF_FFFF;
            rx_shift     <= 16'h0000;
            active_write <= 1'b0;
        end else begin
            mdio_done <= 1'b0;
            if (!mdio_busy) begin
                mdc      <= 1'b0;
                mdio_oe  <= 1'b0;
                mdio_out <= 1'b1;
                if (mdio_start) begin
                    mdio_busy    <= 1'b1;
                    active_write <= mdio_is_write;
                    bit_idx      <= 6'd0;
                    mdc_cnt      <= 8'd0;
                    mdc_phase    <= 1'b0;
                    // Build 64-bit Clause 22 frame:
                    // [63:32] 32x '1' preamble
                    // [31:30] ST = 2'b01
                    // [29:28] OP = 2'b01 (write) or 2'b10 (read)
                    // [27:23] PHYAD
                    // [22:18] REGAD
                    // [17:16] TA = 2'b10 (write) or 2'bZZ (read)
                    // [15:0]  DATA
                    tx_shift <= {
                        32'hFFFF_FFFF,
                        2'b01,
                        (mdio_is_write ? 2'b01 : 2'b10),
                        mdio_phy,
                        mdio_reg,
                        2'b10,
                        mdio_wdata
                    };
                    rx_shift <= 16'h0000;
                end
            end else begin
                if (mdc_cnt == 8'd0 && mdc_phase == 1'b0) begin
                    // Start of low half: drive MDIO output
                    mdc <= 1'b0;
                    if (active_write || bit_idx < 6'd46) begin
                        mdio_oe  <= 1'b1;
                        mdio_out <= tx_shift[63];
                    end else begin
                        mdio_oe  <= 1'b0;
                        mdio_out <= 1'b1;
                    end
                end

                if (mdc_cnt == MDC_HALF_CYCLES - 1) begin
                    mdc_cnt <= 8'd0;
                    if (mdc_phase == 1'b0) begin
                        // Rising edge of MDC
                        mdc       <= 1'b1;
                        mdc_phase <= 1'b1;
                        // Sample RX data during bits 48..63 on read
                        if (!active_write && bit_idx >= 6'd48) begin
                            rx_shift <= {rx_shift[14:0], mdio_in_s2};
                        end
                    end else begin
                        // Falling edge of MDC -> advance bit
                        mdc       <= 1'b0;
                        mdc_phase <= 1'b0;
                        tx_shift  <= {tx_shift[62:0], 1'b1};
                        if (bit_idx == 6'd63) begin
                            mdio_busy  <= 1'b0;
                            mdio_done  <= 1'b1;
                            mdio_oe    <= 1'b0;
                            mdio_rdata <= rx_shift;
                        end else begin
                            bit_idx <= bit_idx + 6'd1;
                        end
                    end
                end else begin
                    mdc_cnt <= mdc_cnt + 8'd1;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // High-Level RTL8211F Init & Polling Sequencer
    // -------------------------------------------------------------------------
    typedef enum logic [4:0] {
        ST_RST_LOW,
        ST_RST_WAIT,
        ST_SCAN_RD,
        ST_SCAN_WAIT,
        ST_PAGE_D08,
        ST_RD_REG11,
        ST_WR_REG11,
        ST_RD_REG15,
        ST_WR_REG15,
        ST_PAGE_0_A,
        ST_PAGE_A43_G,
        ST_WR_GREEN1,
        ST_WR_GREEN2,
        ST_PAGE_0_B,
        ST_WR_GBCR,
        ST_WR_ANAR,
        ST_WR_BMCR,
        ST_POLL_WAIT,
        ST_POLL_BMSR1,
        ST_POLL_BMSR2,
        ST_POLL_PAGE_A43,
        ST_POLL_PHYSR,
        ST_POLL_PAGE_0
    } seq_t;

    seq_t        state;
    logic [25:0] timer;
    logic [4:0]  scan_addr;
    logic [4:0]  active_phy;
    logic        cmd_sent;
    logic [15:0] tmp_reg;

    assign phy_addr_o = active_phy;

    // Helper task-like pattern via state machine
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= ST_RST_LOW;
            phy_rst_n     <= 1'b0;
            timer         <= 26'd0;
            scan_addr     <= 5'd1;
            active_phy    <= 5'd1;
            init_done     <= 1'b0;
            link_up       <= 1'b0;
            link_speed    <= 2'd0;
            link_duplex   <= 1'b0;
            bmsr_o        <= 16'h0000;
            physr_o       <= 16'h0000;
            mdio_start    <= 1'b0;
            mdio_is_write <= 1'b0;
            mdio_phy      <= 5'd1;
            mdio_reg      <= 5'd0;
            mdio_wdata    <= 16'h0000;
            cmd_sent      <= 1'b0;
            tmp_reg       <= 16'h0000;
        end else begin
            mdio_start <= 1'b0;

            case (state)
                ST_RST_LOW: begin
                    phy_rst_n <= 1'b0;
                    if (timer >= DLY_50MS) begin
                        timer     <= 26'd0;
                        phy_rst_n <= 1'b1;
                        state     <= ST_RST_WAIT;
                    end else begin
                        timer <= timer + 26'd1;
                    end
                end

                ST_RST_WAIT: begin
                    phy_rst_n <= 1'b1;
                    if (timer >= DLY_300MS) begin
                        timer     <= 26'd0;
                        scan_addr <= 5'd1;
                        cmd_sent  <= 1'b0;
                        state     <= ST_SCAN_RD;
                    end else begin
                        timer <= timer + 26'd1;
                    end
                end

                // Scan PHY addresses 1..7 then 0 for PHYID1 == 0x001C
                ST_SCAN_RD: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b0;
                        mdio_phy      <= scan_addr;
                        mdio_reg      <= 5'd2; // PHYID1
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        if (mdio_rdata == 16'h001C) begin
                            active_phy <= scan_addr;
                            state      <= ST_PAGE_D08;
                        end else if (scan_addr == 5'd0) begin
                            // Fallback default = 1 if none answered (e.g. sim)
                            active_phy <= 5'd1;
                            state      <= ST_PAGE_D08;
                        end else if (scan_addr == 5'd31) begin
                            scan_addr  <= 5'd0;
                        end else begin
                            scan_addr  <= scan_addr + 5'd1;
                        end
                    end
                end

                // Page 0x0D08: RGMII TX/RX internal delays
                ST_PAGE_D08: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1F;
                        mdio_wdata    <= 16'h0D08;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_RD_REG11;
                    end
                end

                ST_RD_REG11: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b0;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h11;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        tmp_reg  <= mdio_rdata | 16'h0108; // (1<<8)|(1<<3) TX delay
                        state    <= ST_WR_REG11;
                    end
                end

                ST_WR_REG11: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h11;
                        mdio_wdata    <= tmp_reg;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_RD_REG15;
                    end
                end

                ST_RD_REG15: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b0;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h15;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        tmp_reg  <= mdio_rdata | 16'h0008; // (1<<3) RX delay 2 ns
                        state    <= ST_WR_REG15;
                    end
                end

                ST_WR_REG15: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h15;
                        mdio_wdata    <= tmp_reg;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_PAGE_0_A;
                    end
                end

                ST_PAGE_0_A: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1F;
                        mdio_wdata    <= 16'h0000;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_PAGE_A43_G;
                    end
                end

                // Disable Green Ethernet (page 0x0A43)
                ST_PAGE_A43_G: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1F;
                        mdio_wdata    <= 16'h0A43;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_WR_GREEN1;
                    end
                end

                ST_WR_GREEN1: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1B;
                        mdio_wdata    <= 16'h8011;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_WR_GREEN2;
                    end
                end

                ST_WR_GREEN2: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1C;
                        mdio_wdata    <= 16'h573F;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_PAGE_0_B;
                    end
                end

                ST_PAGE_0_B: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1F;
                        mdio_wdata    <= 16'h0000;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_WR_GBCR;
                    end
                end

                // Disable 1000BASE-T, advertise 100M/10M, restart Auto-Neg
                ST_WR_GBCR: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'd9;
                        mdio_wdata    <= 16'h0000;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_WR_ANAR;
                    end
                end

                ST_WR_ANAR: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'd4;
                        mdio_wdata    <= 16'h01E1;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_WR_BMCR;
                    end
                end

                ST_WR_BMCR: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'd0;
                        mdio_wdata    <= 16'h1200;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent  <= 1'b0;
                        init_done <= 1'b1;
                        timer     <= 26'd0;
                        state     <= ST_POLL_WAIT;
                    end
                end

                // Periodic status polling (~100 ms)
                ST_POLL_WAIT: begin
                    if (timer >= DLY_100MS) begin
                        timer    <= 26'd0;
                        cmd_sent <= 1'b0;
                        state    <= ST_POLL_BMSR1;
                    end else begin
                        timer <= timer + 26'd1;
                    end
                end

                ST_POLL_BMSR1: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b0;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'd1;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_POLL_BMSR2;
                    end
                end

                ST_POLL_BMSR2: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b0;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'd1;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        bmsr_o   <= mdio_rdata;
                        link_up  <= (mdio_rdata != 16'hFFFF) && mdio_rdata[2];
                        state    <= ST_POLL_PAGE_A43;
                    end
                end

                ST_POLL_PAGE_A43: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1F;
                        mdio_wdata    <= 16'h0A43;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        state    <= ST_POLL_PHYSR;
                    end
                end

                ST_POLL_PHYSR: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b0;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1A;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent    <= 1'b0;
                        physr_o     <= mdio_rdata;
                        link_speed  <= mdio_rdata[5:4];
                        link_duplex <= mdio_rdata[3];
                        state       <= ST_POLL_PAGE_0;
                    end
                end

                ST_POLL_PAGE_0: begin
                    if (!cmd_sent) begin
                        mdio_start    <= 1'b1;
                        mdio_is_write <= 1'b1;
                        mdio_phy      <= active_phy;
                        mdio_reg      <= 5'h1F;
                        mdio_wdata    <= 16'h0000;
                        cmd_sent      <= 1'b1;
                    end else if (mdio_done) begin
                        cmd_sent <= 1'b0;
                        timer    <= 26'd0;
                        state    <= ST_POLL_WAIT;
                    end
                end

                default: state <= ST_RST_LOW;
            endcase
        end
    end

endmodule
`default_nettype wire
