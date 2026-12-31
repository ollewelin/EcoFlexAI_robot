// =============================================================================
// drv8304_spi_ctrl.sv : SPI Mode 1 Master for 3x TI DRV8304SRHAR (U34, U38, U42)
// =============================================================================
// Protocol (per TI DRV8304 datasheet SLVSE39B Section 7.5.1):
//   - 16-bit frame: [15] R/W (1=Read, 0=Write), [14:11] Addr (0x0..0x6), [10:0] Data
//   - SDO response: [15:11] Don't care, [10:0] Register data
//   - SPI Mode 1 (CPOL=0, CPHA=1):
//       * SCLK idles LOW (0) when nSCS transitions H->L and L->H
//       * SDI changes on SCLK rising edge, captured by DRV8304 on falling edge
//       * SDO shifted out by DRV8304 on rising edge, sampled by FPGA on falling edge
//   - Timing @ 50 MHz (HALF_DIV = 16 -> f_SCLK = 1.5625 MHz, tCLK = 640 ns >> 200 ns):
//       * tSU_nSCS = 320 ns (min 100 ns)
//       * tHD_nSCS = 320 ns (min 100 ns)
//       * tHI_nSCS = 1280 ns (min 600 ns)
//   - Shared SPI bus safety:
//       * U65 (ASM330LHHTR IMU) shares MX-SCLK/MOSI/MISO -> gyro_cs_1 is held HIGH (1)!
//   - Autonomous startup:
//       * When mx_enable_req goes 1, asserts MX_ENABLE=1, waits 1.5 ms (tWAKE),
//         then configures U34, U38, U42:
//           Reg 0x02 = 11'h000 (6x PWM mode, CPUV & GDF enabled)
//           Reg 0x05 = 11'h345 (DEAD_TIME=11b=400ns, OCP_MODE=01b retry, VDS=0.90V)
//           Reg 0x06 = 11'h283 (VREF_DIV=1 VREF/2, CSA_GAIN=10b=20V/V, SEN_LVL=1.0V)
//         and continuously polls Reg 0x00 (FAULT_STATUS_1) & Reg 0x01 (VGS_STATUS_2)
//         for all 3 drivers whenever no on-demand CPU/TCP SPI command is pending.
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module drv8304_spi_ctrl #(
    parameter int CLK_HZ   = 50_000_000,
    parameter int HALF_DIV = 64,          // 50 MHz / 128 = 390.6 kHz SCLK (1.28 us high for 4.7k OD pullup)
    parameter bit SIM_FAST = 1'b0
) (
    input  wire        clk,
    input  wire        rst_n,

    // Control & Status
    input  wire        mx_enable_req,     // 0 = DRV8304 Sleep Mode, 1 = Wake & Init
    output logic       drv_ready,         // 1 after tWAKE + initial SPI config done
    output logic       init_done,

    // On-Demand SPI Command Port (from RISC-V or TCP)
    input  wire        cmd_req,           // 1-cycle strobe
    input  wire [1:0]  cmd_drv,           // 0=U34(M1), 1=U38(M2), 2=U42(M3)
    input  wire        cmd_rw,            // 1=Read, 0=Write
    input  wire [3:0]  cmd_addr,          // Register 0x0..0x6
    input  wire [10:0] cmd_wdata,
    output logic       cmd_busy,
    output logic       cmd_done,          // 1-cycle pulse when response valid
    output logic [10:0] cmd_rdata,

    // Continuously Polled Fault & Config Mirrors (all 3 drivers)
    output logic [10:0] m1_fault1, m1_vgs2, m1_drv_ctrl, m1_ocp_ctrl, m1_csa_ctrl,
    output logic [10:0] m2_fault1, m2_vgs2, m2_drv_ctrl, m2_ocp_ctrl, m2_csa_ctrl,
    output logic [10:0] m3_fault1, m3_vgs2, m3_drv_ctrl, m3_ocp_ctrl, m3_csa_ctrl,

    // Physical Pins to DRV8304SRHAR x3 + Shared IMU CS
    output logic       mx_enable,
    output logic       mx_sclk,
    output logic       mx_mosi_sdi,
    input  wire        mx_miso_sdo,
    output logic       m1_sscs,
    output logic       m2_sscs,
    output logic       m3_sscs,
    output wire        gyro_cs_1          // Held HIGH to keep U65 IMU off SPI bus
);

    assign gyro_cs_1 = 1'b1;

    // 10 ms wake-up delay (extra margin for 4.7 uF DVDD cap C75 vs 1 uF datasheet)
    localparam int WAKE_CYCLES = SIM_FAST ? 40 : (CLK_HZ / 100);         // 500,000 cycles = 10 ms
    localparam int POLL_CYCLES = SIM_FAST ? 200 : (CLK_HZ / 1000);       // 1.0 ms between polls

    // Synchronize MISO
    logic miso_s1, miso_s2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            miso_s1 <= 1'b1;
            miso_s2 <= 1'b1;
        end else begin
            miso_s1 <= mx_miso_sdo;
            miso_s2 <= miso_s1;
        end
    end

    // =========================================================================
    // Low-Level 16-bit SPI Mode 1 Engine
    // =========================================================================
    typedef enum logic [2:0] {
        SPI_IDLE,
        SPI_CS_SU,
        SPI_CLK_HI,
        SPI_CLK_LO,
        SPI_CS_HD,
        SPI_CS_HI
    } spi_st_t;

    spi_st_t     spi_st;
    logic [7:0]  div_cnt;
    logic [3:0]  bit_idx;
    logic [15:0] tx_shift;
    logic [15:0] rx_shift;
    logic [1:0]  active_drv;

    logic        spi_start;
    logic [1:0]  spi_drv_in;
    logic [15:0] spi_word_in;
    logic        spi_done;
    logic [10:0] spi_rdata;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_st      <= SPI_IDLE;
            div_cnt     <= 8'd0;
            bit_idx     <= 4'd0;
            tx_shift    <= 16'd0;
            rx_shift    <= 16'd0;
            active_drv  <= 2'd0;
            mx_sclk     <= 1'b0;
            mx_mosi_sdi <= 1'b0;
            m1_sscs     <= 1'b1;
            m2_sscs     <= 1'b1;
            m3_sscs     <= 1'b1;
            spi_done    <= 1'b0;
            spi_rdata   <= 11'd0;
        end else begin
            spi_done <= 1'b0;
            case (spi_st)
                SPI_IDLE: begin
                    mx_sclk <= 1'b0;
                    m1_sscs <= 1'b1;
                    m2_sscs <= 1'b1;
                    m3_sscs <= 1'b1;
                    if (spi_start) begin
                        active_drv  <= spi_drv_in;
                        tx_shift    <= spi_word_in;
                        rx_shift    <= 16'd0;
                        bit_idx     <= 4'd15;
                        div_cnt     <= HALF_DIV[7:0] - 8'd1;
                        m1_sscs     <= (spi_drv_in != 2'd0);
                        m2_sscs     <= (spi_drv_in != 2'd1);
                        m3_sscs     <= (spi_drv_in != 2'd2);
                        mx_mosi_sdi <= spi_word_in[15];
                        spi_st      <= SPI_CS_SU;
                    end
                end

                SPI_CS_SU: begin
                    if (div_cnt == 8'd0) begin
                        // Rising edge of SCLK: propagate SDI bit, DRV8304 shifts SDO
                        mx_sclk     <= 1'b1;
                        mx_mosi_sdi <= tx_shift[bit_idx];
                        div_cnt     <= HALF_DIV[7:0] - 8'd1;
                        spi_st      <= SPI_CLK_HI;
                    end else begin
                        div_cnt <= div_cnt - 8'd1;
                    end
                end

                SPI_CLK_HI: begin
                    if (div_cnt == 8'd0) begin
                        // Falling edge of SCLK: DRV8304 captures SDI, FPGA samples SDO
                        mx_sclk <= 1'b0;
                        rx_shift[bit_idx] <= miso_s2;
                        div_cnt <= HALF_DIV[7:0] - 8'd1;
                        spi_st  <= SPI_CLK_LO;
                    end else begin
                        div_cnt <= div_cnt - 8'd1;
                    end
                end

                SPI_CLK_LO: begin
                    if (div_cnt == 8'd0) begin
                        if (bit_idx == 4'd0) begin
                            div_cnt <= HALF_DIV[7:0] - 8'd1;
                            spi_st  <= SPI_CS_HD;
                        end else begin
                            bit_idx     <= bit_idx - 4'd1;
                            mx_sclk     <= 1'b1;
                            mx_mosi_sdi <= tx_shift[bit_idx - 4'd1];
                            div_cnt     <= HALF_DIV[7:0] - 8'd1;
                            spi_st      <= SPI_CLK_HI;
                        end
                    end else begin
                        div_cnt <= div_cnt - 8'd1;
                    end
                end

                SPI_CS_HD: begin
                    if (div_cnt == 8'd0) begin
                        m1_sscs <= 1'b1;
                        m2_sscs <= 1'b1;
                        m3_sscs <= 1'b1;
                        // Hold nSCS HIGH for >= 2*HALF_DIV (2.56 us >> 600 ns spec)
                        div_cnt <= (HALF_DIV[7:0] << 1) - 8'd1;
                        spi_st  <= SPI_CS_HI;
                    end else begin
                        div_cnt <= div_cnt - 8'd1;
                    end
                end

                SPI_CS_HI: begin
                    if (div_cnt == 8'd0) begin
                        spi_rdata <= rx_shift[10:0];
                        spi_done  <= 1'b1;
                        spi_st    <= SPI_IDLE;
                    end else begin
                        div_cnt <= div_cnt - 8'd1;
                    end
                end

                default: spi_st <= SPI_IDLE;
            endcase
        end
    end

    // =========================================================================
    // High-Level Sequencer: Wake -> Auto-Init -> On-Demand Cmd / Status Poll
    // =========================================================================
    typedef enum logic [2:0] {
        SEQ_SLEEP,
        SEQ_WAKE_WAIT,
        SEQ_INIT_SEND,
        SEQ_INIT_WAIT,
        SEQ_IDLE,
        SEQ_CMD_WAIT,
        SEQ_POLL_WAIT
    } seq_st_t;

    seq_st_t     seq_st;
    logic [19:0] timer_cnt;
    logic [1:0]  init_drv;
    logic [2:0]  init_step;
    logic [1:0]  poll_drv;
    logic [2:0]  poll_step; // 0:Reg0, 1:Reg1, 2:Reg2, 3:Reg5, 4:Reg6

    // Latched pending on-demand command
    logic        pend_cmd;
    logic [1:0]  pend_drv;
    logic        pend_rw;
    logic [3:0]  pend_addr;
    logic [10:0] pend_wdata;

    assign cmd_busy = pend_cmd || (seq_st == SEQ_CMD_WAIT);

    // Init register table (writes + readbacks per driver)
    function automatic logic [15:0] init_word(input logic [2:0] step);
        case (step)
            // 0: Write Reg 0x02 (Driver Ctrl): 6x PWM mode, CPUV & GDF enabled, CLR_FLT=1
            3'd0: init_word = {1'b0, 4'h2, 11'h001};
            // 1: Write Reg 0x05 (OCP Ctrl): DEAD_TIME=11b (400ns), OCP_MODE=01b (retry), VDS_LVL=101b (0.90V)
            3'd1: init_word = {1'b0, 4'h5, 11'h345};
            // 2: Write Reg 0x06 (CSA Ctrl): VREF_DIV=1 (VREF/2), CSA_GAIN=10b (20V/V), SEN_LVL=11b (1.0V)
            3'd2: init_word = {1'b0, 4'h6, 11'h283};
            // 3: Read Reg 0x00 (Fault Status 1)
            3'd3: init_word = {1'b1, 4'h0, 11'h000};
            // 4: Read Reg 0x01 (VGS Status 2)
            3'd4: init_word = {1'b1, 4'h1, 11'h000};
            // 5: Read Reg 0x05 (Verify OCP / DEAD_TIME)
            3'd5: init_word = {1'b1, 4'h5, 11'h000};
            // 6: Read Reg 0x06 (Verify CSA)
            default: init_word = {1'b1, 4'h6, 11'h000};
        endcase
    endfunction

    function automatic logic [3:0] poll_addr(input logic [2:0] step);
        case (step)
            3'd0: poll_addr = 4'h0;
            3'd1: poll_addr = 4'h1;
            3'd2: poll_addr = 4'h2;
            3'd3: poll_addr = 4'h5;
            default: poll_addr = 4'h6;
        endcase
    endfunction

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            seq_st      <= SEQ_SLEEP;
            mx_enable   <= 1'b0;
            drv_ready   <= 1'b0;
            init_done   <= 1'b0;
            timer_cnt   <= 20'd0;
            init_drv    <= 2'd0;
            init_step   <= 3'd0;
            poll_drv    <= 2'd0;
            poll_step   <= 3'd0;
            spi_start   <= 1'b0;
            spi_drv_in  <= 2'd0;
            spi_word_in <= 16'd0;
            pend_cmd    <= 1'b0;
            pend_drv    <= 2'd0;
            pend_rw     <= 1'b1;
            pend_addr   <= 4'd0;
            pend_wdata  <= 11'd0;
            cmd_done    <= 1'b0;
            cmd_rdata   <= 11'd0;
            m1_fault1   <= 11'd0; m1_vgs2 <= 11'd0; m1_drv_ctrl <= 11'd0; m1_ocp_ctrl <= 11'd0; m1_csa_ctrl <= 11'd0;
            m2_fault1   <= 11'd0; m2_vgs2 <= 11'd0; m2_drv_ctrl <= 11'd0; m2_ocp_ctrl <= 11'd0; m2_csa_ctrl <= 11'd0;
            m3_fault1   <= 11'd0; m3_vgs2 <= 11'd0; m3_drv_ctrl <= 11'd0; m3_ocp_ctrl <= 11'd0; m3_csa_ctrl <= 11'd0;
        end else begin
            spi_start <= 1'b0;
            cmd_done  <= 1'b0;

            // Capture incoming on-demand SPI command
            if (cmd_req && !pend_cmd && seq_st != SEQ_CMD_WAIT) begin
                pend_cmd   <= 1'b1;
                pend_drv   <= cmd_drv;
                pend_rw    <= cmd_rw;
                pend_addr  <= cmd_addr;
                pend_wdata <= cmd_wdata;
            end

            if (!mx_enable_req) begin
                mx_enable <= 1'b0;
                drv_ready <= 1'b0;
                init_done <= 1'b0;
                pend_cmd  <= 1'b0;
                seq_st    <= SEQ_SLEEP;
            end else begin
                case (seq_st)
                    SEQ_SLEEP: begin
                        mx_enable <= 1'b1;
                        timer_cnt <= WAKE_CYCLES[19:0];
                        seq_st    <= SEQ_WAKE_WAIT;
                    end

                    SEQ_WAKE_WAIT: begin
                        if (timer_cnt == 20'd0) begin
                            init_drv  <= 2'd0;
                            init_step <= 3'd0;
                            seq_st    <= SEQ_INIT_SEND;
                        end else begin
                            timer_cnt <= timer_cnt - 20'd1;
                        end
                    end

                    SEQ_INIT_SEND: begin
                        if (spi_st == SPI_IDLE) begin
                            spi_drv_in  <= init_drv;
                            spi_word_in <= init_word(init_step);
                            spi_start   <= 1'b1;
                            seq_st      <= SEQ_INIT_WAIT;
                        end
                    end

                    SEQ_INIT_WAIT: begin
                        if (spi_done) begin
                            // Store readback mirrors
                            if (init_step == 3'd3) begin
                                if (init_drv == 2'd0) m1_fault1 <= spi_rdata;
                                else if (init_drv == 2'd1) m2_fault1 <= spi_rdata;
                                else m3_fault1 <= spi_rdata;
                            end else if (init_step == 3'd4) begin
                                if (init_drv == 2'd0) m1_vgs2 <= spi_rdata;
                                else if (init_drv == 2'd1) m2_vgs2 <= spi_rdata;
                                else m3_vgs2 <= spi_rdata;
                            end else if (init_step == 3'd5) begin
                                if (init_drv == 2'd0) m1_ocp_ctrl <= spi_rdata;
                                else if (init_drv == 2'd1) m2_ocp_ctrl <= spi_rdata;
                                else m3_ocp_ctrl <= spi_rdata;
                            end else if (init_step == 3'd6) begin
                                if (init_drv == 2'd0) m1_csa_ctrl <= spi_rdata;
                                else if (init_drv == 2'd1) m2_csa_ctrl <= spi_rdata;
                                else m3_csa_ctrl <= spi_rdata;
                            end

                            if (init_step == 3'd6) begin
                                init_step <= 3'd0;
                                if (init_drv == 2'd2) begin
                                    drv_ready <= 1'b1;
                                    init_done <= 1'b1;
                                    timer_cnt <= POLL_CYCLES[19:0];
                                    seq_st    <= SEQ_IDLE;
                                end else begin
                                    init_drv <= init_drv + 2'd1;
                                    seq_st   <= SEQ_INIT_SEND;
                                end
                            end else begin
                                init_step <= init_step + 3'd1;
                                seq_st    <= SEQ_INIT_SEND;
                            end
                        end
                    end

                    SEQ_IDLE: begin
                        if (pend_cmd && spi_st == SPI_IDLE) begin
                            pend_cmd    <= 1'b0;
                            spi_drv_in  <= pend_drv;
                            spi_word_in <= {pend_rw, pend_addr, pend_wdata};
                            spi_start   <= 1'b1;
                            seq_st      <= SEQ_CMD_WAIT;
                        end else if (timer_cnt == 20'd0 && spi_st == SPI_IDLE) begin
                            spi_drv_in  <= poll_drv;
                            spi_word_in <= {1'b1, poll_addr(poll_step), 11'd0};
                            spi_start   <= 1'b1;
                            seq_st      <= SEQ_POLL_WAIT;
                        end else if (timer_cnt != 20'd0) begin
                            timer_cnt <= timer_cnt - 20'd1;
                        end
                    end

                    SEQ_CMD_WAIT: begin
                        if (spi_done) begin
                            cmd_rdata <= spi_rdata;
                            cmd_done  <= 1'b1;
                            seq_st    <= SEQ_IDLE;
                        end
                    end

                    SEQ_POLL_WAIT: begin
                        if (spi_done) begin
                            case (poll_step)
                                3'd0: begin
                                    if (poll_drv == 2'd0) m1_fault1 <= spi_rdata;
                                    else if (poll_drv == 2'd1) m2_fault1 <= spi_rdata;
                                    else m3_fault1 <= spi_rdata;
                                end
                                3'd1: begin
                                    if (poll_drv == 2'd0) m1_vgs2 <= spi_rdata;
                                    else if (poll_drv == 2'd1) m2_vgs2 <= spi_rdata;
                                    else m3_vgs2 <= spi_rdata;
                                end
                                3'd2: begin
                                    if (poll_drv == 2'd0) m1_drv_ctrl <= spi_rdata;
                                    else if (poll_drv == 2'd1) m2_drv_ctrl <= spi_rdata;
                                    else m3_drv_ctrl <= spi_rdata;
                                end
                                3'd3: begin
                                    if (poll_drv == 2'd0) m1_ocp_ctrl <= spi_rdata;
                                    else if (poll_drv == 2'd1) m2_ocp_ctrl <= spi_rdata;
                                    else m3_ocp_ctrl <= spi_rdata;
                                end
                                default: begin
                                    if (poll_drv == 2'd0) m1_csa_ctrl <= spi_rdata;
                                    else if (poll_drv == 2'd1) m2_csa_ctrl <= spi_rdata;
                                    else m3_csa_ctrl <= spi_rdata;
                                end
                            endcase

                            if (poll_step == 3'd4) begin
                                poll_step <= 3'd0;
                                poll_drv  <= (poll_drv == 2'd2) ? 2'd0 : (poll_drv + 2'd1);
                            end else begin
                                poll_step <= poll_step + 3'd1;
                            end
                            timer_cnt <= POLL_CYCLES[19:0];
                            seq_st    <= SEQ_IDLE;
                        end
                    end

                    default: seq_st <= SEQ_SLEEP;
                endcase
            end
        end
    end

endmodule
`default_nettype wire
