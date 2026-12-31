// =============================================================================
// mcp3208_adc_ctrl.sv : 3x Parallel MCP3208T-CI/SL 12-bit SPI ADC Controller
// =============================================================================
// Hardware mapping on EcoFlexAI T120F324 (verified 3-way against EasyEDA PCB):
//   - Shared ADC_CLK (G16) & ADC_SHDN (H16, CS#/SHDN active LOW!)
//   - Parallel DIN/DOUT to U66 (ADC1/M1), U68 (ADC2/M2), U69 (ADC3/M3)
//   - VREF = +2.5VREF (LM4040EEM3-2.5) shared with DRV8304 VREF
//   - Channels:
//       CH0 = M<n>-SOA, CH1 = M<n>-SOB, CH2 = M<n>-SOC (20 kHz every PWM cycle!)
//       CH3..CH7 = DC motor currents, AIN0..3, H13 aux (4 kHz round-robin!)
//
// SPI Timing (MCP3208 datasheet DS21298E Fig 5-1, Mode 0,0):
//   - CLK idles LOW; DIN shifted out on falling edge, sampled by ADC on rising
//   - DOUT shifted out by ADC on falling edge, sampled by FPGA on rising edge
//   - HALF_DIV = 14 @ 50 MHz -> f_CLK = 1.786 MHz (tCLK = 560 ns, VDD=3.3V)
//   - 19 clocks/conversion (5 cmd + 1 sample + 1 null + 12 data) + 1 CS-high clk
//     = 20 * 560 ns = 11.2 us -> 4 conversions = 44.8 us < 50.0 us (20 kHz)!
// =============================================================================
`timescale 1ns / 1ps
`default_nettype none

module mcp3208_adc_ctrl #(
    parameter int HALF_DIV = 14   // 50 MHz / 28 = 1.786 MHz ADC_CLK
) (
    input  wire        clk,
    input  wire        rst_n,

    // 20 kHz Trigger (from foc_pwm_safe pwm_zero_pulse, center of LS-ON window)
    input  wire        trig_20khz,

    // Physical Pins to U66 (ADC1), U68 (ADC2), U69 (ADC3)
    output logic       adc_clk,
    output logic       adc_shdn_n, // CS#/SHDN (active LOW)
    output logic       adc1_din,
    input  wire        adc1_dout,
    output logic       adc2_din,
    input  wire        adc2_dout,
    output logic       adc3_din,
    input  wire        adc3_dout,

    // 12-bit Fresh Phase Current Outputs (updated @ 20 kHz)
    output logic [11:0] m1_soa, m1_sob, m1_soc,
    output logic [11:0] m2_soa, m2_sob, m2_soc,
    output logic [11:0] m3_soa, m3_sob, m3_soc,

    // Auxiliary Channels (CH3..CH7, updated @ 4 kHz)
    output logic [11:0] adc1_aux [0:4], // CH3..CH7 of U66
    output logic [11:0] adc2_aux [0:4], // CH3..CH7 of U68
    output logic [11:0] adc3_aux [0:4], // CH3..CH7 of U69

    // 1-cycle Pulse when CH0..CH2 (SOA/SOB/SOC) are all freshly sampled (20 kHz FOC IRQ!)
    output logic        foc_sample_done,
    output logic [31:0] sample_cnt
);

    // Synchronize DOUTs (1-stage is fine at 1.78 MHz, 2-stage adds only 40 ns << 280 ns half-period)
    logic d1_s1, d2_s1, d3_s1;
    logic d1_s2, d2_s2, d3_s2;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            d1_s1 <= 1'b0; d2_s1 <= 1'b0; d3_s1 <= 1'b0;
            d1_s2 <= 1'b0; d2_s2 <= 1'b0; d3_s2 <= 1'b0;
        end else begin
            d1_s1 <= adc1_dout; d1_s2 <= d1_s1;
            d2_s1 <= adc2_dout; d2_s2 <= d2_s1;
            d3_s1 <= adc3_dout; d3_s2 <= d3_s1;
        end
    end

    typedef enum logic [2:0] {
        ST_IDLE,
        ST_CS_SU,
        ST_CLK_LO,
        ST_CLK_HI,
        ST_CS_HI
    } adc_st_t;

    adc_st_t     st;
    logic [5:0]  div_cnt;
    logic [4:0]  clk_num;     // 0..18 (19 clocks total)
    logic [1:0]  slot_idx;    // 0=CH0, 1=CH1, 2=CH2, 3=aux_ch
    logic [2:0]  aux_ch;      // 3..7 round-robin
    logic [2:0]  cur_ch;
    logic [4:0]  cmd_bits;    // {1'b1, 1'b1, D2, D1, D0}
    logic [11:0] rx1, rx2, rx3;

    always_comb begin
        case (slot_idx)
            2'd0: cur_ch = 3'd0;
            2'd1: cur_ch = 3'd1;
            2'd2: cur_ch = 3'd2;
            default: cur_ch = aux_ch;
        endcase
    end

    integer i;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st              <= ST_IDLE;
            div_cnt         <= 6'd0;
            clk_num         <= 5'd0;
            slot_idx        <= 2'd0;
            aux_ch          <= 3'd3;
            cmd_bits        <= 5'd0;
            rx1             <= 12'd0;
            rx2             <= 12'd0;
            rx3             <= 12'd0;
            adc_clk         <= 1'b0;
            adc_shdn_n      <= 1'b1;
            adc1_din        <= 1'b0;
            adc2_din        <= 1'b0;
            adc3_din        <= 1'b0;
            m1_soa          <= 12'd2048; m1_sob <= 12'd2048; m1_soc <= 12'd2048;
            m2_soa          <= 12'd2048; m2_sob <= 12'd2048; m2_soc <= 12'd2048;
            m3_soa          <= 12'd2048; m3_sob <= 12'd2048; m3_soc <= 12'd2048;
            for (i = 0; i < 5; i = i + 1) begin
                adc1_aux[i] <= 12'd0;
                adc2_aux[i] <= 12'd0;
                adc3_aux[i] <= 12'd0;
            end
            foc_sample_done <= 1'b0;
            sample_cnt      <= 32'd0;
        end else begin
            foc_sample_done <= 1'b0;

            case (st)
                ST_IDLE: begin
                    adc_clk    <= 1'b0;
                    adc_shdn_n <= 1'b1;
                    if (trig_20khz) begin
                        slot_idx   <= 2'd0;
                        cmd_bits   <= {1'b1, 1'b1, 3'd0}; // Start=1, SGL=1, CH0
                        adc1_din   <= 1'b1;
                        adc2_din   <= 1'b1;
                        adc3_din   <= 1'b1;
                        adc_shdn_n <= 1'b0;
                        clk_num    <= 5'd0;
                        rx1        <= 12'd0;
                        rx2        <= 12'd0;
                        rx3        <= 12'd0;
                        div_cnt    <= HALF_DIV[5:0] - 6'd1;
                        st         <= ST_CS_SU;
                    end
                end

                ST_CS_SU: begin
                    if (div_cnt == 6'd0) begin
                        // Rising edge of clock 0: MCP3208 latches Start bit
                        adc_clk <= 1'b1;
                        div_cnt <= HALF_DIV[5:0] - 6'd1;
                        st      <= ST_CLK_HI;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_CLK_HI: begin
                    if (div_cnt == 6'd0) begin
                        // Sample DOUT just before falling edge (data settled for ~280 ns)
                        // clk_num 0..4 = 5 cmd bits; 5 = sample; 6 = null bit; 7..18 = B11..B0
                        if (clk_num >= 5'd7 && clk_num <= 5'd18) begin
                            rx1 <= {rx1[10:0], d1_s2};
                            rx2 <= {rx2[10:0], d2_s2};
                            rx3 <= {rx3[10:0], d3_s2};
                        end

                        adc_clk <= 1'b0;
                        if (clk_num == 5'd18) begin
                            // All 12 bits captured; pull CS high
                            adc_shdn_n <= 1'b1;
                            div_cnt    <= (HALF_DIV[5:0] << 1) - 6'd1;
                            st         <= ST_CS_HI;
                        end else begin
                            clk_num <= clk_num + 5'd1;
                            // Drive next DIN bit on falling edge
                            if (clk_num < 5'd4) begin
                                logic next_bit;
                                next_bit = cmd_bits[3 - clk_num[1:0]];
                                adc1_din <= next_bit;
                                adc2_din <= next_bit;
                                adc3_din <= next_bit;
                            end else begin
                                adc1_din <= 1'b0;
                                adc2_din <= 1'b0;
                                adc3_din <= 1'b0;
                            end
                            div_cnt <= HALF_DIV[5:0] - 6'd1;
                            st      <= ST_CLK_LO;
                        end
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_CLK_LO: begin
                    if (div_cnt == 6'd0) begin
                        adc_clk <= 1'b1;
                        div_cnt <= HALF_DIV[5:0] - 6'd1;
                        st      <= ST_CLK_HI;
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                ST_CS_HI: begin
                    if (div_cnt == 6'd0) begin
                        // Commit converted 12-bit values
                        case (slot_idx)
                            2'd0: begin
                                m1_soa <= rx1; m2_soa <= rx2; m3_soa <= rx3;
                            end
                            2'd1: begin
                                m1_sob <= rx1; m2_sob <= rx2; m3_sob <= rx3;
                            end
                            2'd2: begin
                                m1_soc <= rx1; m2_soc <= rx2; m3_soc <= rx3;
                                foc_sample_done <= 1'b1;
                                sample_cnt      <= sample_cnt + 32'd1;
                            end
                            default: begin
                                adc1_aux[aux_ch - 3'd3] <= rx1;
                                adc2_aux[aux_ch - 3'd3] <= rx2;
                                adc3_aux[aux_ch - 3'd3] <= rx3;
                                aux_ch <= (aux_ch == 3'd7) ? 3'd3 : (aux_ch + 3'd1);
                            end
                        endcase

                        if (slot_idx == 2'd3) begin
                            st <= ST_IDLE;
                        end else begin
                            logic [2:0] next_ch;
                            slot_idx   <= slot_idx + 2'd1;
                            next_ch    = (slot_idx == 2'd0) ? 3'd1 :
                                         (slot_idx == 2'd1) ? 3'd2 : aux_ch;
                            cmd_bits   <= {1'b1, 1'b1, next_ch};
                            adc1_din   <= 1'b1;
                            adc2_din   <= 1'b1;
                            adc3_din   <= 1'b1;
                            adc_shdn_n <= 1'b0;
                            clk_num    <= 5'd0;
                            rx1        <= 12'd0;
                            rx2        <= 12'd0;
                            rx3        <= 12'd0;
                            div_cnt    <= HALF_DIV[5:0] - 6'd1;
                            st         <= ST_CS_SU;
                        end
                    end else begin
                        div_cnt <= div_cnt - 6'd1;
                    end
                end

                default: st <= ST_IDLE;
            endcase
        end
    end

endmodule
`default_nettype wire
