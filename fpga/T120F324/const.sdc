# =============================================================================
# EcoFlexAI T120F324 Timing Constraints
# =============================================================================

# Primary 50 MHz system clock (oscillator)
create_clock -name T120_GCLK -period 20.0 [get_ports {T120_GCLK}]

# Internal PLL clocks (MIPI RX pixel clock = 50 MHz, cal clock = 100 MHz)
create_clock -name pll_clk_50Mhz  -period 20.0 [get_ports {pll_clk_50Mhz}]
create_clock -name pll_clk_100Mhz -period 10.0 [get_ports {pll_clk_100Mhz}]
create_clock -name pll_clk_80Mhz  -period 12.5 [get_ports {pll_clk_80Mhz}]

# PHY RGMII RX clock (25 MHz in 100M mode; constrain at 40 ns / 25 MHz, or 10 ns for margin)
create_clock -name F2_RXC -period 20.0 [get_ports {F2_RXC}]

# Asynchronous clock domains (handled by CDC synchronizers and dual-clock BRAMs)
set_clock_groups -asynchronous \
    -group [get_clocks {T120_GCLK}] \
    -group [get_clocks {pll_clk_50Mhz}] \
    -group [get_clocks {pll_clk_100Mhz}] \
    -group [get_clocks {pll_clk_80Mhz}] \
    -group [get_clocks {F2_RXC}]

# Async I/O false paths
set_false_path -from [get_ports {F2_MDIO_IN}]
set_false_path -from [get_ports {F2_INTB}]
set_false_path -from [get_ports {CAM2_SDA_IN}]
