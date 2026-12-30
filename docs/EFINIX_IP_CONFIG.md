# Efinix IP & Periphery Configuration Guide

This repository intentionally **does not include any proprietary Efinix-copyrighted IP files** (e.g., `EfxSapphireSoc`, generated RISC-V RTL, or Efinix embedded software BSPs).  
All hardware functionality in `fpga/T120F324/rtl/` is implemented in pure SystemVerilog.

If you need to recreate the periphery blocks or the optional legacy Sapphire RISC-V soft core using your own **Efinix account** and **Efinity 2025.2**, use the settings below.

---

## 1. Required Device Periphery Blocks (Configured in `EcoFlexAI_T120.peri.xml`)

These are standard Trion T120F324 hard periphery definitions (no generated IP files required):

### `pll_inst1` (`PLL_BR0`)
- **Reference Clock:** `T120_GCLK` (`50.0000 MHz`, `GPIOL_66`, `conn_type="gclk"`)
- **Mode:** `internal` feedback, `core` ref clock mode
- **Divider settings:** `multiplier=32`, `pre_divider=1`, `post_divider=2` (VCO = 800 MHz)
- **Output Clocks (`conn_type="gclk"`):**
  - `clk0` (`pll_clk_50Mhz`): `out_divider=16` → **50 MHz** (MIPI RX pixel clock)
  - `clk1` (`pll_clk_100Mhz`): `out_divider=8` → **100 MHz** (MIPI calibration clock + RGMII 4-phase quadrature TX clock)
  - `clk2` (`pll_clk_80Mhz`): `out_divider=10` → **80 MHz** (spare)
- **Locked output:** `pll_inst1_LOCKED`

### `mipi_rx_inst1` (`MIPI_RX0`)
- **Operation type:** `rx`
- **Status enabled:** `true`
- **D-PHY calibration clock:** `pll_clk_100Mhz` (`100.0 MHz`)
- **Pixel clock:** `pll_clk_50Mhz` (`50.0 MHz`)
- **Lane mapping:**
  - `lane_id=0` → `logical_lane_id=0`, `is_pn_swap=false`
  - `lane_id=1` → `logical_lane_id=1`, `is_pn_swap=false`
  - `lane_id=2` → `logical_lane_id=4`, `is_pn_swap=false`
  - `lane_id=3` → `logical_lane_id=2`, `is_pn_swap=false`
  - `lane_id=4` → `logical_lane_id=3`, `is_pn_swap=false`
- **RX Timing:** `t_clk_settle=9`, `t_hs_settle=8`
- **Runtime control from RTL:** 2 lanes (`LANES=2'b01`), VC0 enabled (`VC_ENA=4'b0001`).

### Key Ethernet & Camera I/O Pin Mapping (`T120F324`)
| Signal | Resource | Direction | Notes |
| :--- | :--- | :--- | :--- |
| `T120_GCLK` | `GPIOL_66` | input (`gclk`) | 50 MHz oscillator |
| `F2_RSTB` | `GPIOB_TXP00` | output | RTL8211F reset (active low) |
| `F2_MDC` | `GPIOB_TXN01` | output | MDIO clock |
| `F2_MDIO` | `GPIOB_TXN05` | inout | MDIO data (weak pullup) |
| `F2_INTB` | `GPIOB_TXP02` | input | PHY interrupt (weak pullup) |
| `F2_RXC` | `GPIOR_178` | input (`gclk`) | RGMII RX clock (25 MHz @ 100M) |
| `F2_RXCTL` | `GPIOB_TXP08` | input | RGMII RX control |
| `F2_RXD[3:0]` | `GPIOB_TXN07`, `TXN06`, `TXP06`, `TXN08` | input | RGMII RX data |
| `F2_TXC` | `GPIOB_TXP07` | output (reg on `pll_clk_100Mhz`) | RGMII TX clock |
| `F2_TXCTL` | `GPIOB_TXN04` | output (reg on `pll_clk_100Mhz`) | RGMII TX control |
| `F2_TXD[3:0]` | `GPIOB_TXP05`, `TXP03`, `TXN03`, `TXP04` | output (reg on `pll_clk_100Mhz`) | RGMII TX data |
| `CAM2_EN` | `GPIOT_RXP15` | output | IMX219 power/XCLR (active low MOSFET) |
| `CAM2_SCL` | `GPIOB_TXN09` | output | IMX219 I2C SCL (push-pull) |
| `CAM2_SDA` | `GPIOB_TXP09` | inout | IMX219 I2C SDA (open-drain) |
| `CAM3_SCL` | `GPIOB_TXP13` | output | Status LED (heartbeat ~1.5 Hz) |
| `CAM3_SDA` | `GPIOB_TXN13` | inout | Status LED (`phy_link_up`) |
| `CAM3_EN` | `GPIOT_RXN29` | output | Status LED (`tcp_connected`) |
| `fpga_uart_tx` | `GPIOB_TXN14` | output | Optional 1 Hz diagnostic UART (115200) |

---

## 2. Optional Legacy RISC-V Processor (`EfxSapphireSoc` / `RISC_mini`)

The current `EcoFlexAI_T120` design **does not instantiate** a RISC-V soft core.  
If you want to recreate the earlier RISC-V SoC setup from your own Efinix account in **Efinity IP Manager**:

1. Open **Efinity IP Manager** → select **Sapphire SoC (`EfxSapphireSoc`)**.
2. Set instance name to `RISC_mini` and output directory to `ip/RISC_mini/` (ignored by `.gitignore`).
3. Configure the core:
   - **Device:** Trion `T120F324` (`C3`)
   - **System clock (`io_systemClk`):** `50 MHz` (from `T120_GCLK`)
   - **On-chip RAM:** `128 KB` (or `256 KB` if available BRAM permits)
   - **JTAG debug:** Enabled (connected to `jtag_inst1` soft JTAG TAP in Interface Designer)
   - **Peripherals:**
     - `APB3 Slave 0` (`0xF8100000`, 64 KB) for external custom peripherals (UART, MDIO, Ethernet MAC, SPI Flash, etc.)
     - `UART 0` (115200 baud)
     - `I2C 0` (100 kHz, connected to `CAM2_SCL` / `CAM2_SDA`)
     - `GPIO 0` (4-bit, bit 0 used for LED blink)
4. Generate the IP and keep `ip/RISC_mini/` and `embedded_sw/` untracked (already excluded in `.gitignore`).
5. **Recommended:** Note that Efinix IP Manager generates proprietary Verilog files with Efinix copyright headers — never commit those generated files to a public repository.
