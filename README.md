# EcoFlexAI Robot

Open SystemVerilog FPGA platform for the **EcoFlexAI** multi-FPGA robotics board (**Efinix Trion T120F324**, **Ti60**, and **T20**).

> **Project Overview Document:** [EcoFlexAI_Ordning_ur_Oordning.pdf](EcoFlexAI_Ordning_ur_Oordning.pdf) *(Swedish PDF overview — "Order out of Chaos")*

---

## Architecture (T120F324)

The T120F324 design is implemented in **100% pure SystemVerilog** with **zero proprietary Efinix RISC-V IP required**:

- **100 Mbit/s Full-Duplex Ethernet + Hardware TCP/IP (`192.168.1.50:5000`)**
  - `phy_mdio_ctrl.sv` — Autonomous RTL8211F-CG hardware reset, PHY address scan (0–31), RGMII TX/RX internal delay config (page `0x0D08`), Green Ethernet disable (page `0x0A43`), 100BASE-TX Full Duplex auto-negotiation, and live BMSR/PHYSR link polling.
  - `eth_rgmii_100m.sv` — 100BASE-TX RGMII MAC with 100 MHz 4-phase quadrature TX (`10 ns` setup/hold around both edges of `F2_TXC`), `posedge` 25 MHz RX, automatic minimum-frame padding, and hardware IEEE 802.3 CRC32.
  - `net_tcp_ip_stack.sv` — Hardware ARP responder, ICMP Echo (Ping) responder, and bidirectional TCP/IP server (sliding-window TX ring buffer + retransmission).
- **Raspberry Pi Camera V2 (IMX219 on CAM2) — 128×128 RAW8 Bayer @ 100 Hz**
  - `imx219_i2c_ctrl.sv` — Autonomous 100 kHz I2C initializer (2×2 analog binning over a centered 256×256 sensor ROI → crisp 128×128 RGGB Bayer @ 100 FPS). Sets `OPPXCK_DIV = 0x08` and `VTPXCK_DIV = 0x05` to match RAW8 output and eliminate the 64-pixel line-FIFO wrap glitch. Also supports live I2C register writes over TCP.
  - `mipi_cam_capture.sv` — 2-lane MIPI CSI-2 receiver into dual-clock Ping-Pong BRAM (tear-free 16 KB frame buffers) plus a built-in 100 Hz synthetic color Bayer test pattern mode.
  - `ecoflex_app.sv` — Framed bidirectional TCP telemetry & 128×128 video streaming engine.
  - `uart_diag_tx.sv` — Optional 1 Hz ASCII status output at 115200 baud (`fpga_uart_tx`).

### Resource Usage (Efinix Trion T120F324-C3)
| Resource | Used | Available | Utilization |
| :--- | :---: | :---: | :---: |
| Logic Elements (LE) | 8,743 | 112,128 | **7.8%** |
| Memory Blocks (BRAM) | 80 | 1,056 | **7.6%** |
| Multipliers / DSP | 0 | — | **~0%** |

Over **92% of the T120F324 remains free** for local quantized neural network inference, hardware microsecond timestamping, and robotics control logic.

---

## Repository Structure

```text
EcoFlexAI_robot/
├── .gitignore                        # Excludes build artifacts & proprietary Efinix IP
├── README.md                         # This file
├── EcoFlexAI_Ordning_ur_Oordning.pdf # Project overview document
├── docs/
│   └── EFINIX_IP_CONFIG.md           # Efinix PLL/MIPI & optional Sapphire RISC-V config guide
├── fpga/T120F324/
│   ├── EcoFlexAI_T120.xml            # Efinity 2025.2 project file
│   ├── EcoFlexAI_T120.peri.xml       # Pinout, PLL_BR0 & MIPI_RX0 periphery config
│   ├── const.sdc                     # Timing constraints
│   └── rtl/                          # Pure SystemVerilog RTL sources
├── sim/
│   └── tb_tcp_ip_stack.sv            # End-to-end Icarus Verilog testbench
└── scripts/
    ├── build_t120.sh                 # Compile, P&R, and generate .bit / .hex
    ├── program_t120_sram.sh          # Volatile JTAG SRAM programming (~3–12 s)
    ├── flash_t120_spi.sh             # Persistent SPI Flash programming via JTAG bridge
    └── ecoflex_viewer.py             # PC TCP/IP telemetry & 128×128 RGB viewer (CLI / PyQt5 / Matplotlib)
```

---

## Quick Start

### 1. Simulate (Icarus Verilog)
```bash
iverilog -g2012 -o sim/tb_tcp_ip_stack.vvp \
  fpga/T120F324/rtl/phy_mdio_ctrl.sv \
  fpga/T120F324/rtl/imx219_i2c_ctrl.sv \
  fpga/T120F324/rtl/eth_rgmii_100m.sv \
  fpga/T120F324/rtl/net_tcp_ip_stack.sv \
  fpga/T120F324/rtl/mipi_cam_capture.sv \
  fpga/T120F324/rtl/ecoflex_app.sv \
  sim/tb_tcp_ip_stack.sv && vvp sim/tb_tcp_ip_stack.vvp
```

### 2. Build & Program T120 (Efinity 2025.2)
Update `EFINITY_HOME` in `scripts/*.sh` if Efinity is installed in a different path.
```bash
./scripts/build_t120.sh
./scripts/program_t120_sram.sh   # fast volatile load via JTAG
# or persist to SPI Flash:
./scripts/flash_t120_spi.sh
```

### 3. Verify Network & Live 128×128 Color Video
```bash
ping -c 3 192.168.1.50
python3 scripts/ecoflex_viewer.py --cli --frames 100   # headless benchmark
python3 scripts/ecoflex_viewer.py                      # live GUI viewer
```

### TCP Protocol (`192.168.1.50:5000`)
Fixed 4-byte commands (`PC → FPGA`):
- `STAT` — Return 48-byte telemetry packet (header type `0x01`)
- `VON!` / `VOFF` — Start / stop 128×128 RAW8 Bayer video stream (header type `0x02`)
- `TPON` / `TPOF` — Enable / disable 100 Hz synthetic Bayer color test pattern
- `LED` + `mask` — Set debug LED control mask
- `C` + `reg_hi` + `reg_lo` + `val` — Live IMX219 I2C register write

Packets (`FPGA → PC`) begin with an 8-byte little-endian header: `magic="EF"`, `type` (`0x01`/`0x02`), `flags`, `seq` (`u16`), `payload_len` (`u16`).

---

## Efinix Proprietary IP Notice

**No proprietary Efinix-copyrighted IP files** (such as `EfxSapphireSoc` / RISC-V core RTL or generated embedded software BSPs) are included in this repository.  
`.gitignore` blocks `**/ip/`, `**/embedded_sw/`, and `**/EfxSapphireSoc*`.

For exact configuration details of the Efinix periphery blocks (`PLL_BR0`, `MIPI_RX0`) and how to recreate the optional legacy Sapphire RISC-V SoC (`RISC_mini`) using your own Efinix account, see **[docs/EFINIX_IP_CONFIG.md](docs/EFINIX_IP_CONFIG.md)**.
