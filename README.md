# EcoFlexAI Robot

Open SystemVerilog FPGA & robotics platform for the **EcoFlexAI** multi-FPGA controller board (**Efinix Trion T120F324**, **Titanium Ti60F225**, and **Trion T20F169**).

> **Project Overview Presentation:** [EcoFlexAI_Ordning_ur_Oordning.pdf](EcoFlexAI_Ordning_ur_Oordning.pdf) *(Swedish PDF — "Order out of Chaos")*

---

## Project Overview

**EcoFlexAI** is a flexible, mobile, AI-driven **delta-arm robotics platform** designed to turn mixed, unstructured real-world material flows into clean, sorted, high-value outputs. The core idea is to act as a practical *"entropy lens"*: instead of hard-coding brittle automation for a single task, learned perception and control are retrainable across tasks and domains — from **selective agriculture** (e.g., gentle berry picking, including lifting occluding leaves) to **recycling**, **logistics**, and **manufacturing**.

### Key Architectural Concepts
- **Dual-Speed Intelligence:**
  - **Fast Reflex Loop (FPGA):** Deterministic, high-bandwidth local control combining close-range stereo/MIPI cameras, high-speed motor control, IMU (`ASM330LHH`), and angle/current sensors.
  - **Slow Global Loop (PC/GPU, ~1–10 Hz):** Scene understanding, planning, active learning, and pseudo-labeling via overview cameras and high-level models.
- **Modular Multi-FPGA Hardware:** Designed as a single panel split into four functional modules — isolating the high-power **18–36 V 3-phase motor stage** (`3× DRV8304S`, `3× MCP3208` 12-bit ADCs) from the three interchangeable Efinix FPGA logic/vision domains (**T120F324**, **Ti60F225**, **T20F169**), Ethernet PHYs, and up to 6 parallel Raspberry Pi (IMX219) MIPI CSI-2 cameras.
- **Layered FOC Motor Control Stack:** Hierarchical control from **20 kHz current loop (`Id/Iq`)** and **~5 kHz velocity loop** (gyro feedback) up to **200–500 Hz position loop** and **100–200 Hz vision/CNN updates**, with continuous fault/safety monitoring.
- **AI & Learning Strategy:** Two-stage **NNWSIM** (learned world simulator) + **NNSOLV** (Liquid Neural Network policy trained through the frozen simulator), bootstrapped with Behavior Cloning and DAgger corrections, and rolled out safely in shadow mode.
- **Compliant "Robot-in-a-Robot" Picking Head:** Spring-suspended end effector with passive compliance, eddy-current damping, electromagnetic micro-motion (voice-coil style), IMU, Hall sensors, and load cell.

<p align="center">
  <img src="Robot_frame.jpeg" alt="EcoFlexAI mobile frame and delta-arm prototype" width="44%" />
  &nbsp;&nbsp;
  <img src="Version_3_0_4_board.jpeg" alt="EcoFlexAI V3.0.4 multi-FPGA robotics PCB" width="52%" />
</p>
<p align="center">
  <em>Left: EcoFlexAI mobile frame with 3-axis delta arm prototype. &nbsp;|&nbsp; Right: EcoFlexAI V3.0.4 multi-FPGA PCB (T120F324, Ti60F225, T20F169 &amp; 3× DRV8304S motor stage).</em>
</p>

---

## Errata

### V3.0.4 / V3.1 — `+2.5VREF` Current-Sense Reference Bug (`U67` + `R205`)

On the V3.0.4/V3.1 board, the shared analog reference net **`+2.5VREF`** feeds all three **DRV8304SRHAR** gate drivers (`U34`, `U38`, `U42` pin 24 `VREF`) and all three **MCP3208** ADCs (`U66`, `U68`, `U69` pin 15 `VREF`) using an **LM4040-2.5** shunt reference (`U67`) biased through **`R205 = 470 Ω`** from `3.3 V`.

**Two issues prevent valid current-sense (`SOA/SOB/SOC`) readings:**
1. **Voltage below UVLO:** Per the DRV8304 datasheet (`SLVSE39B`), the internal current-sense amplifiers require `VREF = 3.3–5.0 V` and have a `VREFUV = 2.6 V` undervoltage threshold. At `2.50 V`, `U34`/`U38`/`U42` sit below `VREFUV` (observed live: `M1/M2` stuck at `~0.005–0.008 V`, `M3` briefly pulsing `0.68 V` then collapsing toward `0.06 V`).
2. **Insufficient bias current:** Three active DRV8304s draw roughly `3–6 mA` combined on `VREF`, while `R205 = 470 Ω` from `3.3 V` to `2.5 V` can only supply `(3.3 − 2.5) / 470 ≈ 1.7 mA` total.

**Recommended Fix (no op-amp buffer needed):**
- **Quick rework on V3.0.4:** Remove `U67` (`LM4040-2.5`) and replace `R205` (`470 Ω`) with **`0 Ω` or `10 Ω`** to `3.3 V` (using existing `C284 = 4.7 µF` for filtering). Both DRV8304 and MCP3208 accept `3.3 V` directly, and sharing the rail keeps zero-current readings ratiometric around mid-scale (`~2048` LSB).
- **Next PCB revision:** Replace `U67` + `R205` with a **3.0 V series reference** capable of higher load current, such as **`REF3030` (3.0 V, 25 mA, SOT-23-3)**.

### Bring-Up Notes (Handled in FPGA RTL / Constraints)
- **`MX-NFAULT` (`U100.T9` / `GPIOB_TXP19`):** Open-drain output from `U34/U38/U42` lacks an external PCB pull-up resistor; enabled internal `weak pullup` in `EcoFlexAI_T120.peri.xml`.
- **`MX-MISO-SDO` (`R308 = 4.7 kΩ`):** Shared open-drain SPI bus with 3× DRV8304, `U65` IMU, and headers has a slow RC rise time at 1.56 MHz. Running `MX_SCLK` at **`390 kHz` (`HALF_DIV = 64`)** gives clean, verified `0x345` (`OCP_CTRL`) and `0x283` (`CSA_CTRL`) readback on all three DRV8304s.

### V3.0.1 (`2026-01-01`) → V3.1 (`2026-02-01`) Hardware Errata & Bug Fixes
1. **Major LPDDR3 fix:** Replaced 3 shorted pins (`U11`, `R12`, `N12`) — moved from `GND` to `1.2VDDR` (`VDDQ`). Do not fit LPDDR3 on T120 (obsolete memory class).
2. **Power reset pull-up:** Added `10 kΩ` pull-up on power reset.
3. **Ethernet PHY magnetics center-tap:** Replaced `0 Ω` to `GND` with **`10 nF` to `GND`** on all 3 Ethernet PHY magnetics.
4. **Ti60 voltage domain mismatch:** Ti60 ball `R13` (`3.3 V` I/O) connects to `1.8 V` HyperRAM.
5. **T20F169 reset:** Added reset circuit for T20F169 `CRESET_N`.
6. **LM2596S bulk capacitance:** Added large bulk electrolytic capacitors to both low-frequency LM2596S switching regulators.
7. **6-layer PCB stackup / crosstalk:** Inner signal layers `L3` and `L4` have crosstalk and missing double-sided ground reference on impedance-matched tracks where they overlap. Add more GND vias when transitioning `L1 ↔ L3` or `L6 ↔ L4`, since the inner prepreg is thinner and couples strongest to the opposite inner signal layer rather than to `L2`/`L5` GND planes.
8. **RGMII DDIO mapping:** Use DDIO I/O mapping for all RGMII signals on the T120 and T20 Trion FPGAs.
9. **Ti60 `CAM5`:** Move `CAM5` to another I/O bank and fix the I2C connection bug.
10. **T120 `CAM3`:** Missing `I2C SCK` and `SDA` PCB traces to the T120 FPGA (`N11/P11`).
11. **Top-level swap bug:** Fixed swapped `XB8` and `XB9` nets in `top_level`.

---

## Architecture (T120F324)

The T120F324 design is implemented in **100% pure SystemVerilog** with **zero proprietary Efinix RISC-V IP required**:

- **100 Mbit/s Full-Duplex Ethernet + Hardware TCP/IP (`192.168.1.50:5000`) & UDP Video (`5002`)**
  - `phy_mdio_ctrl.sv` — Autonomous RTL8211F-CG hardware reset, PHY address scan (0–31), RGMII TX/RX internal delay config (page `0x0D08`), Green Ethernet disable (page `0x0A43`), 100BASE-TX Full Duplex auto-negotiation, and live BMSR/PHYSR link polling.
  - `eth_rgmii_100m.sv` — 100BASE-TX RGMII MAC with 100 MHz 4-phase quadrature TX (`10 ns` setup/hold around both edges of `F2_TXC`), `posedge` 25 MHz RX, automatic minimum-frame padding, and hardware IEEE 802.3 CRC32.
  - `net_tcp_ip_stack.sv` — Hardware ARP responder, ICMP Echo (Ping) responder, bidirectional TCP/IP server (port `5000`), and UDP video transmitter (port `5002`).
- **Dual Raspberry Pi Camera V2 (IMX219 on `CAM2`/`CAM3`) — 128×128 RAW8 Bayer @ 100 Hz**
  - `imx219_i2c_ctrl.sv` — Autonomous 100 kHz I2C initializer (2×2 analog binning over a centered 256×256 sensor ROI → crisp 128×128 RGGB Bayer @ 100 FPS). Sets `OPPXCK_DIV = 0x08` and `VTPXCK_DIV = 0x05` to match RAW8 output and eliminate the 64-pixel line-FIFO wrap glitch. Also supports live I2C register writes over TCP.
  - `mipi_cam_capture.sv` — 2-lane MIPI CSI-2 receiver into dual-clock Ping-Pong BRAM (tear-free 16 KB frame buffers) plus a built-in 100 Hz synthetic color Bayer test pattern mode.
  - `ecoflex_app.sv` — Framed bidirectional TCP telemetry, motor control bridge, and dual-camera 100 Hz UDP streamer with hardware 32-bit µs timestamps.
- **Safety-Hardened 3× 3-Phase FOC Motor Subsystem (`U34`, `U38`, `U42`)**
  - `foc_pwm_safe.sv` — Center-aligned **20.000 kHz** 6x PWM carrier (`50 MHz / (2 × 1250)`), hardware deadtime generator (default **`360 ns`**, hard-clamped minimum **`≥ 240 ns`**), combinatorial shoot-through interlock (`!(INH && INL)`), and immediate safe-off on reset, `!enable`, or `MX_NFAULT=0`.
  - `drv8304_spi_ctrl.sv` — SPI Mode 1 master (`390 kHz`) addressing `U34`, `U38`, `U42` (`OCP_CTRL = 0x345` → 400 ns internal deadtime, `CSA_CTRL = 0x283` → 20 V/V gain) while keeping shared IMU `GYRO_CS_1` HIGH.
  - `mcp3208_adc_ctrl.sv` — Parallel 12-bit SPI reader for `U66`, `U68`, `U69` capturing all 9 phase currents (`SOA/SOB/SOC`) at **20 kHz** synchronized to PWM bottom.
  - `foc_motor_subsystem.sv` & `fw/foc_motor_drv.{h,c}` — 32-bit memory-mapped register bus (`0x00..0x54`) + RISC-V C driver with Clarke/Park/PI/SVPWM primitives for the 20 kHz current loop.
- `uart_diag_tx.sv` — Optional 1 Hz ASCII status output at 115200 baud (`fpga_uart_tx`).

### Resource Usage (Efinix Trion T120F324-C3)
| Resource | Used | Available | Utilization |
| :--- | :---: | :---: | :---: |
| Logic Elements (LE) | 11,444 | 112,128 | **10.2%** |
| Memory Blocks (BRAM) | 144 | 1,056 | **13.6%** |
| Timing Slack (`pll_clk_100Mhz`) | +1.438 ns | — | **PASS** |

Nearly **90% of the T120F324 remains free** for local quantized neural network inference, hardware accelerators, and robotics control logic.

---

## Repository Structure

```text
EcoFlexAI_robot/
├── .gitignore                        # Excludes build artifacts & proprietary Efinix IP
├── README.md                         # This file
├── EcoFlexAI_Ordning_ur_Oordning.pdf # Project overview presentation (Swedish)
├── Robot_frame.jpeg                  # Mobile frame & delta-arm prototype photo
├── Version_3_0_4_board.jpeg          # V3.0.4 multi-FPGA PCB photo
├── EasyEDA/                          # EasyEDA Pro projects (V3.0.4, V3.1) & schematics PDF
├── docs/
│   └── EFINIX_IP_CONFIG.md           # Efinix PLL/MIPI & optional Sapphire RISC-V config guide
├── fpga/T120F324/
│   ├── EcoFlexAI_T120.xml            # Efinity 2025.2 project file
│   ├── EcoFlexAI_T120.peri.xml       # Pinout, PLL_BR0 & MIPI_RX0/RX1 periphery config
│   ├── const.sdc                     # Timing constraints
│   └── rtl/                          # Pure SystemVerilog RTL sources
├── fw/
│   ├── foc_motor_drv.h               # RISC-V C header & register map for FOC motor subsystem
│   └── foc_motor_drv.c               # RISC-V C driver (SPI, ADC, Clarke/Park/PI/SVPWM)
├── sim/
│   ├── tb_tcp_ip_stack.sv            # End-to-end TCP/IP + camera testbench
│   └── tb_foc_motor_subsystem.sv     # Deadtime, shoot-through, DRV8304 SPI & MCP3208 testbench
└── scripts/
    ├── build_t120.sh                 # Compile, P&R, and generate .bit / .hex
    ├── program_t120_sram.sh          # Volatile JTAG SRAM programming (~3–12 s)
    ├── flash_t120_spi.sh             # Persistent SPI Flash programming via JTAG bridge
    ├── easyeda_netlist.py            # EasyEDA .epro electrical netlist compressor & query CLI
    ├── verify_motor_pins.py          # 3-way independent schematic/PCB/copper pin verifier
    ├── test_foc_motors.py            # Live Ethernet TCP tester for DRV8304 & MCP3208
    └── ecoflex_viewer.py             # PC TCP/UDP telemetry & dual 128×128 RGB viewer
```

---

## Quick Start

### 1. Simulate (Icarus Verilog)
```bash
# FOC motor safety, deadtime, shoot-through, DRV8304 SPI & MCP3208 ADC
iverilog -g2012 -o /tmp/tb_foc_motor \
  fpga/T120F324/rtl/foc_pwm_safe.sv \
  fpga/T120F324/rtl/drv8304_spi_ctrl.sv \
  fpga/T120F324/rtl/mcp3208_adc_ctrl.sv \
  fpga/T120F324/rtl/foc_motor_subsystem.sv \
  sim/tb_foc_motor_subsystem.sv && vvp /tmp/tb_foc_motor

# TCP/IP + camera stack
iverilog -g2012 -o /tmp/tb_tcp_ip_stack \
  fpga/T120F324/rtl/phy_mdio_ctrl.sv \
  fpga/T120F324/rtl/imx219_i2c_ctrl.sv \
  fpga/T120F324/rtl/eth_rgmii_100m.sv \
  fpga/T120F324/rtl/net_tcp_ip_stack.sv \
  fpga/T120F324/rtl/mipi_cam_capture.sv \
  fpga/T120F324/rtl/ecoflex_app.sv \
  sim/tb_tcp_ip_stack.sv && vvp /tmp/tb_tcp_ip_stack
```

### 2. Build & Program T120 (Efinity 2025.2)
Update `EFINITY_HOME` in `scripts/*.sh` if Efinity is installed in a different path.
```bash
./scripts/build_t120.sh
./scripts/program_t120_sram.sh   # fast volatile load via JTAG
# or persist to SPI Flash:
./scripts/flash_t120_spi.sh
```

### 3. Verify Network, Cameras & Motor Drivers
```bash
ping -c 3 192.168.1.50
python3 scripts/ecoflex_viewer.py --cli --frames 100   # headless benchmark
python3 scripts/ecoflex_viewer.py                      # live dual-camera GUI
python3 scripts/test_foc_motors.py --enable --poll 3   # wake U34/U38/U42 (PWM=OFF)
python3 scripts/test_foc_motors.py --disable           # return to safe sleep mode
```

### TCP Protocol (`192.168.1.50:5000`)
Fixed 4-byte commands (`PC → FPGA`):
- `STAT` — Return 72-byte camera/Ethernet telemetry packet (header type `0x01`)
- `MSTA` — Return 56-byte FOC motor/DRV8304/MCP3208 telemetry packet (header type `0x02`)
- `MEN1` / `MEN0` — Wake DRV8304 drivers (PWM remains OFF) / emergency stop & sleep
- `MCLR` — Clear latched motor faults
- `S` + `cmd` + `hi` + `lo` — Raw 16-bit DRV8304 SPI transaction
- `VON!` / `VOFF` — Start / stop dual 128×128 RAW8 Bayer UDP video stream (port `5002`)
- `TPON` / `TPOF` — Enable / disable 100 Hz synthetic Bayer color test pattern
- `LED` + `mask` — Set debug LED control mask
- `C` / `D` + `reg_hi` + `reg_lo` + `val` — Live `CAM2` / `CAM3` IMX219 I2C register write

Packets (`FPGA → PC`) begin with an 8-byte little-endian header: `magic="EF"`, `type` (`0x01`/`0x02`), `flags`, `seq` (`u16`), `payload_len` (`u16`).

---

## Efinix Proprietary IP Notice

**No proprietary Efinix-copyrighted IP files** (such as `EfxSapphireSoc` / RISC-V core RTL or generated embedded software BSPs) are included in this repository.  
`.gitignore` blocks `**/ip/`, `**/embedded_sw/`, and `**/EfxSapphireSoc*`.

For exact configuration details of the Efinix periphery blocks (`PLL_BR0`, `MIPI_RX0`, `MIPI_RX1`) and how to recreate the optional legacy Sapphire RISC-V SoC (`RISC_mini`) using your own Efinix account, see **[docs/EFINIX_IP_CONFIG.md](docs/EFINIX_IP_CONFIG.md)**.
