#!/bin/bash
# Persistent SPI Flash programming via Trion T120 JTAG-to-SPI Bridge
set -e
EFINITY_HOME="/home/olle/efinix2/efinity-2025.2.288.2.10-linux-x64/efinity/2025.2"
FLI_BIT="$EFINITY_HOME/pgm/fli/trion/u00220A79_t120.bit"
HEX="/home/olle/EcoFlexAI/fpga/T120F324/outflow/EcoFlexAI_T120.hex"

killall openocd 2>/dev/null || true
source "$EFINITY_HOME/bin/setup.sh"

echo "[1/2] Loading T120 JTAG-to-SPI Bridge..."
"$EFINITY_HOME/pgm/bin/ftdi_pgm.sh" -m jtag "$FLI_BIT"

echo "[2/2] Flashing $HEX to external SPI Flash..."
"$EFINITY_HOME/pgm/bin/ftdi_pgm.sh" -m jtag_bridge \
  --jtag_bridge_mode all \
  --verify_method onchipx2 \
  "$HEX"

echo "=== SPI Flash complete! Power-cycle board to boot from Flash ==="
