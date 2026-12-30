#!/bin/bash
# Fast JTAG SRAM programming (~3 seconds, volatile until power cycle)
set -e
EFINITY_HOME="/home/olle/efinix2/efinity-2025.2.288.2.10-linux-x64/efinity/2025.2"
BIT="/home/olle/EcoFlexAI/fpga/T120F324/outflow/EcoFlexAI_T120.bit"

killall openocd 2>/dev/null || true
source "$EFINITY_HOME/bin/setup.sh"
"$EFINITY_HOME/pgm/bin/ftdi_pgm.sh" -m jtag "$BIT"
echo "=== T120 SRAM programmed! Ping 192.168.1.50 or connect TCP port 5000 ==="
