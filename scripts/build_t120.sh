#!/bin/bash
set -e
EFINITY_HOME="/home/olle/efinix2/efinity-2025.2.288.2.10-linux-x64/efinity/2025.2"
PROJECT_DIR="/home/olle/EcoFlexAI/fpga/T120F324"

source "$EFINITY_HOME/bin/setup.sh"
cd "$PROJECT_DIR"
"$EFINITY_HOME/bin/efx_run" EcoFlexAI_T120.xml --flow compile
echo "=== Build complete: $PROJECT_DIR/outflow/EcoFlexAI_T120.bit ==="
