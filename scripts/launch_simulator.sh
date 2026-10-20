#!/bin/bash
# ==============================================================================
# Collarms Virtual Arduino Simulator Launcher
# ==============================================================================
# Launches scripts/arduino_simulator.py to create virtual /tmp/ttyACM0 and /tmp/ttyACM1.
# Run this script before starting Collarms in hardware serial mode without physical Arduinos.
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SCRIPT_DIR")"

echo "============================================================"
echo " Starting Collarms Virtual Arduino Simulator..."
echo "============================================================"

cd "$REPO_ROOT"
exec python3 scripts/arduino_simulator.py "$@"
