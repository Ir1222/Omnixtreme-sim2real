#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
if [ "${1:-}" != --arm ]; then
  echo 'No DDS initialized. Read docs/SIM2REAL.md; use --arm only with operator safety conditions satisfied.'
  .venv/bin/python scripts/preflight.py --config configs/sim2real.yaml
  exit 0
fi
test -t 0 || { echo 'Interactive operator TTY required'; exit 1; }
.venv/bin/python scripts/preflight.py --config configs/sim2real.yaml --hardware
exec build/omni_ctrl --config configs/sim2real.yaml --hardware-arm --duration 300 --trace reports/raw/manual_hardware.npz
