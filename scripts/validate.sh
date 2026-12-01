#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
source scripts/env.sh
.venv/bin/python scripts/verify_assets.py
.venv/bin/python scripts/parity.py --provider cpu
.venv/bin/python scripts/parity.py --provider cuda
.venv/bin/python scripts/extended_parity.py
.venv/bin/python scripts/run_sim2sim.py --model official
.venv/bin/python scripts/run_sim2sim.py --model unitree
.venv/bin/python scripts/official_headless.py --model official
.venv/bin/python scripts/official_headless.py --model unitree
.venv/bin/python scripts/prepare_hold_benchmark.py
.venv/bin/python scripts/run_sim2sim.py --model unitree --config configs/benchmark_hold.yaml --name benchmark_sim2sim_unitree
.venv/bin/python -m pytest tests -q | tee reports/pytest.log
ctest --test-dir build --output-on-failure | tee reports/ctest.log
.venv/bin/python scripts/fault_tests.py
.venv/bin/python scripts/report.py
