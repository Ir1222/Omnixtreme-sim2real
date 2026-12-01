#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
test "$(uname -m)" = x86_64 || { echo 'Use docs/JETSON.md on aarch64'; exit 1; }
for tool in git cmake g++; do command -v "$tool" >/dev/null || { echo "Missing $tool; see README dependencies"; exit 1; }; done
python3 scripts/clone_locked.py
if [ ! -x .venv/bin/python ]; then python3 -m venv .venv; fi
.venv/bin/python -m pip install 'torch==2.7.1' --index-url https://download.pytorch.org/whl/cu126
.venv/bin/python -m pip install -r requirements-x86.txt
.venv/bin/python scripts/verify_assets.py --models-only
mkdir -p artifacts reports/raw
.venv/bin/python scripts/prepare.py
.venv/bin/python scripts/fetch_motion.py
.venv/bin/python scripts/import_motion.py artifacts/official_motion_download --quiet --set-default
.venv/bin/python scripts/prepare_sim.py
bash scripts/build.sh
echo 'Setup complete. No simulator or hardware was started. Run bash scripts/validate.sh next.'
