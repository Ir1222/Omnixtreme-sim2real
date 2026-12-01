#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
PYTHON="${PYTHON:-$PWD/.venv/bin/python}"
ORT_LIBRARY="${ORT_LIBRARY:-$($PYTHON -c 'import onnxruntime,pathlib; print(next((pathlib.Path(onnxruntime.__file__).parent/"capi").glob("libonnxruntime.so.*")))')}"
MUJOCO_DIR="${MUJOCO_DIR:-$($PYTHON -c 'import mujoco,pathlib; print(pathlib.Path(mujoco.__file__).parent)')}"
OMNI_PY_PREFIX="$($PYTHON -c 'import sys;print(sys.base_prefix)')"
cmake -S . -B build -Uyaml-cpp_DIR -Ufmt_DIR -DCMAKE_IGNORE_PREFIX_PATH="$OMNI_PY_PREFIX" -DCMAKE_BUILD_TYPE=Release -DORT_LIBRARY="$ORT_LIBRARY" -DMUJOCO_DIR="$MUJOCO_DIR" "$@"
cmake --build build -j "${BUILD_JOBS:-4}"
