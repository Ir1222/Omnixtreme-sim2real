#!/usr/bin/env bash
# Source this from a launcher to expose the exact venv's CUDA runtime libraries.
OMNI_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PYTHONPATH="$OMNI_ROOT/scripts:$OMNI_ROOT/vendor/OmniXtreme${PYTHONPATH:+:$PYTHONPATH}"
OMNI_CUDA_LIBS="$($OMNI_ROOT/.venv/bin/python - <<'PY'
import site,pathlib
# Initialize NumPy before Torch when a parent Conda process set MKL threading.
import numpy
import torch
paths=[str(pathlib.Path(torch.__file__).parent/'lib')]
for base in site.getsitepackages():
 paths += [str(p) for p in pathlib.Path(base).glob('nvidia/*/lib')]
print(':'.join(paths))
PY
)"
export LD_LIBRARY_PATH="$OMNI_CUDA_LIBS${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OMP_NUM_THREADS=1
