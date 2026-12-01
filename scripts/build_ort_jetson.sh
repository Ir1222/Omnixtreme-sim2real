#!/usr/bin/env bash
# Native source-build recipe; deliberately not executed on the x86 validation host.
set -euo pipefail
cd "$(dirname "$0")/.."
test "$(uname -m)" = aarch64 || { echo 'This recipe must run on the target Jetson'; exit 1; }
OMNI_CUDA_DIR="${OMNI_CUDA_DIR:-/usr/local/cuda}"
OMNI_CUDNN_DIR="${OMNI_CUDNN_DIR:-/usr}"
export PATH="$OMNI_CUDA_DIR/bin:$PATH"
if [ ! -d vendor/onnxruntime ]; then
  git clone --branch v1.22.0 --depth 1 --recursive https://github.com/microsoft/onnxruntime.git vendor/onnxruntime
fi
test "$(git -C vendor/onnxruntime describe --tags --exact-match)" = v1.22.0
cd vendor/onnxruntime
./build.sh --config Release --update --build --build_shared_lib --build_wheel --skip_tests \
  --parallel 2 --nvcc_threads 1 --use_cuda --cuda_home "$OMNI_CUDA_DIR" --cudnn_home "$OMNI_CUDNN_DIR" \
  --cmake_extra_defines CMAKE_CUDA_ARCHITECTURES=87
echo 'Install the generated aarch64 wheel into ../../.venv, then follow docs/JETSON.md. No controller started.'
