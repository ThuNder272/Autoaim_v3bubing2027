#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONDA_SH="${CONDA_SH:-$HOME/miniconda3/etc/profile.d/conda.sh}"

if [[ ! -f "$CONDA_SH" ]]; then
  echo "[setup_local_tensorrt] conda not found: $CONDA_SH" >&2
  exit 1
fi

# shellcheck disable=SC1091
source "$CONDA_SH"
conda activate robomasterc

pip install --no-cache-dir tensorrt-cu12 nvidia-cuda-runtime-cu12 onnx \
  --extra-index-url https://pypi.nvidia.com

TRT_LIBS="$(python -c "import tensorrt_libs, os; print(os.path.dirname(tensorrt_libs.__file__))")"
CUDA_RT="$(python -c "import os; print(os.environ['CONDA_PREFIX'] + '/lib/python3.11/site-packages/nvidia/cuda_runtime/lib/libcudart.so.12')")"

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

cd "$TMP_DIR"
apt-get download \
  libnvinfer-headers-dev \
  libnvinfer-headers-plugin-dev \
  cuda-cudart-dev-13-3 \
  cuda-crt-13-2

dpkg-deb -x libnvinfer-headers-dev_*.deb trt-hdr
dpkg-deb -x libnvinfer-headers-plugin-dev_*.deb trt-hdr
dpkg-deb -x cuda-cudart-dev-13-3_*.deb cuda-dev
dpkg-deb -x cuda-crt-13-2_*.deb cuda-crt

rm -rf "$ROOT_DIR/.local_tensorrt"
mkdir -p "$ROOT_DIR/.local_tensorrt/lib" "$ROOT_DIR/.local_tensorrt/include"

cp -a trt-hdr/usr/include/x86_64-linux-gnu/. "$ROOT_DIR/.local_tensorrt/include/"
cp -a cuda-dev/usr/local/cuda-13.3/targets/x86_64-linux/include/. "$ROOT_DIR/.local_tensorrt/include/"
cp -a cuda-crt/usr/local/cuda-13.2/targets/x86_64-linux/include/crt "$ROOT_DIR/.local_tensorrt/include/"

ln -sf "$TRT_LIBS"/*.so* "$ROOT_DIR/.local_tensorrt/lib/"
ln -sf "$CUDA_RT" "$ROOT_DIR/.local_tensorrt/lib/libcudart.so"
(
  cd "$ROOT_DIR/.local_tensorrt/lib"
  ln -sf libcudart.so libcudart.so.12
  ln -sf libnvinfer.so.11 libnvinfer.so
  ln -sf libnvinfer_plugin.so.11 libnvinfer_plugin.so
)

echo "[setup_local_tensorrt] done: $ROOT_DIR/.local_tensorrt"
echo "[setup_local_tensorrt] rebuild with:"
echo "  cmake -S . -B build -DCMAKE_C_COMPILER=/usr/bin/cc -DCMAKE_CXX_COMPILER=/usr/bin/c++"
echo "  cmake --build build -j4"
