#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONDA_SH="${CONDA_SH:-/workspace/anaconda3/etc/profile.d/conda.sh}"
DEFAULT_CONFIG="configs/test6_engine_window.yaml"
BINARY_PATH="$ROOT_DIR/build_x86/sf2_main"

if [[ $# -gt 0 ]]; then
  if [[ -f "$1" ]]; then
    CONFIG_PATH="$1"
  elif [[ -f "$ROOT_DIR/$1" ]]; then
    CONFIG_PATH="$ROOT_DIR/$1"
  else
    echo "[run_sf2_x86] config not found: $1" >&2
    exit 1
  fi
else
  CONFIG_PATH="$ROOT_DIR/$DEFAULT_CONFIG"
fi

if [[ ! -x "$BINARY_PATH" ]]; then
  echo "[run_sf2_x86] missing binary: $BINARY_PATH" >&2
  echo "[run_sf2_x86] build first with: cmake -S . -B build_x86 && cmake --build build_x86 -j4" >&2
  exit 1
fi

if [[ "${SF2_SKIP_CONDA:-0}" == "1" ]]; then
  echo "[run_sf2_x86] skip conda activation (SF2_SKIP_CONDA=1)" >&2
elif [[ -f "$CONDA_SH" ]]; then
  # shellcheck disable=SC1091
  source "$CONDA_SH"
  conda activate robomasterc
else
  echo "[run_sf2_x86] conda activation script not found: $CONDA_SH" >&2
  echo "[run_sf2_x86] continuing with current shell environment" >&2
fi

if [[ -d "$ROOT_DIR/.local_tensorrt/lib" ]]; then
  export LD_LIBRARY_PATH="$ROOT_DIR/.local_tensorrt/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

cd "$ROOT_DIR"
exec "$BINARY_PATH" "$CONFIG_PATH"
