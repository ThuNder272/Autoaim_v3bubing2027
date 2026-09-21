#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONDA_SH="${CONDA_SH:-$HOME/miniconda3/etc/profile.d/conda.sh}"
if [[ ! -f "$CONDA_SH" && -f "/workspace/anaconda3/etc/profile.d/conda.sh" ]]; then
  CONDA_SH="/workspace/anaconda3/etc/profile.d/conda.sh"
fi
DEFAULT_CONFIG="configs/live_mer131.yaml"

if [[ $# -gt 0 ]]; then
  if [[ -f "$1" ]]; then
    CONFIG_PATH="$1"
  elif [[ -f "$ROOT_DIR/$1" ]]; then
    CONFIG_PATH="$ROOT_DIR/$1"
  else
    echo "[run_sf2] config not found: $1" >&2
    exit 1
  fi
else
  CONFIG_PATH="$ROOT_DIR/$DEFAULT_CONFIG"
fi

if [[ ! -x "$ROOT_DIR/build/sf2_main" ]]; then
  echo "[run_sf2] missing binary: $ROOT_DIR/build/sf2_main" >&2
  echo "[run_sf2] build first with: cmake -S . -B build && cmake --build build -j4" >&2
  exit 1
fi

if [[ ! -f "$CONDA_SH" ]]; then
  echo "[run_sf2] missing conda activation script: $CONDA_SH" >&2
  exit 1
fi

# shellcheck disable=SC1091
source "$CONDA_SH"
conda activate robomasterc

if [[ -d "$ROOT_DIR/.local_tensorrt/lib" ]]; then
  export LD_LIBRARY_PATH="$ROOT_DIR/.local_tensorrt/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

cd "$ROOT_DIR"
exec ./build/sf2_main "$CONFIG_PATH"
