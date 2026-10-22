#!/usr/bin/env bash
# 电脑直连 C 板测试一键脚本：带 Galaxy SDK 路径增量重编后启动。
# 用法：./run_sf2_pc.sh [配置文件]   缺省 configs/pc_live_mer139_v3_lite.yaml
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GXIAPI_ROOT="${GXIAPI_ROOT:-/home/ubuntu22/GalaxySDK-2.6.2606.9251}"
CONFIG="${1:-configs/pc_live_mer139_v3_lite.yaml}"

if [[ ! -f "$ROOT_DIR/$CONFIG" && ! -f "$CONFIG" ]]; then
  echo "[run_sf2_pc] config not found: $CONFIG" >&2
  exit 1
fi

cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build-lite" >/dev/null
cmake --build "$ROOT_DIR/build-lite" -j"$(nproc)" >/dev/null

cd "$ROOT_DIR"
exec ./build-lite/sf2_main "$CONFIG"
