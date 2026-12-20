#!/usr/bin/env bash
# 离线视频回放一键脚本：用 test_videos/ 下的录像跑整条 v3-lite 流水线（无相机、无 C 板）。
# 串口用 socat 起一个 PTY 对模拟（v3-lite 链路要求真实 tty，/dev/null 会失败）。
# 用法：./run_offline_video.sh [视频] [配置文件]
#   视频：缺省 test1.avi；可给文件名（到 test_videos/ 下找）或绝对路径
#   配置：缺省 configs/offline_test_videos.yaml
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GXIAPI_ROOT="${GXIAPI_ROOT:-/home/ubuntu22/GalaxySDK-2.6.2606.9251}"
export LD_LIBRARY_PATH="$ROOT_DIR/third_party/hikrobot/lib/amd64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

VIDEO="${1:-/home/ubuntu22/Astra/testvideos/test.mp4}"
CONFIG="${2:-configs/offline_test_videos.yaml}"

if [[ -f "$CONFIG" ]]; then
  CONFIG="$(cd "$(dirname "$CONFIG")" && pwd)/$(basename "$CONFIG")"
elif [[ -f "$ROOT_DIR/$CONFIG" ]]; then
  CONFIG="$(cd "$(dirname "$ROOT_DIR/$CONFIG")" && pwd)/$(basename "$ROOT_DIR/$CONFIG")"
else
  echo "[run_offline] config not found: $CONFIG" >&2
  exit 1
fi

if [[ ! -f "$VIDEO" && -f "$ROOT_DIR/test_videos/$VIDEO" ]]; then
  VIDEO="$ROOT_DIR/test_videos/$VIDEO"
fi
if [[ ! -f "$VIDEO" ]]; then
  echo "[run_offline] video not found: $VIDEO" >&2
  echo "[run_offline] test_videos/ 下有: $(ls "$ROOT_DIR/test_videos" | tr '\n' ' ')" >&2
  exit 1
fi

# 云台姿态模拟器：v3-lite 流水线要求每帧匹配云台姿态，否则跟踪被
# v3_pose_pending 阻塞（无预测框）。模拟器应答时钟同步并周期下发静止姿态。
SIM_LOG=/tmp/v3_pose_sim.log
python3 "$ROOT_DIR/tools/v3_pose_sim.py" > "$SIM_LOG" 2>&1 &
SIM_PID=$!

env -u CONDA_PREFIX -u CONDA_EXE -u CONDA_DEFAULT_ENV cmake -S "$ROOT_DIR" -B "$ROOT_DIR/build-lite" -DCMAKE_BUILD_TYPE=Release >/dev/null
env -u CONDA_PREFIX -u CONDA_EXE -u CONDA_DEFAULT_ENV cmake --build "$ROOT_DIR/build-lite" -j"$(nproc)" >/dev/null

PTY=""
for _ in $(seq 1 30); do
  PTY_LINE="$(head -1 "$SIM_LOG" 2>/dev/null)"
  if [[ "$PTY_LINE" == PTY\ * ]]; then PTY="${PTY_LINE#PTY }"; break; fi
  sleep 0.1
done
if [[ -z "$PTY" || ! -e "$PTY" ]]; then
  kill "$SIM_PID" 2>/dev/null || true
  echo "[run_offline] 姿态模拟器启动失败，见 $SIM_LOG" >&2
  exit 1
fi

RUN_CONFIG="$ROOT_DIR/configs/.offline_run_generated.yaml"
sed -e "s|^  source: .*|  source: $VIDEO|" \
    -e "s|^  port: .*|  port: $PTY|" \
    "$CONFIG" > "$RUN_CONFIG"
trap 'kill "$SIM_PID" 2>/dev/null; rm -f "$RUN_CONFIG"' EXIT

cd "$ROOT_DIR"
exec ./build-lite/sf2_main "$RUN_CONFIG"
