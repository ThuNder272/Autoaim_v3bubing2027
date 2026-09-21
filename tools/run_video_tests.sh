#!/usr/bin/env bash
# 离线视频自瞄回归一键脚本:本地标准用例 + 旋转平移长序列 + 前哨站专项。
# 用法: tools/run_video_tests.sh [输出目录]
# 环境变量:
#   BASE_CONFIG           基础配置(默认 configs/test6_engine_headless.yaml,敌我颜色由此派生)
#   LOCAL_ENEMY_COLOR     本地用例敌色(默认 blue)
#   QD_ENEMY_COLOR        旋转+平移素材敌色(默认 blue,QD test.mp4 实测为蓝)
#   OUTPOST_ENEMY_COLOR   前哨站素材敌色(默认 red,outpost_home.avi 实测为红)
#   QD_VIDEO_DIR/QD_VIDEOS、OUTPOST_VIDEO_DIR/OUTPOST_VIDEOS  素材位置与清单
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

OUT="${1:-build/video_suite_runs/$(date +%Y%m%d_%H%M%S)}"
BASE_CONFIG="${BASE_CONFIG:-configs/test6_engine_headless.yaml}"
LOCAL_COLOR="${LOCAL_ENEMY_COLOR:-blue}"
QD_COLOR="${QD_ENEMY_COLOR:-blue}"
OUTPOST_COLOR="${OUTPOST_ENEMY_COLOR:-red}"
QD_DIR="${QD_VIDEO_DIR:-/home/ubuntu22/Astra/reference/2026/QD_Vision2026-main}"
QD_VIDEOS="${QD_VIDEOS:-test.mp4}"
OUTPOST_DIR="${OUTPOST_VIDEO_DIR:-/home/ubuntu22/Astra/reference/2026/auto_aim_rps26-master/open_source}"
OUTPOST_VIDEOS="${OUTPOST_VIDEOS:-outpost_home.avi}"

mkdir -p "$OUT"

# 源码比可执行文件新时先增量编译,避免用旧二进制得出错误结论
NEWEST_SRC="$(find src app io vision tracking tasks protocol -type f \( -name '*.cpp' -o -name '*.hpp' \) -newer build/sf2_main -print -quit 2>/dev/null || true)"
if [ -n "$NEWEST_SRC" ]; then
  echo "== 源码($NEWEST_SRC)比 build/sf2_main 新,先增量编译 =="
  cmake --build build -j"$(nproc)"
fi

# 按敌色从基础配置派生临时配置(检测器按敌色过滤,颜色不符会全程 0 检测)
gen_color_config() {
  local color="$1"
  local out="configs/.video_suite_${color}.yaml"
  sed -e "s/enemy_color: \"blue\"/enemy_color: \"${color}\"/" \
      -e "s/enemy_color: blue/enemy_color: ${color}/" "$BASE_CONFIG" > "$out"
  echo "$out"
}

LOCAL_CFG="$(gen_color_config "$LOCAL_COLOR")"
QD_CFG="$(gen_color_config "$QD_COLOR")"
OUTPOST_CFG="$(gen_color_config "$OUTPOST_COLOR")"

echo "== [1/3] 本地标准用例 (test_videos, enemy=$LOCAL_COLOR) =="
python3 tools/run_video_suite.py --base-config "$LOCAL_CFG" \
  --videos-dir test_videos --output-dir "$OUT/local"

echo "== [2/3] 旋转+平移长序列 (QD_Vision, enemy=$QD_COLOR) =="
python3 tools/run_video_suite.py --base-config "$QD_CFG" \
  --videos-dir "$QD_DIR" --videos $QD_VIDEOS --output-dir "$OUT/qd_spin"

echo "== [3/3] 前哨站专项 (rps26 open_source, enemy=$OUTPOST_COLOR) =="
python3 tools/run_video_suite.py --base-config "$OUTPOST_CFG" \
  --videos-dir "$OUTPOST_DIR" --videos $OUTPOST_VIDEOS --output-dir "$OUT/outpost"

python3 - "$OUT" <<'PY'
import json
import sys
from pathlib import Path

out = Path(sys.argv[1])
cols = (
    "returncode", "rows", "tracking_rows", "tracked_rows", "aim_valid_ratio",
    "ready_rows", "aim_switch_count", "aim_abab_count", "jump_gate_count",
    "detection_delta_gate_count",
)
header = f"{'suite/video':36s} " + " ".join(f"{c:>12s}" for c in cols)
print("\n" + header)
print("-" * len(header))
for suite in ("local", "qd_spin", "outpost"):
    summary_path = out / suite / "suite_summary.json"
    if not summary_path.exists():
        print(f"{suite:36s} (missing summary)")
        continue
    for video in json.loads(summary_path.read_text(encoding="utf-8"))["videos"]:
        cells = []
        for col in cols:
            value = video.get(col, "-")
            if isinstance(value, float):
                value = round(value, 4)
            cells.append(f"{value!s:>12}")
        print(f"{suite + '/' + video['video']:36s} " + " ".join(cells))

print(f"\n明细(trace CSV / 每视频配置 / 日志): {out}/<suite>/")
print("对比基线: python3 tools/compare_video_suite.py <baseline_summary.json> <candidate_summary.json>")
PY
