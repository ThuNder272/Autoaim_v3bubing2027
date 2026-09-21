#!/usr/bin/env python3
"""跟踪质量分析:frame_trace CSV → L1 延迟分布 / 启动死时 / 尾随角 / 顿挫指标。

第 0 步基线工具。与 tools/analyze_trace.py(计数直方图)互补,本脚本做时序分析。

用法:
  python3 tools/analyze_tracking_quality.py build/step0_trace.csv [--fx 1268.97]

录制协议:靶车先静止 ≥2s(云台已锁定),然后启动做匀速横移 ≥4s,再停下。
"""

import argparse
import csv
import math
import statistics
import sys
from collections import Counter


def to_float(value, default=None):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def to_bool(value):
    return str(value).strip().lower() in ("1", "true", "yes")


def percentile(values, ratio):
    if not values:
        return float("nan")
    ordered = sorted(values)
    index = min(len(ordered) - 1, max(0, int(round(ratio * (len(ordered) - 1)))))
    return ordered[index]


def velocity(times, values):
    """相邻样本差分速度,返回 [(t_mid, v), ...]。"""
    vels = []
    for i in range(1, len(times)):
        dt = times[i] - times[i - 1]
        if dt <= 1e-6:
            continue
        vels.append(((times[i - 1] + times[i]) / 2.0, (values[i] - values[i - 1]) / dt))
    return vels


def find_onset(vels, noise_mult, min_thresh, sustain):
    """首个 |v|>threshold 且持续 sustain 个样本的时刻;threshold=max(noise_mult*中位噪底, min_thresh)。"""
    magnitudes = [abs(v) for _, v in vels]
    floor = statistics.median(magnitudes) if magnitudes else 0.0
    threshold = max(noise_mult * floor, min_thresh)
    run = 0
    for t, v in vels:
        if abs(v) > threshold:
            run += 1
            if run >= sustain:
                return t, threshold, floor
        else:
            run = 0
    return None, threshold, floor


def find_stop(vels, threshold, sustain, t_onset):
    run = 0
    for t, v in vels:
        if t <= t_onset:
            continue
        if abs(v) <= threshold:
            run += 1
            if run >= sustain:
                return t
        else:
            run = 0
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_path", help="frame_trace CSV 路径")
    parser.add_argument("--fx", type=float, default=1268.97, help="相机焦距像素(像素→角度)")
    parser.add_argument("--target-min-px-s", type=float, default=30.0)
    parser.add_argument("--gimbal-min-deg-s", type=float, default=3.0)
    parser.add_argument("--noise-mult", type=float, default=4.0)
    parser.add_argument("--sustain", type=int, default=5)
    args = parser.parse_args()

    with open(args.csv_path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    if not rows:
        sys.exit("empty CSV")
    if "pipeline_latency_ms" not in rows[0]:
        print("warning: CSV 无 pipeline_latency_ms 列(需重编后录制的 trace),L1 统计不可用\n")

    print(f"rows: {len(rows)}")

    # ---- 1) 延迟分布 ------------------------------------------------------
    def stats_of(column):
        values = [v for v in (to_float(r.get(column)) for r in rows) if v is not None]
        if not values:
            return None
        return {"p50": percentile(values, 0.50), "p90": percentile(values, 0.90), "max": max(values)}

    print("\n[延迟分布 ms]")
    for column, label in (
        ("pipeline_latency_ms", "L1 曝光→命令发出"),
        ("detector_total_ms", "推理"),
        ("loop_ms", "整帧循环"),
        ("transport_latency_ms", "L2 串口单向(回声测)"),
    ):
        stats = stats_of(column)
        if stats:
            print(
                f"  {label:<22} p50={stats['p50']:7.2f}  p90={stats['p90']:7.2f}"
                f"  max={stats['max']:7.2f}"
            )

    # ---- 2) 目标/云台运动起点 ---------------------------------------------
    target_series = []
    for r in rows:
        t = to_float(r.get("timestamp_s"))
        if t is None:
            continue
        aim_x = to_float(r.get("aim_center_x"))
        aim_source = (r.get("aim_source") or "").strip()
        if aim_x is not None and aim_source in ("current", "reuse_last"):
            target_series.append((t, aim_x))
            continue
        bx, bw = to_float(r.get("bbox_x")), to_float(r.get("bbox_w"))
        if bx is not None and bw is not None and to_bool(r.get("detection_present")):
            target_series.append((t, bx + bw / 2.0))
    gimbal_series = [
        (t, y)
        for t, y in ((to_float(r.get("timestamp_s")), to_float(r.get("feedback_yaw_deg"))) for r in rows)
        if t is not None and y is not None
    ]

    target_vels = velocity([t for t, _ in target_series], [v for _, v in target_series])
    gimbal_vels = velocity([t for t, _ in gimbal_series], [v for _, v in gimbal_series])
    t_target, target_thresh, target_floor = find_onset(
        target_vels, args.noise_mult, args.target_min_px_s, args.sustain
    )
    t_gimbal, gimbal_thresh, gimbal_floor = find_onset(
        gimbal_vels, args.noise_mult, args.gimbal_min_deg_s, args.sustain
    )

    print("\n[启动死时]")
    if t_target is None:
        print("  目标启动点未检出(靶车没动/无检测?)")
    if t_gimbal is None:
        print("  云台启动点未检出(反馈没动?)")
    if t_target is not None and t_gimbal is not None:
        dead_ms = (t_gimbal - t_target) * 1000.0
        print(
            f"  目标动: {t_target:.3f}s  云台动: {t_gimbal:.3f}s  → 启动死时 = {dead_ms:.0f} ms\n"
            f"  (速度门限: 目标 {target_thresh:.0f}px/s(噪底 {target_floor:.0f}), "
            f"云台 {gimbal_thresh:.1f}°/s(噪底 {gimbal_floor:.2f}))"
        )

    # ---- 3) 稳态跟踪窗口:尾随角 + 顿挫 ------------------------------------
    if t_target is not None and t_gimbal is not None:
        t_stop = find_stop(target_vels, target_thresh, args.sustain, t_target)
        window_begin = t_gimbal + 0.3
        window_end = t_stop if t_stop is not None else float("inf")
        window = [r for r in rows if window_begin <= to_float(r.get("timestamp_s"), -1) <= window_end]
        print(f"\n[稳态窗口 {window_begin:.3f}s ~ {t_stop if t_stop else 'EOF'}] {len(window)} 帧")

        errors_px = []
        for r in window:
            armor_x = to_float(r.get("packet_armor_x"))
            width = to_float(r.get("frame_width"))
            if armor_x is not None and width and to_bool(r.get("packet_has_target")):
                errors_px.append(armor_x - width / 2.0)
        if errors_px:
            mean_px = statistics.mean(errors_px)
            mean_deg = math.degrees(math.atan2(mean_px, args.fx))
            print(
                f"  尾随像素偏差: mean={mean_px:+.1f}px  (|err| p90="
                f"{percentile([abs(e) for e in errors_px], 0.9):.1f}px)\n"
                f"  尾随角: {mean_deg:+.3f}°  (fx={args.fx})"
            )

        rates = [
            (to_float(r.get("timestamp_s")), to_float(r.get("feedback_yaw_rate_dps")))
            for r in window
        ]
        rates = [(t, v) for t, v in rates if t is not None and v is not None]
        if len(rates) > 10:
            smoothed = []
            for i in range(len(rates)):
                lo, hi = max(0, i - 2), min(len(rates), i + 3)
                smoothed.append((rates[i][0], statistics.median([v for _, v in rates[lo:hi]])))
            duration = max(1e-3, smoothed[-1][0] - smoothed[0][0])
            flips = sum(
                1
                for i in range(2, len(smoothed))
                if (smoothed[i][1] > 1.0 and smoothed[i - 1][1] < -1.0)
                or (smoothed[i][1] < -1.0 and smoothed[i - 1][1] > 1.0)
            )
            stall = sum(1 for _, v in smoothed if abs(v) < 1.0) / len(smoothed)
            print(
                f"  顿挫: 转速换向 {flips / duration:.2f} 次/s, "
                f"低转速(|ω|<1°/s)占比 {stall * 100:.0f}%\n"
                f"  (跟踪中长时间贴 0 转速 = 走走停停极限环/指令被门拒绝)"
            )

    # ---- 4) 阻塞原因直方图 --------------------------------------------------
    reasons = Counter((r.get("aim_block_reason") or "").strip() for r in rows)
    print("\n[aim_block_reason 全程统计]")
    for reason, count in reasons.most_common():
        print(f"  {count:6d}  {reason}")
    if t_target is not None and t_gimbal is not None:
        burst = Counter(
            (r.get("aim_block_reason") or "").strip()
            for r in rows
            if t_target - 0.1 <= to_float(r.get("timestamp_s"), -1) <= t_gimbal + 0.3
        )
        print("[aim_block_reason 启动前后 -100ms~+300ms]")
        for reason, count in burst.most_common(6):
            print(f"  {count:6d}  {reason}")
        print(
            "\n解读: 启动段若大量 'ready' → 指令在发但低于 EC 死区(前馈问题);\n"
            "若出现 'detection_delta_gate'/'jump_gate'/'reuse_last' → 预测门拒绝导致刹停。"
        )


if __name__ == "__main__":
    main()
