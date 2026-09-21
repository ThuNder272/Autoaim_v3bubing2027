#!/usr/bin/env python3

import argparse
import bisect
import csv
import io
import math
import statistics
from collections import Counter
from dataclasses import dataclass
from pathlib import Path


def load_rows(path: Path) -> list[dict]:
    raw = path.read_bytes().replace(b"\x00", b"")
    text = raw.decode("utf-8", errors="replace")
    return list(csv.DictReader(io.StringIO(text)))


def as_float(row: dict, key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def as_int(row: dict, key: str, default: int = 0) -> int:
    try:
        return int(float(row.get(key, default)))
    except (TypeError, ValueError):
        return default


def as_bool(row: dict, key: str) -> bool:
    value = str(row.get(key, "")).strip().lower()
    return value in {"1", "true", "yes"}


def percentile(values: list[float], ratio: float) -> float:
    if not values:
        return float("nan")
    if len(values) == 1:
        return values[0]
    ordered = sorted(values)
    pos = max(0.0, min(1.0, ratio)) * (len(ordered) - 1)
    lower = int(math.floor(pos))
    upper = int(math.ceil(pos))
    if lower == upper:
        return ordered[lower]
    weight = pos - lower
    return ordered[lower] * (1.0 - weight) + ordered[upper] * weight


def median(values: list[float]) -> float:
    return statistics.median(values) if values else float("nan")


def mean(values: list[float]) -> float:
    return statistics.fmean(values) if values else float("nan")


def fmt(value: float, digits: int = 3, fallback: str = "n/a") -> str:
    if value is None or not math.isfinite(value):
        return fallback
    return f"{value:.{digits}f}"


def resolve_input_path(raw_path: Path) -> Path:
    path = raw_path.resolve()
    if path.is_dir():
        candidate = path / "uart_rx.csv"
        if candidate.exists():
            return candidate
        raise SystemExit(f"missing uart_rx.csv in session dir: {path}")
    return path


def summarize_timestamps(rows: list[dict], timestamp_key: str) -> dict[str, float]:
    timestamps = [as_float(row, timestamp_key) for row in rows]
    if len(timestamps) < 2:
        return {
            "count": float(len(timestamps)),
            "hz_mean": float("nan"),
            "hz_median": float("nan"),
            "dt_ms_min": float("nan"),
            "dt_ms_median": float("nan"),
            "dt_ms_p95": float("nan"),
            "dt_ms_max": float("nan"),
        }
    deltas_ms = [
        (timestamps[index] - timestamps[index - 1]) * 1000.0
        for index in range(1, len(timestamps))
        if timestamps[index] > timestamps[index - 1]
    ]
    if not deltas_ms:
        return {
            "count": float(len(timestamps)),
            "hz_mean": float("nan"),
            "hz_median": float("nan"),
            "dt_ms_min": float("nan"),
            "dt_ms_median": float("nan"),
            "dt_ms_p95": float("nan"),
            "dt_ms_max": float("nan"),
        }
    hz_samples = [1000.0 / delta for delta in deltas_ms if delta > 1e-6]
    return {
        "count": float(len(timestamps)),
        "hz_mean": mean(hz_samples),
        "hz_median": median(hz_samples),
        "dt_ms_min": min(deltas_ms),
        "dt_ms_median": median(deltas_ms),
        "dt_ms_p95": percentile(deltas_ms, 0.95),
        "dt_ms_max": max(deltas_ms),
    }


def summarize_ranges(rows: list[dict], key: str) -> dict[str, float]:
    values = [as_float(row, key) for row in rows]
    if not values:
        return {"min": float("nan"), "max": float("nan"), "span": float("nan")}
    return {"min": min(values), "max": max(values), "span": max(values) - min(values)}


def summarize_board_time(rows: list[dict]) -> dict[str, float]:
    board_times = [as_int(row, "board_time_ms") for row in rows if row.get("board_time_ms", "") != ""]
    host_times_ms = [as_float(row, "host_timestamp_s") * 1000.0 for row in rows if row.get("board_time_ms", "") != ""]
    if len(board_times) < 2:
        return {
            "count": float(len(board_times)),
            "non_monotonic": 0.0,
            "step_ms_median": float("nan"),
            "step_ms_p95": float("nan"),
            "offset_ms_std": float("nan"),
            "offset_ms_p95_dev": float("nan"),
        }

    steps = [board_times[index] - board_times[index - 1] for index in range(1, len(board_times))]
    non_monotonic = sum(1 for step in steps if step <= 0)
    positive_steps = [step for step in steps if step > 0]
    offsets = [host_times_ms[index] - board_times[index] for index in range(len(board_times))]
    median_offset = median(offsets)
    offset_deviations = [abs(offset - median_offset) for offset in offsets]
    return {
        "count": float(len(board_times)),
        "non_monotonic": float(non_monotonic),
        "step_ms_median": median(positive_steps),
        "step_ms_p95": percentile(positive_steps, 0.95),
        "offset_ms_std": statistics.pstdev(offsets) if len(offsets) >= 2 else 0.0,
        "offset_ms_p95_dev": percentile(offset_deviations, 0.95),
    }


@dataclass
class PairSample:
    host_gap_ms: float
    legacy_yaw_deg: float
    legacy_pitch_deg: float
    legacy_yaw_rate_dps: float
    legacy_pitch_rate_dps: float
    imu_yaw_deg: float
    imu_pitch_deg: float


def pair_legacy_and_imu(
    legacy_rows: list[dict], imu_rows: list[dict], pair_window_ms: float
) -> list[PairSample]:
    if not legacy_rows or not imu_rows:
        return []

    imu_times = [as_float(row, "host_timestamp_s") for row in imu_rows]
    pairs: list[PairSample] = []
    for legacy in legacy_rows:
        legacy_time = as_float(legacy, "host_timestamp_s")
        index = bisect.bisect_left(imu_times, legacy_time)
        candidates = []
        if index < len(imu_rows):
            candidates.append(imu_rows[index])
        if index > 0:
            candidates.append(imu_rows[index - 1])
        if not candidates:
            continue

        nearest = min(candidates, key=lambda row: abs(as_float(row, "host_timestamp_s") - legacy_time))
        gap_ms = abs(as_float(nearest, "host_timestamp_s") - legacy_time) * 1000.0
        if gap_ms > pair_window_ms:
            continue

        pairs.append(
            PairSample(
                host_gap_ms=gap_ms,
                legacy_yaw_deg=as_float(legacy, "yaw_deg"),
                legacy_pitch_deg=as_float(legacy, "pitch_deg"),
                legacy_yaw_rate_dps=abs(as_float(legacy, "yaw_rate_dps")),
                legacy_pitch_rate_dps=abs(as_float(legacy, "pitch_rate_dps")),
                imu_yaw_deg=as_float(nearest, "yaw_deg"),
                imu_pitch_deg=as_float(nearest, "pitch_deg"),
            )
        )
    return pairs


def transform_candidates() -> dict[str, callable]:
    return {
        "as_is": lambda yaw, pitch: (yaw, pitch),
        "neg_yaw": lambda yaw, pitch: (-yaw, pitch),
        "neg_pitch": lambda yaw, pitch: (yaw, -pitch),
        "neg_both": lambda yaw, pitch: (-yaw, -pitch),
        "swap": lambda yaw, pitch: (pitch, yaw),
        "swap_neg_yaw": lambda yaw, pitch: (pitch, -yaw),
        "swap_neg_pitch": lambda yaw, pitch: (-pitch, yaw),
        "swap_neg_both": lambda yaw, pitch: (-pitch, -yaw),
    }


def evaluate_transform(pairs: list[PairSample], transform) -> dict[str, float]:
    yaw_diffs = []
    pitch_diffs = []
    centered_yaw = []
    centered_pitch = []
    timing_yaw_budget = []
    timing_pitch_budget = []

    for pair in pairs:
        imu_yaw, imu_pitch = transform(pair.imu_yaw_deg, pair.imu_pitch_deg)
        yaw_diff = imu_yaw - pair.legacy_yaw_deg
        pitch_diff = imu_pitch - pair.legacy_pitch_deg
        yaw_diffs.append(yaw_diff)
        pitch_diffs.append(pitch_diff)
        gap_s = pair.host_gap_ms / 1000.0
        timing_yaw_budget.append(pair.legacy_yaw_rate_dps * gap_s)
        timing_pitch_budget.append(pair.legacy_pitch_rate_dps * gap_s)

    if not yaw_diffs:
        return {
            "pair_count": 0.0,
            "host_gap_ms_median": float("nan"),
            "yaw_bias_deg": float("nan"),
            "pitch_bias_deg": float("nan"),
            "yaw_mae_deg": float("nan"),
            "pitch_mae_deg": float("nan"),
            "yaw_centered_mae_deg": float("nan"),
            "pitch_centered_mae_deg": float("nan"),
            "yaw_p95_abs_deg": float("nan"),
            "pitch_p95_abs_deg": float("nan"),
            "timing_yaw_budget_deg": float("nan"),
            "timing_pitch_budget_deg": float("nan"),
        }

    yaw_bias = mean(yaw_diffs)
    pitch_bias = mean(pitch_diffs)
    centered_yaw = [abs(diff - yaw_bias) for diff in yaw_diffs]
    centered_pitch = [abs(diff - pitch_bias) for diff in pitch_diffs]
    return {
        "pair_count": float(len(pairs)),
        "host_gap_ms_median": median([pair.host_gap_ms for pair in pairs]),
        "yaw_bias_deg": yaw_bias,
        "pitch_bias_deg": pitch_bias,
        "yaw_mae_deg": mean([abs(diff) for diff in yaw_diffs]),
        "pitch_mae_deg": mean([abs(diff) for diff in pitch_diffs]),
        "yaw_centered_mae_deg": mean(centered_yaw),
        "pitch_centered_mae_deg": mean(centered_pitch),
        "yaw_p95_abs_deg": percentile([abs(diff) for diff in yaw_diffs], 0.95),
        "pitch_p95_abs_deg": percentile([abs(diff) for diff in pitch_diffs], 0.95),
        "timing_yaw_budget_deg": mean(timing_yaw_budget),
        "timing_pitch_budget_deg": mean(timing_pitch_budget),
    }


def print_stream_summary(name: str, rows: list[dict]) -> None:
    rate = summarize_timestamps(rows, "host_timestamp_s")
    yaw_range = summarize_ranges(rows, "yaw_deg")
    pitch_range = summarize_ranges(rows, "pitch_deg")
    print(f"{name}:")
    print(f"  rows={len(rows)}")
    print(f"  host_rate_hz median={fmt(rate['hz_median'])} mean={fmt(rate['hz_mean'])}")
    print(
        "  host_dt_ms"
        f" median={fmt(rate['dt_ms_median'])} p95={fmt(rate['dt_ms_p95'])}"
        f" min={fmt(rate['dt_ms_min'])} max={fmt(rate['dt_ms_max'])}"
    )
    print(
        f"  yaw_deg range=[{fmt(yaw_range['min'])}, {fmt(yaw_range['max'])}]"
        f" span={fmt(yaw_range['span'])}"
    )
    print(
        f"  pitch_deg range=[{fmt(pitch_range['min'])}, {fmt(pitch_range['max'])}]"
        f" span={fmt(pitch_range['span'])}"
    )


def build_suggestions(
    legacy_valid: list[dict],
    imu_valid: list[dict],
    legacy_rate: dict[str, float],
    imu_rate: dict[str, float],
    board_summary: dict[str, float],
    best_name: str | None,
    best_eval: dict[str, float] | None,
    as_is_eval: dict[str, float] | None,
    pair_window_ms: float,
) -> list[str]:
    suggestions: list[str] = []

    if not legacy_valid:
        suggestions.append("没有有效 8 字节反馈包，当前无法验证电控的当前角反馈链。先修复 0xAA ... 0xBB。")
    if not imu_valid:
        suggestions.append("没有有效 16 字节姿态包，当前无法验证 IMU 四元数链。先修复 0xAC ... 0xCA。")

    if legacy_valid and math.isfinite(legacy_rate["hz_median"]) and legacy_rate["hz_median"] + 1e-6 < 50.0:
        suggestions.append("8 字节反馈频率低于 50 Hz，火控和状态保持会不稳定。")
    if imu_valid and math.isfinite(imu_rate["hz_median"]) and imu_rate["hz_median"] + 1e-6 < 50.0:
        suggestions.append("16 字节姿态频率低于 50 Hz，姿态时间对齐和插值会偏弱。")

    if board_summary["non_monotonic"] > 0:
        suggestions.append("16 字节 board_time_ms 出现回退或不递增，板端时间戳实现有问题。")
    if math.isfinite(board_summary["offset_ms_p95_dev"]) and board_summary["offset_ms_p95_dev"] > 20.0:
        suggestions.append("host_time - board_time 的抖动较大，串口排队或时间戳语义可能不稳定。")

    if not as_is_eval or as_is_eval["pair_count"] <= 0:
        if legacy_valid and imu_valid:
            suggestions.append(
                f"8/16 字节在 {pair_window_ms:.0f} ms 窗口内几乎配不上对，可能是频率太低、流不连续，或只发了其中一条。"
            )
        return suggestions

    yaw_mae = as_is_eval["yaw_mae_deg"]
    pitch_mae = as_is_eval["pitch_mae_deg"]
    timing_yaw_budget = as_is_eval["timing_yaw_budget_deg"]
    timing_pitch_budget = as_is_eval["timing_pitch_budget_deg"]
    centered_yaw = as_is_eval["yaw_centered_mae_deg"]
    centered_pitch = as_is_eval["pitch_centered_mae_deg"]

    if math.isfinite(yaw_mae) and math.isfinite(timing_yaw_budget) and yaw_mae > timing_yaw_budget + 2.0:
        suggestions.append("8/16 字节 yaw 差异明显大于“时间错位可解释的误差”，不像纯时间问题。")
    if math.isfinite(pitch_mae) and math.isfinite(timing_pitch_budget) and pitch_mae > timing_pitch_budget + 2.0:
        suggestions.append("8/16 字节 pitch 差异明显大于“时间错位可解释的误差”，不像纯时间问题。")

    if (
        math.isfinite(yaw_mae)
        and math.isfinite(centered_yaw)
        and yaw_mae > 2.0
        and centered_yaw < 1.0
        and math.isfinite(pitch_mae)
        and math.isfinite(centered_pitch)
        and pitch_mae > 2.0
        and centered_pitch < 1.0
    ):
        suggestions.append("8/16 字节差异更像固定偏置，不像随机抖动。优先检查 IMU 零点、安装外参或常量补偿。")

    if best_name and best_eval:
        best_total = best_eval["yaw_mae_deg"] + best_eval["pitch_mae_deg"]
        as_is_total = as_is_eval["yaw_mae_deg"] + as_is_eval["pitch_mae_deg"]
        if best_name != "as_is" and math.isfinite(best_total) and math.isfinite(as_is_total) and best_total < as_is_total * 0.6:
            suggestions.append(
                f"8/16 字节在 '{best_name}' 变换下明显更一致，优先检查四元数坐标轴定义、轴顺序或符号方向。"
            )

    return suggestions


def main() -> int:
    parser = argparse.ArgumentParser(description="Analyze uart_rx.csv and isolate serial feedback problems.")
    parser.add_argument("input", type=Path, help="Path to uart_rx.csv or a session directory that contains it")
    parser.add_argument(
        "--pair-window-ms",
        type=float,
        default=40.0,
        help="Maximum host-time gap when pairing legacy and IMU packets for consistency checks",
    )
    args = parser.parse_args()

    rx_path = resolve_input_path(args.input)
    if not rx_path.exists():
        raise SystemExit(f"missing input: {rx_path}")

    rows = load_rows(rx_path)
    if not rows:
        raise SystemExit(f"{rx_path} is empty")

    packet_counts = Counter(row.get("packet_kind", "unknown") for row in rows)
    valid_rows = [row for row in rows if as_bool(row, "valid")]
    legacy_rows = [row for row in rows if row.get("packet_kind") == "legacy"]
    imu_rows = [row for row in rows if row.get("packet_kind") == "imu"]
    legacy_valid = [row for row in legacy_rows if as_bool(row, "valid")]
    imu_valid = [row for row in imu_rows if as_bool(row, "valid") and as_bool(row, "has_quaternion")]

    print(f"uart_rx: {rx_path}")
    print(f"rows={len(rows)} valid={len(valid_rows)} packet_counts={dict(packet_counts)}")
    print()

    invalid_counts = Counter(row.get("packet_kind", "unknown") for row in rows if not as_bool(row, "valid"))
    print(f"invalid_packet_counts={dict(invalid_counts)}")
    print()

    legacy_rate = summarize_timestamps(legacy_valid, "host_timestamp_s")
    imu_rate = summarize_timestamps(imu_valid, "host_timestamp_s")
    print_stream_summary("legacy_feedback", legacy_valid)
    print()
    print_stream_summary("imu_pose", imu_valid)
    print()

    board_summary = summarize_board_time(imu_valid)
    print("imu_board_time:")
    print(f"  samples={int(board_summary['count'])}")
    print(f"  non_monotonic_steps={int(board_summary['non_monotonic'])}")
    print(
        f"  board_step_ms median={fmt(board_summary['step_ms_median'])}"
        f" p95={fmt(board_summary['step_ms_p95'])}"
    )
    print(
        f"  host_minus_board_offset_ms std={fmt(board_summary['offset_ms_std'])}"
        f" p95_dev={fmt(board_summary['offset_ms_p95_dev'])}"
    )
    print()

    pairs = pair_legacy_and_imu(legacy_valid, imu_valid, args.pair_window_ms)
    evaluations = {
        name: evaluate_transform(pairs, transform)
        for name, transform in transform_candidates().items()
    }
    ranked = sorted(
        evaluations.items(),
        key=lambda item: item[1]["yaw_mae_deg"] + item[1]["pitch_mae_deg"]
        if math.isfinite(item[1]["yaw_mae_deg"]) and math.isfinite(item[1]["pitch_mae_deg"])
        else float("inf"),
    )
    best_name, best_eval = ranked[0] if ranked else (None, None)
    as_is_eval = evaluations.get("as_is")

    print("legacy_vs_imu_pairing:")
    if not pairs or not as_is_eval:
        print("  no usable pairs")
    else:
        print(f"  pairs={int(as_is_eval['pair_count'])} pair_window_ms={fmt(args.pair_window_ms, 1)}")
        print(f"  host_gap_ms median={fmt(as_is_eval['host_gap_ms_median'])}")
        print(
            f"  as_is yaw_mae_deg={fmt(as_is_eval['yaw_mae_deg'])}"
            f" pitch_mae_deg={fmt(as_is_eval['pitch_mae_deg'])}"
        )
        print(
            f"  as_is yaw_bias_deg={fmt(as_is_eval['yaw_bias_deg'])}"
            f" pitch_bias_deg={fmt(as_is_eval['pitch_bias_deg'])}"
        )
        print(
            f"  as_is centered_yaw_mae_deg={fmt(as_is_eval['yaw_centered_mae_deg'])}"
            f" centered_pitch_mae_deg={fmt(as_is_eval['pitch_centered_mae_deg'])}"
        )
        print(
            f"  as_is yaw_p95_abs_deg={fmt(as_is_eval['yaw_p95_abs_deg'])}"
            f" pitch_p95_abs_deg={fmt(as_is_eval['pitch_p95_abs_deg'])}"
        )
        print(
            f"  timing_budget yaw_deg={fmt(as_is_eval['timing_yaw_budget_deg'])}"
            f" pitch_deg={fmt(as_is_eval['timing_pitch_budget_deg'])}"
        )
        if best_name and best_eval:
            print(
                f"  best_transform={best_name}"
                f" yaw_mae_deg={fmt(best_eval['yaw_mae_deg'])}"
                f" pitch_mae_deg={fmt(best_eval['pitch_mae_deg'])}"
            )
    print()

    print("top_transform_candidates:")
    for name, evaluation in ranked[:4]:
        print(
            f"  {name}: yaw_mae_deg={fmt(evaluation['yaw_mae_deg'])}"
            f" pitch_mae_deg={fmt(evaluation['pitch_mae_deg'])}"
            f" yaw_bias_deg={fmt(evaluation['yaw_bias_deg'])}"
            f" pitch_bias_deg={fmt(evaluation['pitch_bias_deg'])}"
        )
    print()

    suggestions = build_suggestions(
        legacy_valid,
        imu_valid,
        legacy_rate,
        imu_rate,
        board_summary,
        best_name,
        best_eval,
        as_is_eval,
        args.pair_window_ms,
    )
    print("suggested_next_checks:")
    if suggestions:
        for suggestion in suggestions:
            print(f"  - {suggestion}")
    else:
        print("  - 当前回传链路没有明显的结构性异常，下一步优先去看视觉链本身。")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
