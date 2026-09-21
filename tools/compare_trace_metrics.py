#!/usr/bin/env python3

import argparse
import csv
import io
import json
from pathlib import Path


def load_rows(path: Path) -> list[dict]:
    raw = path.read_bytes().replace(b"\x00", b"")
    text = raw.decode("utf-8", errors="replace")
    return list(csv.DictReader(io.StringIO(text)))


def as_int(row: dict, key: str, default: int = 0) -> int:
    try:
        return int(float(row.get(key, default)))
    except (TypeError, ValueError):
        return default


def as_float(row: dict, key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def command_aim_id(row: dict) -> int:
    if "aim_command_armor_id" in row:
        return as_int(row, "aim_command_armor_id", -1)
    return as_int(row, "aim_selected_armor_id", -1)


def percentile(values: list[float], q: float) -> float:
    """Linear-interpolated percentile (numpy default); input sorted internally."""
    ordered = sorted(values)
    if not ordered:
        return 0.0
    if len(ordered) == 1:
        return ordered[0]
    position = q * (len(ordered) - 1)
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    fraction = position - lower
    return ordered[lower] * (1.0 - fraction) + ordered[upper] * fraction


def compute_tracker_armor_switch_count(rows: list[dict]) -> int:
    """切板次数:tracker_confirmed_armor_id 在连续已确认帧之间的跳变次数。

    与 aim_switch_count(aimer 指令板切换)区分,衡量 tracker 关联/选板稳定性,
    为清单 6.5 新增观测列。仅在 tracker_state=tracking 且已确认 id>=0 的帧间比较。
    """
    switches = 0
    previous_id = None
    for row in rows:
        if row.get("tracker_state") != "tracking":
            continue
        armor_id = as_int(row, "tracker_confirmed_armor_id", -1)
        if armor_id < 0:
            continue
        if previous_id is not None and armor_id != previous_id:
            switches += 1
        previous_id = armor_id
    return switches


def nis_samples(rows: list[dict]) -> list[float]:
    """逐帧 NIS 样本(清单 6.1 先验 innovation 语义,列名 `nis`)。

    新格式 trace 带 `n_updated_armors` 列,仅统计本帧确有 EKF update 的行
    (避免 temp_lost 帧携带的陈旧值);旧格式无该列,回退为 nis>0 的行。
    """
    has_update_count = bool(rows) and "n_updated_armors" in rows[0]
    samples: list[float] = []
    for row in rows:
        if row.get("nis") is None:
            continue
        value = as_float(row, "nis", 0.0)
        if has_update_count:
            if as_int(row, "n_updated_armors", 0) > 0:
                samples.append(value)
        elif value > 0.0:
            samples.append(value)
    return samples


def compute_metrics(rows: list[dict]) -> dict:
    tracked_rows = [row for row in rows if as_int(row, "tracked_target_count") > 0]
    tracking_rows = [row for row in rows if row.get("tracker_state") == "tracking"]
    aim_valid_rows = [row for row in tracked_rows if as_int(row, "aim_valid") == 1]
    valid_aim_rows = [row for row in tracking_rows if command_aim_id(row) >= 0]

    aim_switch_count = 0
    previous_aim_id = None
    aim_ids: list[int] = []
    for row in valid_aim_rows:
        aim_id = command_aim_id(row)
        aim_ids.append(aim_id)
        if previous_aim_id is not None and aim_id != previous_aim_id:
            aim_switch_count += 1
        previous_aim_id = aim_id

    aim_abab_count = 0
    for i in range(len(aim_ids) - 3):
        a, b, c, d = aim_ids[i : i + 4]
        if a >= 0 and b >= 0 and a != b and a == c and b == d:
            aim_abab_count += 1

    preview_aim_disagree_count = sum(
        1
        for row in tracking_rows
        if as_int(row, "preview_available") == 1
        and command_aim_id(row) >= 0
        and as_int(row, "preview_selected_armor_id", -1) >= 0
        and as_int(row, "preview_selected_armor_id", -1) != command_aim_id(row)
    )

    center_deltas = [
        as_float(row, "aim_center_delta_px")
        for row in tracked_rows
        if as_int(row, "aim_valid") == 1 and as_float(row, "aim_center_delta_px", -1.0) >= 0.0
    ]

    tracker_confirmed_aim_disagree_count = sum(
        1
        for row in tracking_rows
        if as_int(row, "tracker_confirmed_armor_id", -1) >= 0
        and as_int(row, "aim_selected_armor_id", -1) >= 0
        and as_int(row, "tracker_confirmed_armor_id", -1) != as_int(row, "aim_selected_armor_id", -1)
    )

    nis_values = nis_samples(rows)

    return {
        "rows": len(rows),
        "tracking_rows": len(tracking_rows),
        "tracked_rows": len(tracked_rows),
        "aim_valid_rows": len(aim_valid_rows),
        "aim_valid_ratio": len(aim_valid_rows) / max(1, len(tracked_rows)),
        "ready_rows": sum(1 for row in tracking_rows if row.get("aim_block_reason") == "ready"),
        "aim_switch_count": aim_switch_count,
        "aim_abab_count": aim_abab_count,
        "jump_gate_count": sum(1 for row in tracking_rows if row.get("aim_block_reason") == "jump_gate"),
        "distance_gate_count": sum(1 for row in tracking_rows if row.get("aim_block_reason") == "distance_gate"),
        "polygon_gate_count": sum(1 for row in tracking_rows if row.get("aim_block_reason") == "polygon_gate"),
        "detection_delta_gate_count": sum(
            1 for row in tracking_rows if row.get("aim_block_reason") == "detection_delta_gate"
        ),
        "preview_aim_disagree_count": preview_aim_disagree_count,
        "tracker_confirmed_aim_disagree_count": tracker_confirmed_aim_disagree_count,
        "tracker_armor_switch_count": compute_tracker_armor_switch_count(tracking_rows),
        "nis_p50": percentile(nis_values, 0.50),
        "nis_p95": percentile(nis_values, 0.95),
        "nis_sample_count": len(nis_values),
        "mean_aim_center_delta_px": (
            sum(center_deltas) / len(center_deltas) if center_deltas else float("inf")
        ),
    }


def compare_metrics(baseline: dict, candidate: dict) -> tuple[str, list[str]]:
    reasons: list[str] = []
    tracking_floor = baseline["tracking_rows"] * 0.95
    if candidate["tracking_rows"] < tracking_floor:
        reasons.append(
            f"tracking_rows dropped below guardrail: {candidate['tracking_rows']} < {tracking_floor:.2f}"
        )
    if candidate["aim_valid_ratio"] < baseline["aim_valid_ratio"] - 0.01:
        reasons.append(
            f"aim_valid_ratio dropped below guardrail: {candidate['aim_valid_ratio']:.4f} < "
            f"{baseline['aim_valid_ratio'] - 0.01:.4f}"
        )
    if candidate["tracker_confirmed_aim_disagree_count"] > baseline["tracker_confirmed_aim_disagree_count"]:
        reasons.append(
            "tracker_confirmed_aim_disagree_count exceeded guardrail: "
            f"{candidate['tracker_confirmed_aim_disagree_count']} > "
            f"{baseline['tracker_confirmed_aim_disagree_count']}"
        )
    if reasons:
        return "guardrail_fail", reasons

    ordered_keys = [
        ("tracker_confirmed_aim_disagree_count", "lower"),
        ("aim_abab_count", "lower"),
        ("mean_aim_center_delta_px", "lower"),
        ("aim_valid_ratio", "higher"),
        ("ready_rows", "higher"),
        ("jump_gate_count", "lower"),
        ("detection_delta_gate_count", "lower"),
        ("aim_switch_count", "lower"),
        ("preview_aim_disagree_count", "lower"),
    ]
    for key, direction in ordered_keys:
        base = baseline[key]
        cand = candidate[key]
        if direction == "lower":
            if cand < base:
                return "better", [f"{key} improved: {cand} < {base}"]
            if cand > base:
                return "worse", [f"{key} regressed: {cand} > {base}"]
        else:
            if cand > base:
                return "better", [f"{key} improved: {cand:.6f} > {base:.6f}"]
            if cand < base:
                return "worse", [f"{key} regressed: {cand:.6f} < {base:.6f}"]
    return "equal", ["all ordered metrics are unchanged"]


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare auto-aim trace metrics between two runs.")
    parser.add_argument("baseline_csv", type=Path)
    parser.add_argument("candidate_csv", type=Path)
    parser.add_argument("--json", action="store_true", help="Print metrics as JSON in addition to summary.")
    args = parser.parse_args()

    baseline_rows = load_rows(args.baseline_csv)
    candidate_rows = load_rows(args.candidate_csv)
    if not baseline_rows:
        raise SystemExit(f"baseline trace is empty: {args.baseline_csv}")
    if not candidate_rows:
        raise SystemExit(f"candidate trace is empty: {args.candidate_csv}")

    baseline_metrics = compute_metrics(baseline_rows)
    candidate_metrics = compute_metrics(candidate_rows)
    verdict, reasons = compare_metrics(baseline_metrics, candidate_metrics)

    print(f"baseline={args.baseline_csv}")
    print(f"candidate={args.candidate_csv}")
    print(f"verdict={verdict}")
    for reason in reasons:
        print(f"reason={reason}")
    for key in baseline_metrics:
        base = baseline_metrics[key]
        cand = candidate_metrics[key]
        print(f"{key}: baseline={base} candidate={cand}")

    if args.json:
        print(
            json.dumps(
                {
                    "verdict": verdict,
                    "reasons": reasons,
                    "baseline": baseline_metrics,
                    "candidate": candidate_metrics,
                },
                ensure_ascii=False,
                indent=2,
            )
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
