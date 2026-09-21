#!/usr/bin/env python3

import argparse
import csv
import io
import json
from collections import Counter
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


def group_consecutive(rows: list[dict], predicate):
    groups = []
    current = []
    previous_frame_id = None
    for row in rows:
        frame_id = as_int(row, "frame_id")
        if predicate(row):
            if current and previous_frame_id is not None and frame_id != previous_frame_id + 1:
                groups.append(current)
                current = []
            current.append(row)
        elif current:
            groups.append(current)
            current = []
        previous_frame_id = frame_id
    if current:
        groups.append(current)
    return groups


def summarize_serial(path: Path) -> str:
    if not path.exists():
        return f"{path.name}: missing"
    rows = load_rows(path)
    if not rows:
        return f"{path.name}: empty"
    valid_count = sum(1 for row in rows if row.get("valid", "1") in ("1", "True", "true"))
    kind_counts = Counter(row.get("packet_kind", "tx") for row in rows)
    return f"{path.name}: rows={len(rows)} valid={valid_count} kinds={dict(kind_counts)}"


def main() -> int:
    parser = argparse.ArgumentParser(description="Summarize a live debug session directory.")
    parser.add_argument("session_dir", type=Path, help="Path to a build/live_sessions/<session> directory")
    args = parser.parse_args()

    session_dir = args.session_dir.resolve()
    trace_path = session_dir / "frame_trace.csv"
    if not trace_path.exists():
        raise SystemExit(f"missing frame trace: {trace_path}")

    rows = load_rows(trace_path)
    if not rows:
        raise SystemExit("frame_trace.csv is empty")

    manifest_path = session_dir / "session_manifest.json"
    manifest = {}
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    tracked_rows = [row for row in rows if as_int(row, "tracked_target_count") > 0]
    aim_rows = [row for row in tracked_rows if as_int(row, "aim_valid") == 1]
    pose_counts = Counter(row.get("pose_source", "none") for row in rows)
    aim_reason_counts = Counter(row.get("aim_block_reason", "none") for row in tracked_rows)
    fire_reason_counts = Counter(row.get("fire_block_reason", "none") for row in tracked_rows)

    print(f"session: {session_dir}")
    if manifest:
        print(f"base_config: {manifest.get('base_config', '')}")
        print(f"start_time_iso: {manifest.get('start_time_iso', '')}")
        print(f"return_code: {manifest.get('return_code', '')}")
        print(f"git_commit: {manifest.get('git_commit', '')}")
    print(f"rows: {len(rows)}")
    print(f"tracked_rows: {len(tracked_rows)}")
    print(f"aim_valid_rows: {len(aim_rows)}")
    print(f"aim_valid_ratio: {len(aim_rows) / max(1, len(tracked_rows)):.3f}")
    print(f"pose_source_counts: {dict(pose_counts)}")
    print(f"aim_block_reason_counts: {dict(aim_reason_counts)}")
    print(f"fire_block_reason_counts: {dict(fire_reason_counts)}")
    print(summarize_serial(session_dir / "uart_rx.csv"))
    print(summarize_serial(session_dir / "uart_tx.csv"))

    has_feedback_context = lambda row: (
        as_int(row, "uart_open") == 1
        or as_int(row, "feedback_valid") == 1
        or row.get("pose_source", "none") != "none"
    )
    issue_predicate = lambda row: (
        row.get("aim_block_reason") in {"detection_delta_gate", "jump_gate", "polygon_gate", "distance_gate"}
        or (as_float(row, "pnp_reprojection_error", -1.0) > 1.0 and as_int(row, "pnp_valid") == 1)
        or (has_feedback_context(row) and as_int(row, "ec_feedback_fresh") == 0)
    )
    issue_windows = group_consecutive(rows, issue_predicate)
    issue_windows.sort(key=len, reverse=True)

    print("top_issue_windows:")
    for window in issue_windows[:8]:
        first = window[0]
        last = window[-1]
        dominant_reasons = Counter(row.get("aim_block_reason", "none") for row in window)
        max_pnp_error = max(as_float(row, "pnp_reprojection_error", -1.0) for row in window)
        print(
            f"  frames={as_int(first, 'frame_id')}-{as_int(last, 'frame_id')} "
            f"rows={len(window)} ts={as_float(first, 'timestamp_s'):.3f}-{as_float(last, 'timestamp_s'):.3f} "
            f"aim_reasons={dict(dominant_reasons)} max_pnp_error={max_pnp_error:.3f}"
        )

    suggestions = []
    if pose_counts.get("imu", 0) == 0:
        suggestions.append("IMU pose was never selected; inspect quaternion packets, pose_time_offset_ms, and pose_transport_delay_ms.")
    if aim_reason_counts.get("detection_delta_gate", 0) > 0:
        suggestions.append("Detection delta gating triggered; inspect target association and prediction gate parameters.")
    if aim_reason_counts.get("polygon_gate", 0) > 0:
        suggestions.append("Polygon gating triggered; inspect reprojection geometry, corner ordering, and frame-edge cases.")
    if any(as_float(row, "pnp_reprojection_error", -1.0) > 1.0 for row in rows):
        suggestions.append("High PnP reprojection error observed; inspect intrinsics, extrinsics, and detector corner quality.")
    if any(has_feedback_context(row) and as_int(row, "ec_feedback_fresh") == 0 for row in rows):
        suggestions.append("Pose feedback was stale in part of the session; inspect serial receive rate and timeout settings.")

    print("suggested_next_checks:")
    if suggestions:
        for suggestion in suggestions:
            print(f"  - {suggestion}")
    else:
        print("  - No obvious dominant failure mode from the default heuristics.")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
