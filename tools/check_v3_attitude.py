#!/usr/bin/env python3
"""Fail-closed gun-frame attitude / mounting-sign checker for v3 (Task 16).

Quaternion / Euler convention matches firmware V3AimWorld:

  q_aim_world_from_gimbal = [w, x, y, z]
  forward = R(q) * [1, 0, 0]
  yaw        = atan2(fy, fx)          # left-positive
  pitch_down = atan2(-fz, hypot(fx, fy))

Mounting calibration constant (identity until hardware gate):
  firmware/gimbal_ec_v3/App/Src/V3AimWorld.c :: V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from decimal import Decimal, InvalidOperation
from pathlib import Path
from typing import Iterable


REPORT_KEYS = (
    "left_ok",
    "right_ok",
    "down_ok",
    "up_ok",
    "quaternion_agreement_ok",
    "stillness_ok",
    "epoch_reset_ok",
    "max_quat_angle_error_deg",
    "pass",
)

REQUIRED_COLUMNS = {
    "v3_state_sample_valid",
    "v3_state_sequence",
    "v3_state_time_s",
    "v3_state_pose_epoch",
    "v3_state_qw",
    "v3_state_qx",
    "v3_state_qy",
    "v3_state_qz",
    "v3_yaw_actual_rad",
    "v3_pitch_actual_rad",
}

OPTIONAL_COLUMNS = {
    "v3_yaw_rate_actual_rad_s",
    "v3_pitch_rate_actual_rad_s",
    "v3_status_flags",
    "v3_event_new",
    "v3_reference_sent",
    "v3_send_status",
    "v3_pose_epoch",
    "v3_fire_request",
}

MOTION_NAMES = ("left", "right", "down", "up")
QUAT_AGREEMENT_LIMIT_DEG = 0.2
PRIMARY_MOTION_MIN_DEG = 5.0
CROSS_AXIS_MAX_DEG = 1.0
STILLNESS_MAX_PEAK_TO_PEAK_DEG = 0.5
DEFAULT_STILLNESS_MIN_DURATION_S = 60.0
EPOCH_ZERO_ANGLE_LIMIT_DEG = 0.5
FIRE_OUTPUT_FLAG = 1 << 7
POSE_EPOCH_MISMATCH_FLAG = 1 << 8
NANOSECONDS_PER_SECOND = 1_000_000_000
DEG = 180.0 / math.pi


class AnalysisError(ValueError):
    """The trace cannot safely be interpreted."""


def empty_report() -> dict:
    return {
        "left_ok": False,
        "right_ok": False,
        "down_ok": False,
        "up_ok": False,
        "quaternion_agreement_ok": False,
        "stillness_ok": False,
        "epoch_reset_ok": False,
        "max_quat_angle_error_deg": math.inf,
        "pass": False,
    }


def yaw_pitch_from_quaternion(
    qw: float, qx: float, qy: float, qz: float
) -> tuple[float, float]:
    """Derive yaw / pitch_down exactly as V3AimWorld.publish_attitude."""
    if not all(math.isfinite(v) for v in (qw, qx, qy, qz)):
        raise AnalysisError("non-finite quaternion component")
    forward_x = 1.0 - 2.0 * (qy * qy + qz * qz)
    forward_y = 2.0 * (qx * qy + qw * qz)
    forward_z = 2.0 * (qx * qz - qw * qy)
    horizontal = math.hypot(forward_x, forward_y)
    if not math.isfinite(horizontal) or horizontal < 0.05:
        raise AnalysisError("quaternion near pitch singularity")
    yaw = math.atan2(forward_y, forward_x)
    pitch_down = math.atan2(-forward_z, horizontal)
    if not math.isfinite(yaw) or not math.isfinite(pitch_down):
        raise AnalysisError("non-finite derived yaw/pitch")
    return yaw, pitch_down


def _text(row: dict, key: str) -> str:
    value = row.get(key)
    if value is None or not str(value).strip():
        raise AnalysisError(f"missing value in {key}")
    return str(value).strip()


def _float(row: dict, key: str) -> float:
    try:
        value = float(_text(row, key))
    except ValueError as error:
        raise AnalysisError(f"invalid numeric value in {key}") from error
    if not math.isfinite(value):
        raise AnalysisError(f"non-finite value in {key}")
    return value


def _int(row: dict, key: str) -> int:
    raw = _text(row, key)
    try:
        numeric = Decimal(raw)
    except InvalidOperation as error:
        raise AnalysisError(f"invalid integer value in {key}") from error
    if not numeric.is_finite() or numeric != numeric.to_integral_value():
        raise AnalysisError(f"non-integer value in {key}")
    return int(numeric)


def _timestamp_s(row: dict, key: str) -> float:
    try:
        value = Decimal(_text(row, key))
    except InvalidOperation as error:
        raise AnalysisError(f"invalid timestamp value in {key}") from error
    if not value.is_finite():
        raise AnalysisError(f"non-finite value in {key}")
    nanoseconds = value * NANOSECONDS_PER_SECOND
    integral = nanoseconds.to_integral_value()
    if nanoseconds != integral:
        raise AnalysisError(f"{key} has finer than nanosecond precision")
    return float(value)


def _angle_error_deg(a: float, b: float) -> float:
    return abs(a - b) * DEG


def _peak_to_peak_deg(values: Iterable[float]) -> float:
    values = list(values)
    if not values:
        return math.inf
    return (max(values) - min(values)) * DEG


def _load_rows(path: Path) -> list[dict]:
    try:
        with path.open("r", encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            if reader.fieldnames is None:
                raise AnalysisError("missing CSV header")
            fieldnames = {name.strip() for name in reader.fieldnames}
            missing = REQUIRED_COLUMNS - fieldnames
            if missing:
                raise AnalysisError(
                    "missing required columns: " + ", ".join(sorted(missing))
                )
            rows = list(reader)
    except OSError as error:
        raise AnalysisError(f"unable to read trace: {error}") from error
    if not rows:
        raise AnalysisError("empty trace")
    return rows


def _parse_samples(rows: list[dict]) -> list[dict]:
    samples: list[dict] = []
    previous_time: float | None = None
    previous_sequence: int | None = None
    previous_state: tuple | None = None
    for row in rows:
        valid = _int(row, "v3_state_sample_valid")
        if valid != 1:
            continue
        time_s = _timestamp_s(row, "v3_state_time_s")
        sequence = _int(row, "v3_state_sequence")
        if previous_time is not None:
            if time_s < previous_time or (
                time_s == previous_time and sequence != previous_sequence
            ):
                raise AnalysisError("non-increasing v3_state_time_s")
            if sequence == previous_sequence and time_s != previous_time:
                raise AnalysisError("state sequence reused with changed timestamp")
        previous_time = time_s

        qw = _float(row, "v3_state_qw")
        qx = _float(row, "v3_state_qx")
        qy = _float(row, "v3_state_qy")
        qz = _float(row, "v3_state_qz")
        yaw_actual = _float(row, "v3_yaw_actual_rad")
        pitch_actual = _float(row, "v3_pitch_actual_rad")
        derived_yaw, derived_pitch = yaw_pitch_from_quaternion(qw, qx, qy, qz)

        pose_epoch = _int(row, "v3_state_pose_epoch")
        if not 0 <= pose_epoch <= 65_535:
            raise AnalysisError("v3_state_pose_epoch outside uint16 range")
        status_flags = (
            _int(row, "v3_status_flags")
            if "v3_status_flags" in row and str(row["v3_status_flags"]).strip()
            else 0
        )
        state_identity = (
            sequence, time_s, pose_epoch, qw, qx, qy, qz,
            yaw_actual, pitch_actual, status_flags,
        )
        if sequence == previous_sequence and state_identity != previous_state:
            raise AnalysisError("duplicate state sequence changed payload")
        previous_sequence = sequence
        previous_state = state_identity

        event_new = (
            _int(row, "v3_event_new")
            if "v3_event_new" in row and str(row["v3_event_new"]).strip()
            else 0
        )
        reference_sent = (
            _int(row, "v3_reference_sent")
            if "v3_reference_sent" in row and str(row["v3_reference_sent"]).strip()
            else 0
        )
        send_status = (
            _int(row, "v3_send_status")
            if "v3_send_status" in row and str(row["v3_send_status"]).strip()
            else None
        )
        if event_new not in (0, 1) or reference_sent not in (0, 1):
            raise AnalysisError("invalid v3 transaction flag")
        sent_reference_epoch = None
        if event_new and reference_sent and send_status == 0:
            sent_reference_epoch = _int(row, "v3_pose_epoch")
            if not 0 <= sent_reference_epoch <= 65_535:
                raise AnalysisError("v3_pose_epoch outside uint16 range")

        sample = {
            "time_s": time_s,
            "sequence": sequence,
            "pose_epoch": pose_epoch,
            "qw": qw,
            "qx": qx,
            "qy": qy,
            "qz": qz,
            "yaw_actual_rad": yaw_actual,
            "pitch_actual_rad": pitch_actual,
            "yaw_from_q_rad": derived_yaw,
            "pitch_from_q_rad": derived_pitch,
            "yaw_error_deg": _angle_error_deg(derived_yaw, yaw_actual),
            "pitch_error_deg": _angle_error_deg(derived_pitch, pitch_actual),
            "status_flags": status_flags,
            "sent_reference_epoch": sent_reference_epoch,
        }
        samples.append(sample)
    if not samples:
        raise AnalysisError("no valid state samples")
    return samples


def _select_window(
    samples: list[dict], start_s: float, end_s: float
) -> list[dict]:
    if end_s < start_s:
        raise AnalysisError("segment end before start")
    window = [s for s in samples if start_s <= s["time_s"] <= end_s]
    if not window:
        raise AnalysisError(
            f"no samples in segment window [{start_s}, {end_s}]"
        )
    return window


def _motion_deltas(window: list[dict]) -> tuple[float, float, float, float]:
    yaw0 = window[0]["yaw_actual_rad"]
    pitch0 = window[0]["pitch_actual_rad"]
    delta_yaw = [s["yaw_actual_rad"] - yaw0 for s in window]
    delta_pitch = [s["pitch_actual_rad"] - pitch0 for s in window]
    return (
        max(delta_yaw) * DEG,
        min(delta_yaw) * DEG,
        max(delta_pitch) * DEG,
        min(delta_pitch) * DEG,
    )


def check_motion(window: list[dict], motion: str) -> bool:
    if motion not in MOTION_NAMES:
        raise AnalysisError(f"unknown motion {motion}")
    max_dy, min_dy, max_dp, min_dp = _motion_deltas(window)
    abs_pitch = max(abs(max_dp), abs(min_dp))
    abs_yaw = max(abs(max_dy), abs(min_dy))
    if motion == "left":
        return max_dy > PRIMARY_MOTION_MIN_DEG and abs_pitch < CROSS_AXIS_MAX_DEG
    if motion == "right":
        return min_dy < -PRIMARY_MOTION_MIN_DEG and abs_pitch < CROSS_AXIS_MAX_DEG
    if motion == "down":
        return max_dp > PRIMARY_MOTION_MIN_DEG and abs_yaw < CROSS_AXIS_MAX_DEG
    # up
    return min_dp < -PRIMARY_MOTION_MIN_DEG and abs_yaw < CROSS_AXIS_MAX_DEG


def check_quaternion_agreement(
    samples: list[dict],
) -> tuple[bool, float]:
    max_error = 0.0
    for sample in samples:
        max_error = max(
            max_error, sample["yaw_error_deg"], sample["pitch_error_deg"]
        )
    return max_error <= QUAT_AGREEMENT_LIMIT_DEG, max_error


def check_stillness(
    window: list[dict], *, min_duration_s: float
) -> bool:
    duration = window[-1]["time_s"] - window[0]["time_s"]
    if duration + 1e-9 < min_duration_s:
        return False
    yaw_pp = _peak_to_peak_deg(s["yaw_actual_rad"] for s in window)
    pitch_pp = _peak_to_peak_deg(s["pitch_actual_rad"] for s in window)
    if yaw_pp > STILLNESS_MAX_PEAK_TO_PEAK_DEG:
        return False
    if pitch_pp > STILLNESS_MAX_PEAK_TO_PEAK_DEG:
        return False
    agreement_ok, _ = check_quaternion_agreement(window)
    return agreement_ok


def check_epoch_reset(window: list[dict]) -> bool:
    """Require one re-zero and a sent stale reference followed by EC rejection."""
    if len(window) < 2:
        return False
    old_epoch = window[0]["pose_epoch"]
    new_epoch = (old_epoch + 1) % 65_536
    transitions = [
        index for index in range(1, len(window))
        if window[index]["pose_epoch"] != window[index - 1]["pose_epoch"]
    ]
    if len(transitions) != 1 or window[transitions[0]]["pose_epoch"] != new_epoch:
        return False
    first_new = window[transitions[0]]
    if abs(first_new["yaw_actual_rad"]) * DEG > EPOCH_ZERO_ANGLE_LIMIT_DEG:
        return False
    # A heading reset leaves gravity, physical pitch and roll unchanged. The
    # barrel must be held still across the reset in this calibration segment.
    last_old = window[transitions[0] - 1]
    if abs(first_new["pitch_actual_rad"] - last_old["pitch_actual_rad"]) * DEG > EPOCH_ZERO_ANGLE_LIMIT_DEG:
        return False
    post = window[transitions[0]:]
    if any(s["status_flags"] & FIRE_OUTPUT_FLAG for s in post):
        return False
    for stale_index, sample in enumerate(post):
        if sample["sent_reference_epoch"] != old_epoch:
            continue
        if any(
            response["sequence"] != sample["sequence"]
            and response["status_flags"] & POSE_EPOCH_MISMATCH_FLAG
            for response in post[stale_index + 1:]
        ):
            return True
    return False


def check_attitude(
    trace_path: str | Path,
    *,
    segments: dict[str, tuple[float, float]],
    require_all: bool = True,
    stillness_min_duration_s: float = DEFAULT_STILLNESS_MIN_DURATION_S,
) -> dict:
    """Analyze a motor-disabled attitude capture.

    ``segments`` maps names to inclusive ``[start_s, end_s]`` windows on
    ``v3_state_time_s``. Recognized names: left/right/down/up, stillness,
    epoch_reset.
    """
    if not math.isfinite(stillness_min_duration_s) or stillness_min_duration_s <= 0:
        raise AnalysisError("stillness minimum duration must be finite and positive")
    report = empty_report()
    path = Path(trace_path)
    samples = _parse_samples(_load_rows(path))

    agreement_ok, max_error = check_quaternion_agreement(samples)
    report["quaternion_agreement_ok"] = agreement_ok
    report["max_quat_angle_error_deg"] = float(max_error)

    checked_motions: list[str] = []
    for motion in MOTION_NAMES:
        if motion not in segments:
            continue
        start_s, end_s = segments[motion]
        window = _select_window(samples, start_s, end_s)
        report[f"{motion}_ok"] = check_motion(window, motion)
        checked_motions.append(motion)

    if "stillness" in segments:
        start_s, end_s = segments["stillness"]
        window = _select_window(samples, start_s, end_s)
        report["stillness_ok"] = check_stillness(
            window,
            min_duration_s=(
                max(stillness_min_duration_s, DEFAULT_STILLNESS_MIN_DURATION_S)
                if require_all else stillness_min_duration_s
            ),
        )

    if "epoch_reset" in segments:
        start_s, end_s = segments["epoch_reset"]
        window = _select_window(samples, start_s, end_s)
        report["epoch_reset_ok"] = check_epoch_reset(window)

    if require_all:
        required_ok = (
            all(report[f"{name}_ok"] for name in MOTION_NAMES)
            and report["quaternion_agreement_ok"]
            and report["stillness_ok"]
            and report["epoch_reset_ok"]
        )
        # When require_all, every motion + stillness + epoch_reset must be
        # present in segments; missing ones remain False from empty_report.
        for name in (*MOTION_NAMES, "stillness", "epoch_reset"):
            if name not in segments:
                required_ok = False
        report["pass"] = required_ok
    else:
        relevant = [report["quaternion_agreement_ok"]]
        for name in MOTION_NAMES:
            if name in segments:
                relevant.append(report[f"{name}_ok"])
        if "stillness" in segments:
            relevant.append(report["stillness_ok"])
        if "epoch_reset" in segments:
            relevant.append(report["epoch_reset_ok"])
        report["pass"] = all(relevant) if relevant else False

    if tuple(report) != REPORT_KEYS:
        # Keep key order stable for operators / golden tests.
        ordered = {key: report[key] for key in REPORT_KEYS}
        return ordered
    return report


def _parse_segment(text: str) -> tuple[float, float]:
    if ":" not in text:
        raise argparse.ArgumentTypeError(
            "segment must be start:end seconds, e.g. 10:20"
        )
    left, right = text.split(":", 1)
    try:
        start = float(left)
        end = float(right)
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error
    if end < start:
        raise argparse.ArgumentTypeError("segment end before start")
    return start, end


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Check v3 gun-frame attitude signs and mounting readiness."
    )
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--output", type=Path, help="Write JSON report atomically.")
    parser.add_argument("--left", type=_parse_segment)
    parser.add_argument("--right", type=_parse_segment)
    parser.add_argument("--down", type=_parse_segment)
    parser.add_argument("--up", type=_parse_segment)
    parser.add_argument("--stillness", type=_parse_segment)
    parser.add_argument("--epoch-reset", type=_parse_segment)
    parser.add_argument(
        "--stillness-min-duration-s",
        type=float,
        default=DEFAULT_STILLNESS_MIN_DURATION_S,
    )
    parser.add_argument(
        "--partial",
        action="store_true",
        help="Do not require every motion/stillness/epoch segment.",
    )
    args = parser.parse_args(argv)

    segments: dict[str, tuple[float, float]] = {}
    for name in (*MOTION_NAMES, "stillness"):
        value = getattr(args, name)
        if value is not None:
            segments[name] = value
    if args.epoch_reset is not None:
        segments["epoch_reset"] = args.epoch_reset
    if not segments:
        print("error: provide at least one segment window", file=sys.stderr)
        return 2

    try:
        report = check_attitude(
            args.trace,
            segments=segments,
            require_all=not args.partial,
            stillness_min_duration_s=args.stillness_min_duration_s,
        )
    except AnalysisError as error:
        print(f"error: {error}", file=sys.stderr)
        fail = empty_report()
        if args.output is not None:
            _write_json(args.output, fail)
        return 2

    if args.output is not None:
        _write_json(args.output, report)
    print(json.dumps(report, indent=2, sort_keys=False))
    return 0 if report["pass"] else 1


def _write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(payload, indent=2, sort_keys=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


if __name__ == "__main__":
    sys.exit(main())
