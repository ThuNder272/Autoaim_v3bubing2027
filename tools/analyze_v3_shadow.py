#!/usr/bin/env python3
"""Fail-closed acceptance analyzer for a v3 hardware shadow trace."""

from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import sys
from decimal import Decimal, InvalidOperation
from pathlib import Path
from typing import Iterable


REPORT_KEYS = (
    "duration_s",
    "state_rate_hz",
    "max_state_gap_ms",
    "crc_error_delta",
    "drop_delta",
    "epoch_mismatch_count",
    "quaternion_invalid_count",
    "clock_offset_jitter_ms",
    "shadow_fire_output_count",
    "pass",
)

REQUIRED_COLUMNS = {
    "status",
    "v3_event_new",
    "v3_transaction_sequence",
    "v3_dropped_events_total",
    "v3_send_status",
    "v3_reference_sent",
    "v3_control_enable",
    "v3_fire_request",
    "v3_pose_epoch",
    "v3_state_sample_valid",
    "v3_state_sequence",
    "v3_state_time_s",
    "v3_state_pose_epoch",
    "v3_state_qw",
    "v3_state_qx",
    "v3_state_qy",
    "v3_state_qz",
    "v3_state_raw_q_norm",
    "v3_status_flags",
    "v3_telemetry_valid",
    "v3_telemetry_sequence",
    "v3_telemetry_time_s",
    "v3_rx_crc_error_count",
    "v3_rx_drop_count",
    "v3_link_crc_errors_total",
    "v3_link_invalid_quaternion_frames_total",
    "v3_link_duplicate_state_frames_total",
    "v3_link_reordered_state_frames_total",
    "v3_link_decode_invalid_state_frames_total",
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_unsafe_rejected_state_frames_total",
    "v3_link_state_frames_total",
    "v3_link_telemetry_frames_total",
    "v3_clock_offset_us",
    "v3_clock_sync_valid",
    "v3_trace_complete",
}

WARMUP_S = 30.0
NANOSECONDS_PER_SECOND = 1_000_000_000
QUATERNION_NORM_TOLERANCE = 1e-3
FIRE_OUTPUT_FLAG = 1 << 7
POSE_EPOCH_MISMATCH_FLAG = 1 << 8
COUNTER_MODULUS = 1 << 16
TELEMETRY_WINDOW_NS = 10 * NANOSECONDS_PER_SECOND
TELEMETRY_WINDOW_STEP_NS = NANOSECONDS_PER_SECOND
TELEMETRY_MIN_PER_WINDOW = 180
LINK_COUNTER_COLUMNS = (
    "v3_link_crc_errors_total",
    "v3_link_invalid_quaternion_frames_total",
    "v3_link_duplicate_state_frames_total",
    "v3_link_reordered_state_frames_total",
    "v3_link_decode_invalid_state_frames_total",
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_unsafe_rejected_state_frames_total",
    "v3_link_state_frames_total",
    "v3_link_telemetry_frames_total",
)


class AnalysisError(ValueError):
    """The trace cannot safely be interpreted."""


def empty_report() -> dict:
    return {
        "duration_s": 0.0,
        "state_rate_hz": 0.0,
        "max_state_gap_ms": 0.0,
        "crc_error_delta": 0,
        "drop_delta": 0,
        "epoch_mismatch_count": 0,
        "quaternion_invalid_count": 0,
        "clock_offset_jitter_ms": 0.0,
        "shadow_fire_output_count": 0,
        "pass": False,
    }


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


def _timestamp_ns(row: dict, key: str) -> int:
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
    return int(integral)


def _int(row: dict, key: str, minimum: int = 0, maximum: int | None = None) -> int:
    raw = _text(row, key)
    try:
        numeric = Decimal(raw)
    except InvalidOperation as error:
        raise AnalysisError(f"invalid integer value in {key}") from error
    if not numeric.is_finite() or numeric != numeric.to_integral_value():
        raise AnalysisError(f"invalid integer value in {key}")
    value = int(numeric)
    if value < minimum or (maximum is not None and value > maximum):
        raise AnalysisError(f"out-of-range value in {key}")
    return value


def _bool(row: dict, key: str) -> bool:
    raw = _text(row, key).lower()
    if raw in {"1", "true"}:
        return True
    if raw in {"0", "false"}:
        return False
    raise AnalysisError(f"invalid boolean value in {key}")


def _counter_delta(first: int, last: int) -> int:
    return (last - first) % COUNTER_MODULUS


def _read_rows(path: Path) -> tuple[list[str], Iterable[dict]]:
    try:
        stream = path.open("r", newline="", encoding="utf-8")
    except OSError as error:
        raise AnalysisError(f"cannot open trace: {error}") from error
    reader = csv.DictReader(stream, strict=True)
    if reader.fieldnames is None:
        stream.close()
        raise AnalysisError("trace has no CSV header")
    fieldnames = [name.strip() for name in reader.fieldnames]
    if len(fieldnames) != len(set(fieldnames)):
        stream.close()
        raise AnalysisError("trace has duplicate CSV columns")
    missing = sorted(REQUIRED_COLUMNS - set(fieldnames))
    if missing:
        stream.close()
        raise AnalysisError("missing columns: " + ", ".join(missing))

    def rows() -> Iterable[dict]:
        try:
            for row in reader:
                if None in row:
                    raise AnalysisError("row has more values than the header")
                yield row
        finally:
            stream.close()

    return fieldnames, rows()


def _analyze_trace(path: Path) -> dict:
    _fieldnames, rows = _read_rows(path)
    event_count = 0
    sent_reference_count = 0
    state_times_ns: list[int] = []
    state_epochs: set[int] = set()
    reference_epochs: set[int] = set()
    offset_samples: list[tuple[int, float]] = []
    clock_sync_lost_after_warmup = False
    telemetry_samples: list[tuple[int, int]] = []
    telemetry_times_ns: list[int] = []
    epoch_mismatch_count = 0
    quaternion_invalid_count = 0
    shadow_fire_output_count = 0
    last_state_identity: tuple | None = None
    last_telemetry_identity: tuple | None = None
    completion_seen = False
    last_transaction_sequence = 0
    last_link_counters = {key: 0 for key in LINK_COUNTER_COLUMNS}
    final_state_frames: int | None = None
    final_telemetry_frames: int | None = None

    for row in rows:
        if any(value is None for value in row.values()):
            raise AnalysisError("row has fewer values than the header")
        if completion_seen:
            raise AnalysisError("rows follow the clean-shutdown marker")
        event_new = _bool(row, "v3_event_new")
        complete = _bool(row, "v3_trace_complete")
        if not event_new:
            if (_int(row, "v3_transaction_sequence") != 0
                    or _int(row, "v3_dropped_events_total") != 0
                    or _int(row, "v3_send_status", minimum=-1) != -1
                    or _bool(row, "v3_reference_sent")
                    or _bool(row, "v3_control_enable")
                    or _bool(row, "v3_fire_request")
                    or _bool(row, "v3_state_sample_valid")
                    or _int(row, "v3_status_flags", maximum=65_535) != 0
                    or _int(row, "v3_state_sequence") != 0
                    or _int(row, "v3_state_pose_epoch") != 0
                    or _bool(row, "v3_telemetry_valid")
                    or _int(row, "v3_telemetry_sequence") != 0
                    or _int(row, "v3_rx_crc_error_count") != 0
                    or _int(row, "v3_rx_drop_count") != 0
                    or _bool(row, "v3_clock_sync_valid")):
                raise AnalysisError("non-event row contains v3 transaction data")
            if not complete and any(_int(row, key) != 0 for key in LINK_COUNTER_COLUMNS):
                raise AnalysisError("ordinary row contains v3 link counters")
        if complete:
            if event_new:
                raise AnalysisError("completion marker is a transaction event")
            if _text(row, "status") != "SHUTDOWN_COMPLETE":
                raise AnalysisError("invalid clean-shutdown marker")
            marker_counters = {key: _int(row, key) for key in LINK_COUNTER_COLUMNS}
            if any(marker_counters[key] < last_link_counters[key] for key in LINK_COUNTER_COLUMNS):
                raise AnalysisError("completion counters moved backwards")
            last_link_counters = marker_counters
            final_state_frames = marker_counters["v3_link_state_frames_total"]
            final_telemetry_frames = marker_counters["v3_link_telemetry_frames_total"]
            completion_seen = True
            continue
        if not event_new:
            if _text(row, "status") == "SHUTDOWN_COMPLETE":
                raise AnalysisError("shutdown status without completion marker")
            continue
        if _text(row, "status") == "SHUTDOWN_COMPLETE":
            raise AnalysisError("transaction has shutdown completion status")
        transaction_sequence = _int(row, "v3_transaction_sequence", minimum=1)
        if transaction_sequence != last_transaction_sequence + 1:
            raise AnalysisError("missing or reordered v3 transaction event")
        last_transaction_sequence = transaction_sequence
        if _int(row, "v3_dropped_events_total") != 0:
            raise AnalysisError("v3 publisher dropped transaction events")
        link_counters = {key: _int(row, key) for key in LINK_COUNTER_COLUMNS}
        if any(link_counters[key] < last_link_counters[key] for key in LINK_COUNTER_COLUMNS):
            raise AnalysisError("v3 link counter moved backwards")
        last_link_counters = link_counters
        event_count += 1
        send_status = _int(row, "v3_send_status", maximum=3)
        reference_sent = _bool(row, "v3_reference_sent")
        if reference_sent != (send_status == 0):
            raise AnalysisError("v3 send status contradicts reference_sent")
        state_valid = _bool(row, "v3_state_sample_valid")
        telemetry_valid = _bool(row, "v3_telemetry_valid")
        unsafe_output = _bool(row, "v3_control_enable") or _bool(row, "v3_fire_request")

        reference_epoch: int | None = None
        if reference_sent:
            sent_reference_count += 1
            reference_epoch = _int(row, "v3_pose_epoch", maximum=65_535)
            reference_epochs.add(reference_epoch)

        state_is_new = False
        if state_valid:
            sequence = _int(row, "v3_state_sequence", maximum=65_535)
            state_time_ns = _timestamp_ns(row, "v3_state_time_s")
            state_epoch = _int(row, "v3_state_pose_epoch", maximum=65_535)
            quaternion = tuple(
                _float(row, key)
                for key in ("v3_state_qw", "v3_state_qx", "v3_state_qy", "v3_state_qz")
            )
            raw_quaternion_norm = _float(row, "v3_state_raw_q_norm")
            status_flags = _int(row, "v3_status_flags", maximum=65_535)
            identity = (
                sequence, state_time_ns, state_epoch, quaternion,
                raw_quaternion_norm, status_flags,
            )

            if last_state_identity is None:
                state_is_new = True
            elif sequence == last_state_identity[0]:
                if identity != last_state_identity:
                    raise AnalysisError("duplicate state sequence changed payload")
            else:
                sequence_delta = (sequence - last_state_identity[0]) % COUNTER_MODULUS
                if sequence_delta != 1:
                    raise AnalysisError("missing or reordered state sequence")
                if state_time_ns <= last_state_identity[1]:
                    raise AnalysisError("non-monotonic state timestamp")
                state_is_new = True

            if state_is_new:
                last_state_identity = identity
                state_times_ns.append(state_time_ns)
                state_epochs.add(state_epoch)
                quaternion_norm = math.sqrt(sum(component * component for component in quaternion))
                if (abs(quaternion_norm - 1.0) > QUATERNION_NORM_TOLERANCE
                        or abs(raw_quaternion_norm - 1.0) > QUATERNION_NORM_TOLERANCE):
                    quaternion_invalid_count += 1

            mismatch = (
                status_flags & POSE_EPOCH_MISMATCH_FLAG
                or (reference_epoch is not None and reference_epoch != state_epoch)
            )
            if mismatch:
                epoch_mismatch_count += 1
            if status_flags & FIRE_OUTPUT_FLAG:
                unsafe_output = True
            offset_samples.append((state_time_ns, _float(row, "v3_clock_offset_us")))
            if (state_time_ns >= state_times_ns[0] + int(WARMUP_S * NANOSECONDS_PER_SECOND)
                    and not _bool(row, "v3_clock_sync_valid")):
                clock_sync_lost_after_warmup = True

        if telemetry_valid:
            telemetry_sequence = _int(row, "v3_telemetry_sequence", maximum=65_535)
            telemetry_time_ns = _timestamp_ns(row, "v3_telemetry_time_s")
            telemetry_counters = (
                _int(row, "v3_rx_crc_error_count", maximum=65_535),
                _int(row, "v3_rx_drop_count", maximum=65_535),
            )
            telemetry_identity = (telemetry_sequence, telemetry_time_ns, telemetry_counters)
            if last_telemetry_identity is None:
                telemetry_is_new = True
            elif telemetry_sequence == last_telemetry_identity[0]:
                if telemetry_identity != last_telemetry_identity:
                    raise AnalysisError("duplicate telemetry sequence changed payload")
                telemetry_is_new = False
            else:
                if (telemetry_sequence - last_telemetry_identity[0]) % COUNTER_MODULUS != 1:
                    raise AnalysisError("missing or reordered telemetry sequence")
                if telemetry_time_ns <= last_telemetry_identity[1]:
                    raise AnalysisError("non-monotonic telemetry timestamp")
                telemetry_is_new = True
            if telemetry_is_new:
                last_telemetry_identity = telemetry_identity
                telemetry_times_ns.append(telemetry_time_ns)
                telemetry_samples.append(telemetry_counters)
        if unsafe_output:
            shadow_fire_output_count += 1

    if event_count == 0:
        raise AnalysisError("trace has no v3 transaction events")
    if not completion_seen:
        raise AnalysisError("trace has no clean-shutdown marker")
    if sent_reference_count == 0:
        raise AnalysisError("trace has no successfully sent shadow references")
    if len(state_times_ns) < 2:
        raise AnalysisError("trace has fewer than two distinct state samples")
    if len(telemetry_samples) < 2:
        raise AnalysisError("trace has fewer than two distinct telemetry samples")
    if (final_state_frames != len(state_times_ns)
            or final_telemetry_frames != len(telemetry_times_ns)):
        raise AnalysisError("received state or telemetry frames are missing from trace")

    duration_ns = state_times_ns[-1] - state_times_ns[0]
    if duration_ns <= 0:
        raise AnalysisError("state duration is not positive")
    gaps_ns = [
        state_times_ns[index] - state_times_ns[index - 1]
        for index in range(1, len(state_times_ns))
    ]
    if any(gap <= 0 for gap in gaps_ns):
        raise AnalysisError("non-monotonic state timestamp")

    post_warmup_offsets = [
        offset
        for state_time_ns, offset in offset_samples
        if state_time_ns
        >= state_times_ns[0] + int(WARMUP_S * NANOSECONDS_PER_SECOND)
    ]
    if len(post_warmup_offsets) < 2:
        raise AnalysisError("fewer than two clock-offset samples after warm-up")

    duration_s = duration_ns / NANOSECONDS_PER_SECOND
    state_rate_hz = (len(state_times_ns) - 1) / duration_s
    telemetry_rate_hz = (len(telemetry_times_ns) - 1) / duration_s
    telemetry_gaps_ns = [
        current - previous
        for previous, current in zip(telemetry_times_ns, telemetry_times_ns[1:])
    ]
    telemetry_live = (
        18.0 <= telemetry_rate_hz <= 22.0
        and max(telemetry_gaps_ns) < 150_000_000
        and abs(telemetry_times_ns[0] - state_times_ns[0]) < 150_000_000
        and abs(state_times_ns[-1] - telemetry_times_ns[-1]) < 150_000_000
    )
    max_gap_ns = max(gaps_ns)
    max_state_gap_ms = max_gap_ns / 1_000_000.0
    crc_error_delta = last_link_counters["v3_link_crc_errors_total"] + sum(
        _counter_delta(previous[0], current[0])
        for previous, current in zip(telemetry_samples, telemetry_samples[1:])
    )
    drop_delta = sum(
        _counter_delta(previous[1], current[1])
        for previous, current in zip(telemetry_samples, telemetry_samples[1:])
    )
    clock_offset_jitter_ms = (
        max(post_warmup_offsets) - min(post_warmup_offsets)
    ) / 1000.0
    mixed_epoch = len(state_epochs) != 1 or len(reference_epochs) != 1
    quaternion_invalid_count = max(
        quaternion_invalid_count,
        last_link_counters["v3_link_invalid_quaternion_frames_total"],
    )
    rejected_state_count = sum(last_link_counters[key] for key in (
        "v3_link_duplicate_state_frames_total",
        "v3_link_reordered_state_frames_total",
        "v3_link_decode_invalid_state_frames_total",
        "v3_link_post_lock_unsynced_state_frames_total",
        "v3_link_unsafe_rejected_state_frames_total",
    ))
    rolling_telemetry_live = all(
        bisect.bisect_left(telemetry_times_ns, start + TELEMETRY_WINDOW_NS)
        - bisect.bisect_left(telemetry_times_ns, start) >= TELEMETRY_MIN_PER_WINDOW
        for start in range(
            state_times_ns[0], state_times_ns[-1] - TELEMETRY_WINDOW_NS + 1,
            TELEMETRY_WINDOW_STEP_NS,
        )
    )

    passed = (
        duration_s >= 600.0
        and 95.0 <= state_rate_hz <= 105.0
        and telemetry_live
        and rolling_telemetry_live
        and rejected_state_count == 0
        and max_gap_ns < 30_000_000
        and crc_error_delta == 0
        and epoch_mismatch_count == 0
        and quaternion_invalid_count == 0
        and clock_offset_jitter_ms < 1.0
        and not clock_sync_lost_after_warmup
        and shadow_fire_output_count == 0
        and not mixed_epoch
    )
    return {
        "duration_s": float(duration_s),
        "state_rate_hz": float(state_rate_hz),
        "max_state_gap_ms": float(max_state_gap_ms),
        "crc_error_delta": int(crc_error_delta),
        "drop_delta": int(drop_delta),
        "epoch_mismatch_count": int(epoch_mismatch_count),
        "quaternion_invalid_count": int(quaternion_invalid_count),
        "clock_offset_jitter_ms": float(clock_offset_jitter_ms),
        "shadow_fire_output_count": int(shadow_fire_output_count),
        "pass": bool(passed),
    }


def analyze_trace(path: Path | str) -> dict:
    """Return a stable fail-closed report for one frame-trace CSV."""
    try:
        return _analyze_trace(Path(path))
    except (AnalysisError, csv.Error, OSError, UnicodeError):
        return empty_report()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", type=Path, required=True, help="v3 frame trace CSV")
    parser.add_argument("--output", type=Path, required=True, help="JSON report path")
    args = parser.parse_args()

    try:
        report = _analyze_trace(args.trace)
        error_message = ""
    except (AnalysisError, csv.Error, OSError, UnicodeError) as error:
        report = empty_report()
        error_message = str(error)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    temporary = args.output.with_suffix(args.output.suffix + ".tmp")
    temporary.write_text(
        json.dumps(report, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(args.output)
    print(json.dumps(report, sort_keys=False, allow_nan=False))
    if error_message:
        print(f"shadow trace rejected: {error_message}", file=sys.stderr)
        return 2
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
