#!/usr/bin/env python3
"""Offline, sampled v3 trace acceptance; never certifies physical readiness.

Angles are radians in CSV and degrees in reports. Pitch is down-positive.
Lag/gain use host-receive-time samples, not reconstructed EC control ticks.
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import statistics
import sys
from pathlib import Path

DEG = 180 / math.pi
FAULT_MASK = sum(1 << bit for bit in (4, 8, 9, 10, 11, 12))
FIRE_UNSAFE_MASK = FAULT_MASK | (1 << 5) | (1 << 6)
LINK_COUNTERS = (
    "v3_link_crc_errors_total", "v3_link_unsafe_rejected_state_frames_total",
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_duplicate_state_frames_total", "v3_link_reordered_state_frames_total",
    "v3_link_decode_invalid_state_frames_total", "v3_link_invalid_quaternion_frames_total",
    "v3_dropped_events_total",
)
REQUIRED = set(LINK_COUNTERS) | {
    "v3_event_new", "v3_transaction_sequence", "v3_reference_sent", "v3_target_valid",
    "v3_control_enable", "v3_fire_request", "v3_pose_epoch", "v3_state_pose_epoch",
    "v3_state_sample_valid", "v3_state_sequence", "v3_state_time_s", "v3_status_flags",
    "v3_yaw_ref_rad", "v3_pitch_ref_rad", "v3_yaw_actual_rad", "v3_pitch_actual_rad",
    "v3_pitch_evidence_valid", "v3_aim_planar_range_m", "v3_aim_world_z_m",
    "v3_aim_ballistic_pitch_down_rad", "v3_telemetry_valid", "v3_telemetry_sequence",
    "v3_telemetry_time_s", "v3_control_loop_dt_max_us", "v3_yaw_saturation_count",
    "v3_pitch_saturation_count", "v3_rx_crc_error_count", "v3_rx_drop_count",
    "v3_clock_sync_valid", "v3_trace_complete",
    "v3_link_state_frames_total", "v3_link_telemetry_frames_total",
}


class AnalysisError(ValueError):
    """Evidence is missing, malformed, or ambiguous."""


def number(row, key):
    try:
        value = float(row[key])
    except (ValueError, TypeError, KeyError) as error:
        raise AnalysisError(f"invalid or missing {key}") from error
    if not math.isfinite(value):
        raise AnalysisError(f"non-finite {key}")
    return value


def integer(row, key, maximum=None):
    value = number(row, key)
    if value < 0 or value != int(value) or (maximum is not None and value > maximum):
        raise AnalysisError(f"invalid integer {key}")
    return int(value)


def boolean(row, key):
    value = integer(row, key)
    if value not in (0, 1):
        raise AnalysisError(f"invalid boolean {key}")
    return bool(value)


def percentile(values, fraction):
    values = sorted(values)
    x = (len(values) - 1) * fraction
    lo, hi = math.floor(x), math.ceil(x)
    return values[lo] + (values[hi] - values[lo]) * (x - lo)


def unwrap(values):
    result = [values[0]]
    for left, right in zip(values, values[1:]):
        result.append(result[-1] + math.remainder(right - left, 360))
    return result


def fit(x, y):
    mx, my = statistics.mean(x), statistics.mean(y)
    variance = sum((v - mx) ** 2 for v in x)
    if variance < 1e-9:
        return None
    gain = sum((a - mx) * (b - my) for a, b in zip(x, y)) / variance
    residual = statistics.mean((b - my - gain * (a - mx)) ** 2 for a, b in zip(x, y))
    return gain, residual


def axis_metrics(states, axis):
    ref = unwrap([s[axis + "_ref"] for s in states])
    actual = unwrap([s[axis + "_actual"] for s in states])
    actual = [v + 360 * round((ref[0] - actual[0]) / 360) for v in actual]
    errors = [abs(math.remainder(a - r, 360)) for a, r in zip(actual, ref)]
    span = max(ref) - min(ref)
    gain = lag = overshoot = None
    if span >= .25:
        times = [s["time"] for s in states]
        # Fixed common support prevents a larger lag from winning by discarding
        # difficult samples. Positive lag means actual follows earlier reference.
        support = [i for i, t in enumerate(times) if t >= times[0] + .5]
        best = None
        for ticks in range(51):
            delay = ticks / 100
            x, y = [], []
            for i in support:
                at = times[i] - delay
                j = min(max(bisect.bisect_right(times, at) - 1, 0), len(times) - 2)
                fraction = (at - times[j]) / (times[j + 1] - times[j])
                x.append(ref[j] + fraction * (ref[j + 1] - ref[j]))
                y.append(actual[i])
            fitted = fit(x, y)
            if fitted is not None and fitted[0] > 0:
                candidate = (fitted[1], delay, fitted[0])
                if best is None or candidate[0] < best[0] - 1e-12:
                    best = candidate
        if best is not None:
            _, lag, gain = best
        overshoot = max(0, max(actual) - max(ref), min(ref) - min(actual)) / span * 100
    return dict(rms_error_deg=math.sqrt(statistics.mean(v * v for v in errors)),
                p95_error_deg=percentile(errors, .95), max_error_deg=max(errors),
                mean_signed_error_deg=statistics.mean(math.remainder(a-r, 360)
                                                     for a, r in zip(actual, ref)),
                reference_span_deg=span, gain=gain, lag_s=lag,
                overshoot_percent=overshoot)


def distinct(samples, sample, label):
    if samples:
        previous = samples[-1]
        delta = (sample["sequence"] - previous["sequence"]) % 65536
        if delta == 0:
            if sample != previous:
                raise AnalysisError(f"changed duplicate {label}")
            return None
        if delta >= 32768:
            raise AnalysisError(f"reordered {label}")
        if sample["time"] <= previous["time"]:
            raise AnalysisError(f"non-increasing {label} time")
    else:
        delta = 1
    samples.append(sample)
    return delta - 1


def counter_growth(samples, key):
    return sum((b[key] - a[key]) % 65536 for a, b in zip(samples, samples[1:]))


def analyze_trace(path, *, profile="horizontal"):
    if profile not in ("horizontal", "moving", "fixed", "replay"):
        raise AnalysisError("unknown profile")
    try:
        with Path(path).open(newline="", encoding="utf-8") as stream:
            reader = csv.DictReader(stream, strict=True)
            if not reader.fieldnames or len(reader.fieldnames) != len(set(reader.fieldnames)):
                raise AnalysisError("missing or duplicate header")
            missing = REQUIRED - set(reader.fieldnames)
            if missing:
                raise AnalysisError("missing columns: " + ", ".join(sorted(missing)))
            rows = list(reader)
    except OSError as error:
        raise AnalysisError(f"cannot open trace: {error}") from error
    if not rows:
        raise AnalysisError("empty trace")
    states, selected, telemetry, pitch = [], [], [], []
    counts = dict(watchdog_samples=0, epoch_fault_samples=0, fire_request_events=0,
                  fire_output_samples=0, unsafe_fire_output_samples=0,
                  fault_status_samples=0, state_sequence_drops=0,
                  telemetry_sequence_drops=0, transaction_drops=0, unsynced_events=0)
    last_transaction = 0
    epoch = None
    previous_counters = dict.fromkeys(LINK_COUNTERS, 0)
    complete = False
    for index, row in enumerate(rows):
        if None in row or any(value is None for value in row.values()):
            raise AnalysisError("missing fields or CSV row width differs from header")
        if boolean(row, "v3_trace_complete"):
            if index != len(rows) - 1 or boolean(row, "v3_event_new"):
                raise AnalysisError("invalid complete marker")
            complete = True
            # Final cumulative link counts must not hide a rejected tail frame.
            for key in LINK_COUNTERS:
                previous_counters[key] = max(previous_counters[key], integer(row, key))
            continue
        if not boolean(row, "v3_event_new"):
            if integer(row, "v3_status_flags"):
                raise AnalysisError("status outside an event")
            continue
        transaction = integer(row, "v3_transaction_sequence")
        if transaction <= last_transaction:
            raise AnalysisError("non-increasing transaction sequence")
        counts["transaction_drops"] += transaction - last_transaction - 1
        last_transaction = transaction
        for key in LINK_COUNTERS:
            value = integer(row, key)
            if value < previous_counters[key]:
                raise AnalysisError(f"counter reset: {key}")
            previous_counters[key] = value
        sent = boolean(row, "v3_reference_sent")
        sync = boolean(row, "v3_clock_sync_valid")
        fire = boolean(row, "v3_fire_request")
        control = boolean(row, "v3_control_enable")
        target = boolean(row, "v3_target_valid")
        if sent:
            counts["fire_request_events"] += fire
            counts["unsynced_events"] += not sync
        if boolean(row, "v3_telemetry_valid"):
            tele = dict(sequence=integer(row, "v3_telemetry_sequence", 65535),
                        time=number(row, "v3_telemetry_time_s"))
            for key in ("v3_control_loop_dt_max_us", "v3_yaw_saturation_count",
                        "v3_pitch_saturation_count", "v3_rx_crc_error_count", "v3_rx_drop_count"):
                tele[key] = integer(row, key, 65535)
            if tele["v3_control_loop_dt_max_us"] == 0:
                raise AnalysisError("invalid control period")
            gap = distinct(telemetry, tele, "telemetry")
            if gap is not None:
                counts["telemetry_sequence_drops"] += gap
        if not boolean(row, "v3_state_sample_valid"):
            continue
        state_epoch = integer(row, "v3_state_pose_epoch", 65535)
        if epoch is not None and epoch != state_epoch:
            raise AnalysisError("mixed state epoch")
        epoch = state_epoch
        if sent and integer(row, "v3_pose_epoch", 65535) != epoch:
            raise AnalysisError("reference/state epoch mismatch")
        status = integer(row, "v3_status_flags", 0x1FFF)
        state = dict(sequence=integer(row, "v3_state_sequence", 65535),
                     time=number(row, "v3_state_time_s"), status=status,
                     yaw_actual=number(row, "v3_yaw_actual_rad") * DEG,
                     pitch_actual=number(row, "v3_pitch_actual_rad") * DEG)
        gap = distinct(states, state, "state")
        if gap is not None:
            counts["state_sequence_drops"] += gap
            output = bool(status & (1 << 7))
            unsafe = bool(status & FIRE_UNSAFE_MASK) or status & 0x0F != 0x0F
            counts["watchdog_samples"] += bool(status & (1 << 4))
            counts["epoch_fault_samples"] += bool(status & (1 << 8))
            counts["fault_status_samples"] += bool(status & FAULT_MASK)
            counts["fire_output_samples"] += output
            counts["unsafe_fire_output_samples"] += output and unsafe
        if sent and target:
            if not boolean(row, "v3_pitch_evidence_valid"):
                raise AnalysisError("missing selected pitch evidence")
            distance = number(row, "v3_aim_planar_range_m")
            if distance <= 1e-6:
                raise AnalysisError("invalid planar range")
            pitch.append(dict(ref=number(row, "v3_pitch_ref_rad"),
                              z=number(row, "v3_aim_world_z_m"), distance=distance,
                              ballistic=number(row, "v3_aim_ballistic_pitch_down_rad")))
            if gap is not None:
                selected.append(dict(state, yaw_ref=number(row, "v3_yaw_ref_rad") * DEG,
                                     pitch_ref=number(row, "v3_pitch_ref_rad") * DEG,
                                     control=control))
    if not complete:
        raise AnalysisError("trace lacks clean complete marker")
    if len(selected) < 100 or len(telemetry) < 4 or selected[-1]["time"] - selected[0]["time"] < 1:
        raise AnalysisError("insufficient distinct tracking evidence (100 samples and 1 second)")
    axes = {axis: axis_metrics(selected, axis) for axis in ("yaw", "pitch")}
    if profile == "horizontal" and axes["yaw"]["reference_span_deg"] < 1:
        raise AnalysisError("horizontal test needs at least one degree yaw excitation")
    if profile in ("moving", "replay") and max(a["reference_span_deg"] for a in axes.values()) < 1:
        raise AnalysisError("moving test needs at least one degree excitation")
    initial = pitch[0]
    z0, d0 = initial["z"], initial["distance"]
    residuals, range_parts, z_parts = [], [], []
    for point in pitch:
        # Exact telescoping split: range changes evaluated at baseline height,
        # then vertical-state changes evaluated at current range. No linear fit
        # against the command, so a drifting command cannot explain itself.
        range_part = (point["ballistic"] - initial["ballistic"]
                      - math.atan2(z0, point["distance"]) + math.atan2(z0, d0))
        vertical_part = -math.atan2(point["z"], point["distance"]) + math.atan2(z0, point["distance"])
        residuals.append((point["ref"] - initial["ref"] - range_part - vertical_part) * DEG)
        range_parts.append(range_part * DEG)
        z_parts.append(vertical_part * DEG)
    decomposition = dict(ballistic_and_range_delta_deg=range_parts[-1],
                         vertical_state_delta_deg=z_parts[-1],
                         unexplained_delta_deg=residuals[-1],
                         unexplained_drift_deg=max(residuals) - min(residuals),
                         world_z_span_m=max(p["z"] for p in pitch) - min(p["z"] for p in pitch),
                         planar_range_span_m=max(p["distance"] for p in pitch) - min(p["distance"] for p in pitch))
    duration = telemetry[-1]["time"] - telemetry[0]["time"]
    ticks = duration * 1e6 / max(p["v3_control_loop_dt_max_us"] for p in telemetry)
    saturation = {axis: counter_growth(telemetry, f"v3_{axis}_saturation_count") / ticks
                  for axis in ("yaw", "pitch")}
    if max(saturation.values()) > 1:
        raise AnalysisError("saturation counter exceeds conservative tick bound")
    counts["crc_faults"] = (telemetry[0]["v3_rx_crc_error_count"]
                            + counter_growth(telemetry, "v3_rx_crc_error_count")
                            + previous_counters["v3_link_crc_errors_total"])
    counts["ec_drops"] = telemetry[0]["v3_rx_drop_count"] + counter_growth(telemetry, "v3_rx_drop_count")
    counts["publisher_dropped_events"] = previous_counters["v3_dropped_events_total"]
    counts["rejected_or_duplicate_state_frames"] = sum(previous_counters[key] for key in LINK_COUNTERS
                                                     if key not in ("v3_link_crc_errors_total", "v3_dropped_events_total"))
    state_duration = states[-1]["time"] - states[0]["time"]
    timing = dict(state_rate_hz=(len(states) - 1) / state_duration,
                  telemetry_rate_hz=(len(telemetry) - 1) / duration,
                  max_state_gap_ms=max(b["time"] - a["time"] for a, b in zip(states, states[1:])) * 1000,
                  max_telemetry_gap_ms=max(b["time"] - a["time"] for a, b in zip(telemetry, telemetry[1:])) * 1000)
    criteria = {}
    for axis, metrics in axes.items():
        criteria[axis + "_error"] = metrics["max_error_deg"] <= .5 if profile == "fixed" else metrics["p95_error_deg"] <= 1
        if metrics["reference_span_deg"] >= .25:
            criteria[axis + "_gain"] = metrics["gain"] is not None and .90 <= metrics["gain"] <= 1.10
    if profile == "horizontal":
        criteria["horizontal_pitch_drift"] = decomposition["unexplained_drift_deg"] <= .3
    criteria.update(crc_faults=counts["crc_faults"] == 0,
                    epoch_faults=counts["epoch_fault_samples"] == 0,
                    fire_safety=counts["unsafe_fire_output_samples"] == 0,
                    status_faults=counts["fault_status_samples"] == 0,
                    complete_samples=not any(counts[k] for k in (
                        "state_sequence_drops", "telemetry_sequence_drops", "transaction_drops",
                        "publisher_dropped_events", "rejected_or_duplicate_state_frames")),
                    clock_sync=counts["unsynced_events"] == 0,
                    state_timing=95 <= timing["state_rate_hz"] <= 105 and timing["max_state_gap_ms"] < 30,
                    telemetry_timing=(18 <= timing["telemetry_rate_hz"] <= 22
                                      and timing["max_telemetry_gap_ms"] < 150
                                      and abs(telemetry[0]["time"] - states[0]["time"]) < .15
                                      and abs(telemetry[-1]["time"] - states[-1]["time"]) < .15),
                    packet_count_audit=(integer(rows[-1], "v3_link_state_frames_total") == len(states)
                                        and integer(rows[-1], "v3_link_telemetry_frames_total") == len(telemetry)),
                    tracking_active=all(s["status"] & 0x0C == 0x0C for s in selected),
                    control_enabled=profile == "replay" or all(s["control"] for s in selected))
    failures = [name for name, passed in criteria.items() if not passed]
    return dict(profile=profile, state_samples=len(states), tracking_samples=len(selected),
                telemetry_samples=len(telemetry), pitch_reference_events=len(pitch),
                yaw=axes["yaw"], pitch=axes["pitch"], pitch_decomposition=decomposition,
                counts=counts, saturation_fraction=saturation, criteria=criteria,
                timing=timing,
                failed_criteria=failures, **{"pass": not failures}, hardware_accepted=False,
                limitations=["Sampled flags cannot certify between-packet fire output or physical fault injection.",
                             "Lag search: 0–500 ms at 10 ms resolution on host receive times; gain has fitted intercept.",
                             "Overshoot is excursion outside the reference envelope; isolated steps require the step analyzer.",
                             "Constant axes have null gain/lag/overshoot and require separate step acceptance.",
                             "World-z/range constancy and image-frame drift require independent physical/video evidence."])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--profile", choices=("horizontal", "moving", "fixed", "replay"), default="horizontal")
    args = parser.parse_args(argv)
    try:
        report = analyze_trace(args.trace, profile=args.profile)
    except (AnalysisError, csv.Error) as error:
        print(f"tracking analysis failed: {error}", file=sys.stderr)
        return 2
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
