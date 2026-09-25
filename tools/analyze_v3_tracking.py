#!/usr/bin/env python3
"""Offline, sampled v3 trace acceptance; never certifies physical readiness.

Angles are radians in CSV and degrees in reports. Pitch is down-positive.
Commands use inverse clock-mapped reference epochs; feedback uses host receive
time. Estimated lag therefore includes transport latency, not just actuator delay.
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
MAX_PAIR_S = .050
TIME_MODULUS = 1 << 32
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
    "v3_command_sequence", "v3_reference_time_ec_us", "v3_clock_offset_us",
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


def command_timeline(commands, states, state_transactions, epoch):
    """Invert the sender's uint32 clock mapping; receive times only resolve wrap.

    Only adjacent feedback transactions may anchor a command, within 50 ms.
    Thus a distant later state cannot legitimize an unobservable sent command.
    Every command is audited before duplicate source epochs are collapsed.
    """
    if not states or not commands:
        raise AnalysisError("insufficient command/state pairing")
    timeline = []
    for command in commands:
        if command["epoch"] != epoch:
            raise AnalysisError("command/state epoch mismatch")
        if not command["sync"]:
            raise AnalysisError("unsynchronized command clock mapping")
        offset = command["offset"]
        # Match C++ std::llround: halfway rounds away from zero, not Python's
        # ties-to-even round. The sender adds this integer modulo uint32.
        rounded = math.floor(offset + .5) if offset >= 0 else math.ceil(offset - .5)
        host_modulo_us = (command["ec_time"] - rounded) % TIME_MODULUS
        pos = bisect.bisect_right(state_transactions, command["transaction"])
        anchors = states[max(0, pos - 1):min(len(states), pos + 1)]
        candidates = set()
        for state in anchors:
            anchor_us = round(state["time"] * 1e6)
            mapped_us = host_modulo_us + round((anchor_us - host_modulo_us) / TIME_MODULUS) * TIME_MODULUS
            if abs(mapped_us - anchor_us) <= MAX_PAIR_S * 1e6:
                candidates.add(mapped_us)
        if len(candidates) != 1:
            raise AnalysisError("ambiguous or out-of-bounds command/state time mapping (50 ms pairing)")
        sample = dict(command, time=candidates.pop() / 1e6)
        if timeline:
            previous = timeline[-1]
            if sample["time"] < previous["time"]:
                raise AnalysisError("reference time mapping is not monotonic")
            if sample["time"] == previous["time"]:
                if any(sample[key] != previous[key] for key in ("yaw_ref", "pitch_ref", "target", "evidence")):
                    raise AnalysisError("conflicting reference values at one mapped epoch")
                continue
            if sample["time"] - previous["time"] > MAX_PAIR_S + 1e-9:
                raise AnalysisError("reference timeline gap exceeds 50 ms pairing bound")
        timeline.append(sample)
    tracking = [command for command in timeline if command["target"]]
    if len(tracking) < 2:
        raise AnalysisError("insufficient distinct reference epochs")
    if any(not c["target"] for c in timeline if tracking[0]["time"] <= c["time"] <= tracking[-1]["time"]):
        raise AnalysisError("reference interpolation cannot cross an inactive target interval")
    return tracking


def interpolate(times, values, at):
    if at < times[0] - 1e-9 or at > times[-1] + 1e-9:
        raise AnalysisError("reference interpolation outside observed time range")
    j = min(max(bisect.bisect_right(times, at) - 1, 0), len(times) - 2)
    fraction = (at - times[j]) / (times[j + 1] - times[j])
    return values[j] + fraction * (values[j + 1] - values[j])


def axis_metrics(states, commands, axis):
    times = [c["time"] for c in commands]
    ref = unwrap([c[axis + "_ref"] for c in commands])
    paired_ref = [interpolate(times, ref, s["time"]) for s in states]
    actual = unwrap([s[axis + "_actual"] for s in states])
    actual = [v + 360 * round((paired_ref[0] - actual[0]) / 360) for v in actual]
    errors = [abs(math.remainder(a - r, 360)) for a, r in zip(actual, paired_ref)]
    span = max(ref) - min(ref)
    gain = lag = overshoot = None
    if span >= .25:
        # Fixed common support prevents a larger lag from winning by discarding
        # difficult samples. Positive lag means actual follows earlier reference.
        support = [i for i, s in enumerate(states) if s["time"] >= times[0] + .5]
        if len(support) < 20:
            raise AnalysisError("insufficient paired feedback for lag/gain")
        best = None
        for ticks in range(51):
            delay = ticks / 100
            x, y = [], []
            for i in support:
                at = states[i]["time"] - delay
                x.append(interpolate(times, ref, at))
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
                                                     for a, r in zip(actual, paired_ref)),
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
    states, telemetry, pitch, commands, state_transactions = [], [], [], [], []
    counts = dict(watchdog_samples=0, epoch_fault_samples=0, fire_request_events=0,
                  fire_output_samples=0, unsafe_fire_output_samples=0,
                  fault_status_samples=0, state_sequence_drops=0,
                  telemetry_sequence_drops=0, transaction_drops=0, unsynced_events=0,
                  command_sequence_drops=0, unsafe_fire_request_events=0,
                  invalid_tracking_attitude_samples=0)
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
            command = dict(sequence=integer(row, "v3_command_sequence", 65535),
                           ec_time=integer(row, "v3_reference_time_ec_us", TIME_MODULUS - 1),
                           offset=number(row, "v3_clock_offset_us"),
                           epoch=integer(row, "v3_pose_epoch", 65535),
                           transaction=transaction, sync=sync, control=control, target=target,
                           yaw_ref=number(row, "v3_yaw_ref_rad") * DEG,
                           pitch_ref=number(row, "v3_pitch_ref_rad") * DEG, evidence=None)
            if abs(command["offset"]) > (1 << 31):
                raise AnalysisError("out-of-range v3_clock_offset_us")
            if commands:
                delta = (command["sequence"] - commands[-1]["sequence"]) % 65536
                if delta == 0 or delta >= 32768:
                    raise AnalysisError("duplicate or reordered v3_command_sequence")
                counts["command_sequence_drops"] += delta - 1
            if target:
                if not boolean(row, "v3_pitch_evidence_valid"):
                    raise AnalysisError("missing selected pitch evidence")
                distance = number(row, "v3_aim_planar_range_m")
                if distance <= 1e-6:
                    raise AnalysisError("invalid planar range")
                evidence = dict(ref=number(row, "v3_pitch_ref_rad"),
                                z=number(row, "v3_aim_world_z_m"), distance=distance,
                                ballistic=number(row, "v3_aim_ballistic_pitch_down_rad"))
                pitch.append(evidence)
                command["evidence"] = evidence
            commands.append(command)
            counts["fire_request_events"] += fire
            counts["unsynced_events"] += not sync
            status = integer(row, "v3_status_flags", 0x1FFF)
            counts["unsafe_fire_request_events"] += fire and (
                not (control and target and sync and boolean(row, "v3_state_sample_valid"))
                or status & 0x0F != 0x0F or bool(status & FIRE_UNSAFE_MASK))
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
            if integer(row, "v3_status_flags"):
                raise AnalysisError("status flags without valid state evidence")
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
            state_transactions.append(transaction)
            counts["state_sequence_drops"] += gap
            output = bool(status & (1 << 7))
            unsafe = bool(status & FIRE_UNSAFE_MASK) or status & 0x0F != 0x0F
            counts["watchdog_samples"] += bool(status & (1 << 4))
            counts["epoch_fault_samples"] += bool(status & (1 << 8))
            counts["fault_status_samples"] += bool(status & FAULT_MASK)
            counts["fire_output_samples"] += output
            counts["unsafe_fire_output_samples"] += output and unsafe
    if not complete:
        raise AnalysisError("trace lacks clean complete marker")
    timeline = command_timeline(commands, states, state_transactions, epoch)
    selected = [s for s in states if timeline[0]["time"] - 1e-9 <= s["time"] <= timeline[-1]["time"] + 1e-9]
    counts["invalid_tracking_attitude_samples"] = sum(
        s["status"] & 3 != 3 for s in states
        if s["status"] & 8 or timeline[0]["time"] - MAX_PAIR_S <= s["time"] <= timeline[-1]["time"] + MAX_PAIR_S)
    if len(selected) < 100 or len(telemetry) < 4 or selected[-1]["time"] - selected[0]["time"] < 1:
        raise AnalysisError("insufficient distinct tracking evidence (100 samples and 1 second)")
    axes = {axis: axis_metrics(selected, timeline, axis) for axis in ("yaw", "pitch")}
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
                    fire_safety=counts["unsafe_fire_output_samples"] == 0 and counts["unsafe_fire_request_events"] == 0,
                    ec_drops=counts["ec_drops"] == 0,
                    status_faults=counts["fault_status_samples"] == 0,
                    complete_samples=not any(counts[k] for k in (
                        "state_sequence_drops", "telemetry_sequence_drops", "transaction_drops", "command_sequence_drops",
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
                    tracking_attitude=counts["invalid_tracking_attitude_samples"] == 0,
                    control_enabled=profile == "replay" or all(c["control"] for c in commands if c["target"]))
    failures = [name for name, passed in criteria.items() if not passed]
    return dict(profile=profile, state_samples=len(states), tracking_samples=len(selected),
                telemetry_samples=len(telemetry), pitch_reference_events=len(pitch),
                command_samples=len(commands), reference_epochs=len(timeline),
                alignment=dict(first_reference_host_time_s=timeline[0]["time"],
                               last_reference_host_time_s=timeline[-1]["time"],
                               max_command_state_pair_gap_s=MAX_PAIR_S,
                               feedback_outside_reference_span=len(states) - len(selected)),
                yaw=axes["yaw"], pitch=axes["pitch"], pitch_decomposition=decomposition,
                counts=counts, saturation_fraction=saturation, criteria=criteria,
                timing=timing,
                failed_criteria=failures, **{"pass": not failures}, hardware_accepted=False,
                limitations=["Sampled flags cannot certify between-packet fire output or physical fault injection.",
                             "Lag uses clock-mapped reference epochs against host feedback receive times; includes UART/receive latency, not just actuator delay.",
                             "Lag search: 0–500 ms at 10 ms resolution; gain has fitted intercept. No reference extrapolation or >50 ms pairing gaps.",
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
