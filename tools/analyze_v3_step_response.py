#!/usr/bin/env python3
"""Analyze one isolated v3 absolute-angle step from the host transaction CSV.

The 20 Hz EC telemetry carries maxima from the 2 ms control loop. Its sampled
99th percentile is conservative; the CSV cannot reconstruct every control tick.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path


DEG = 180.0 / math.pi
REQUIRED = {
    "v3_event_new", "v3_reference_sent", "v3_control_enable", "v3_fire_request",
    "v3_pose_epoch", "v3_state_sample_valid", "v3_state_sequence", "v3_state_time_s",
    "v3_state_pose_epoch", "v3_yaw_ref_rad", "v3_pitch_ref_rad",
    "v3_velocity_valid", "v3_acceleration_valid",
    "v3_yaw_rate_ref_rad_s", "v3_pitch_rate_ref_rad_s",
    "v3_yaw_acc_ref_rad_s2", "v3_pitch_acc_ref_rad_s2",
    "v3_yaw_actual_rad", "v3_pitch_actual_rad", "v3_status_flags",
    "v3_telemetry_valid", "v3_telemetry_sequence", "v3_telemetry_time_s",
    "v3_yaw_output_permille", "v3_pitch_output_permille",
    "v3_control_loop_dt_us", "v3_control_loop_dt_max_us",
    "v3_yaw_saturation_count", "v3_pitch_saturation_count",
    "v3_yaw_position_error_rad", "v3_pitch_position_error_rad",
    "v3_yaw_rate_error_rad_s", "v3_pitch_rate_error_rad_s",
}
UNSAFE_STATUS_MASK = (1 << 4) | (1 << 7) | (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 12)
REQUIRED_TRACK_STATUS = (1 << 2) | (1 << 3)


class AnalysisError(ValueError):
    """Missing or ambiguous evidence."""


def _number(row, key):
    try:
        value = float(row[key])
    except (KeyError, TypeError, ValueError) as error:
        raise AnalysisError(f"invalid or missing {key}") from error
    if not math.isfinite(value):
        raise AnalysisError(f"non-finite {key}")
    return value


def _integer(row, key):
    value = _number(row, key)
    if value != int(value) or value < 0:
        raise AnalysisError(f"invalid {key}")
    return int(value)


def _percentile(values, percentile):
    ordered = sorted(values)
    index = (len(ordered) - 1) * percentile / 100
    lower = math.floor(index)
    upper = math.ceil(index)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (index - lower)


def _crossing(samples, level):
    for previous, current in zip(samples, samples[1:]):
        t0, y0 = previous
        t1, y1 = current
        if y0 <= level <= y1 and y1 > y0:
            return t0 + (level - y0) * (t1 - t0) / (y1 - y0)
    return None


def _wrapped_delta(current, baseline):
    return math.remainder(current - baseline, 2 * math.pi) * DEG


def analyze_trace(path: Path, *, axis: str = "yaw", start_s: float | None = None,
                  end_s: float | None = None) -> dict:
    if axis not in ("yaw", "pitch"):
        raise AnalysisError("axis must be yaw or pitch")
    if start_s is not None and end_s is not None and start_s >= end_s:
        raise AnalysisError("start must precede end")
    try:
        stream = Path(path).open(newline="", encoding="utf-8")
    except OSError as error:
        raise AnalysisError(f"cannot open trace: {error}") from error
    states = []
    telemetry = []
    with stream:
        reader = csv.DictReader(stream, strict=True)
        if reader.fieldnames is None or len(reader.fieldnames) != len(set(reader.fieldnames)):
            raise AnalysisError("missing or duplicate CSV header")
        missing = REQUIRED - set(reader.fieldnames)
        if missing:
            raise AnalysisError("missing columns: " + ", ".join(sorted(missing)))
        seen_states = {}
        seen_telemetry = {}
        selected_epoch = None
        selected_row_indices = []
        derivative_events = []
        for row_index, row in enumerate(reader):
            if None in row or any(value is None for value in row.values()):
                raise AnalysisError("CSV row width differs from header")
            if _integer(row, "v3_event_new") == 0:
                continue
            if _integer(row, "v3_reference_sent"):
                derivative_events.append((row_index, any((
                    _integer(row, "v3_velocity_valid"),
                    _integer(row, "v3_acceleration_valid"),
                    _number(row, "v3_yaw_rate_ref_rad_s"),
                    _number(row, "v3_pitch_rate_ref_rad_s"),
                    _number(row, "v3_yaw_acc_ref_rad_s2"),
                    _number(row, "v3_pitch_acc_ref_rad_s2"),
                ))))
            if not _integer(row, "v3_state_sample_valid"):
                continue
            t = _number(row, "v3_state_time_s")
            if (start_s is not None and t < start_s) or (end_s is not None and t > end_s):
                continue
            selected_row_indices.append(row_index)
            state = {
                "time": t,
                "sequence": _integer(row, "v3_state_sequence"),
                "ref": _number(row, f"v3_{axis}_ref_rad"),
                "actual": _number(row, f"v3_{axis}_actual_rad"),
                "other": _number(row, f"v3_{'pitch' if axis == 'yaw' else 'yaw'}_actual_rad"),
                "other_ref": _number(row, f"v3_{'pitch' if axis == 'yaw' else 'yaw'}_ref_rad"),
                "status": _integer(row, "v3_status_flags"),
            }
            epoch = _integer(row, "v3_pose_epoch")
            if selected_epoch is None:
                selected_epoch = epoch
            elif epoch != selected_epoch:
                raise AnalysisError("mixed pose epochs in selected step")
            if (epoch != _integer(row, "v3_state_pose_epoch")
                    or not _integer(row, "v3_reference_sent")
                    or not _integer(row, "v3_control_enable")
                    or _integer(row, "v3_fire_request")):
                raise AnalysisError("step requires sent control reference, matching epoch, fire off")
            old = seen_states.get(state["sequence"])
            if old is not None:
                if any(old[key] != state[key] for key in ("time", "actual", "other", "status")):
                    raise AnalysisError("changed duplicate state sequence")
            else:
                if states and t <= states[-1]["time"]:
                    raise AnalysisError("state time is not increasing")
                seen_states[state["sequence"]] = state
                states.append(state)
            if _integer(row, "v3_telemetry_valid"):
                tele = {
                    "time": _number(row, "v3_telemetry_time_s"),
                    "sequence": _integer(row, "v3_telemetry_sequence"),
                    "dt": _integer(row, "v3_control_loop_dt_us"),
                    "dt_max": _integer(row, "v3_control_loop_dt_max_us"),
                    "sat": _integer(row, f"v3_{axis}_saturation_count"),
                    "output": _number(row, f"v3_{axis}_output_permille"),
                    "position_error": _number(row, f"v3_{axis}_position_error_rad"),
                    "rate_error": _number(row, f"v3_{axis}_rate_error_rad_s"),
                }
                old = seen_telemetry.get(tele["sequence"])
                if old is not None:
                    if old != tele:
                        raise AnalysisError("changed duplicate telemetry sequence")
                else:
                    if telemetry and tele["time"] <= telemetry[-1]["time"]:
                        raise AnalysisError("telemetry time is not increasing")
                    if not 0 < tele["dt"] <= tele["dt_max"]:
                        raise AnalysisError("invalid control period")
                    if abs(tele["output"]) > 1000:
                        raise AnalysisError("invalid output permille")
                    seen_telemetry[tele["sequence"]] = tele
                    telemetry.append(tele)
    if len(states) < 20 or len(telemetry) < 4:
        raise AnalysisError("insufficient distinct state or telemetry samples")
    if any(invalid for row_index, invalid in derivative_events
           if selected_row_indices[0] <= row_index <= selected_row_indices[-1]):
        raise AnalysisError("angle-only step contains derivative reference or validity flag")
    baseline_ref = states[0]["ref"]
    baseline_actual = states[0]["actual"]
    baseline_other = states[0]["other"]
    baseline_other_ref = states[0]["other_ref"]
    step_index = next((i for i, sample in enumerate(states)
                       if abs(_wrapped_delta(sample["ref"], baseline_ref)) >= 0.25), None)
    if step_index is None or step_index < 10:
        raise AnalysisError("one step and at least ten baseline samples are required")
    step_time = states[step_index]["time"]
    if states[-1]["time"] - step_time < 1.0:
        raise AnalysisError("at least one second after step is required")
    target_ref = states[step_index]["ref"]
    step_deg = _wrapped_delta(target_ref, baseline_ref)
    for sample in states[step_index:]:
        if abs(_wrapped_delta(sample["ref"], target_ref)) > 0.05:
            raise AnalysisError("multiple or unstable reference steps; select a time window")
        if abs(_wrapped_delta(sample["other_ref"], baseline_other_ref)) > 0.05:
            raise AnalysisError("cross-axis reference changed")
    post = states[step_index:]
    direction = 1 if step_deg > 0 else -1
    response = [(sample["time"] - step_time,
                 direction * _wrapped_delta(sample["actual"], baseline_actual)) for sample in post]
    tail = post[max(0, len(post) * 4 // 5):]
    final_delta = sum(_wrapped_delta(sample["actual"], baseline_actual) for sample in tail) / len(tail)
    final_gain = final_delta / step_deg
    steady_error = abs(step_deg - final_delta)
    overshoot = max(0.0, (max(value for _, value in response) - abs(step_deg))
                    / abs(step_deg) * 100)
    t10 = _crossing(response, abs(step_deg) * 0.1)
    t90 = _crossing(response, abs(step_deg) * 0.9)
    rise = t90 - t10 if t10 is not None and t90 is not None else None
    band = max(0.1, 0.02 * abs(step_deg))
    outside = [time for time, value in response if abs(value - abs(step_deg)) > band]
    settling = (next((time for time, _ in response if time > max(outside)), None)
                if outside else 0.0)
    coupling = max(abs(_wrapped_delta(sample["other"], baseline_other)) for sample in post)
    periods = [item for item in telemetry if item["time"] >= step_time]
    if len(periods) < 4:
        raise AnalysisError("insufficient post-step telemetry")
    sat_increments = [(next_item["sat"] - item["sat"]) % 65536
                      for item, next_item in zip(periods, periods[1:])]
    # The EC publishes a rolling maximum every 50 control ticks. Its largest
    # observed value bounds the cycle count conservatively across the window.
    largest_dt_us = max(item["dt_max"] for item in periods)
    minimum_control_ticks = (periods[-1]["time"] - periods[0]["time"]) * 1_000_000 / largest_dt_us
    if minimum_control_ticks <= 0:
        raise AnalysisError("invalid telemetry duration")
    saturation_fraction = sum(sat_increments) / minimum_control_ticks
    if saturation_fraction > 1:
        raise AnalysisError("saturation count exceeds conservative control tick bound")
    dt_p99_ms = _percentile([item["dt_max"] for item in periods], 99) / 1000
    state_times = [item["time"] for item in states]
    telemetry_times = [item["time"] for item in telemetry]
    state_rate = (len(states) - 1) / (state_times[-1] - state_times[0])
    telemetry_rate = (len(telemetry) - 1) / (telemetry_times[-1] - telemetry_times[0])
    max_state_gap_ms = max(b - a for a, b in zip(state_times, state_times[1:])) * 1000
    max_telemetry_gap_ms = max(b - a for a, b in zip(telemetry_times, telemetry_times[1:])) * 1000
    cross_key = "pitch_cross_coupling_deg" if axis == "yaw" else "yaw_cross_coupling_deg"
    criteria = {
        "final_gain": 0.90 <= final_gain <= 1.10,
        "overshoot_percent": overshoot <= 15,
        "steady_state_error_deg": steady_error <= 0.5,
        cross_key: coupling <= 0.2,
        "control_dt_p99_ms": dt_p99_ms <= 2.5,
        "saturation_fraction": saturation_fraction < 0.05,
        "rise_time_s": rise is not None,
        "settling_time_s": settling is not None,
        "status_flags": all(
            sample["status"] & UNSAFE_STATUS_MASK == 0
            and sample["status"] & REQUIRED_TRACK_STATUS == REQUIRED_TRACK_STATUS
            for sample in post),
        "state_rate_hz": 95 <= state_rate <= 105 and max_state_gap_ms < 30,
        "telemetry_rate_hz": 18 <= telemetry_rate <= 22 and max_telemetry_gap_ms < 150,
    }
    failures = [key for key, passed in criteria.items() if not passed]
    final_telemetry = periods[max(0, len(periods) * 4 // 5):]
    report = {
        "axis": axis, "step_time_s": step_time,
        "baseline_reference_deg": baseline_ref * DEG, "step_deg": step_deg,
        "state_samples": len(states), "telemetry_samples": len(telemetry),
        "state_rate_hz": state_rate, "max_state_gap_ms": max_state_gap_ms,
        "telemetry_rate_hz": telemetry_rate, "max_telemetry_gap_ms": max_telemetry_gap_ms,
        "final_gain": final_gain, "rise_time_s": rise,
        "overshoot_percent": overshoot, "settling_time_s": settling,
        "steady_state_error_deg": steady_error,
        "cross_axis_coupling_deg": coupling,
        "saturation_fraction": saturation_fraction,
        "final_ec_position_error_deg": sum(item["position_error"] for item in final_telemetry)
        / len(final_telemetry) * DEG,
        "final_ec_rate_error_deg_s": sum(item["rate_error"] for item in final_telemetry)
        / len(final_telemetry) * DEG,
        "final_output_permille": sum(item["output"] for item in final_telemetry)
        / len(final_telemetry),
        "control_dt_mean_ms": sum(item["dt"] for item in periods) / len(periods) / 1000,
        "control_dt_p99_ms": dt_p99_ms,
        "control_dt_max_ms": max(item["dt_max"] for item in periods) / 1000,
        "failed_criteria": failures, "pass": not failures,
        "hardware_accepted": False,
    }
    report[cross_key] = coupling
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trace", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--axis", choices=("yaw", "pitch"), default="yaw")
    parser.add_argument("--start-s", type=float)
    parser.add_argument("--end-s", type=float)
    args = parser.parse_args(argv)
    try:
        report = analyze_trace(args.trace, axis=args.axis, start_s=args.start_s, end_s=args.end_s)
    except (AnalysisError, csv.Error) as error:
        print(f"step response analysis failed: {error}", file=sys.stderr)
        return 2
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report["pass"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
