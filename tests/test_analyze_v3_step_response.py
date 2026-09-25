import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from tools.analyze_v3_step_response import AnalysisError, analyze_trace


FIELDS = [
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
]


def write_step(path, *, gain=1.0, overshoot=0.0, pitch_drift=0.0,
               dt_max_us=2000, saturation_count=0, step_deg=5.0):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        for i in range(401):
            t = i / 100
            elapsed = max(0.0, t - 0.5)
            fraction = 0.0 if t < 0.5 else gain * (1 - math.exp(-elapsed / 0.22))
            if t >= 0.5:
                fraction += overshoot * math.exp(-((elapsed - 0.5) / 0.12) ** 2)
            row = dict.fromkeys(FIELDS, 0)
            row.update(v3_event_new=1, v3_reference_sent=1, v3_control_enable=1,
                       v3_pose_epoch=7, v3_state_sample_valid=1,
                       v3_state_sequence=i, v3_state_time_s=f"{t:.3f}",
                       v3_state_pose_epoch=7, v3_status_flags=0x0C,
                       v3_yaw_ref_rad=math.radians(step_deg if t >= 0.5 else 0),
                       v3_yaw_actual_rad=math.radians(step_deg * fraction),
                       v3_pitch_actual_rad=math.radians(pitch_drift * min(elapsed, 1.0)),
                       v3_telemetry_valid=int(i % 5 == 0),
                       v3_telemetry_sequence=i // 5,
                       v3_telemetry_time_s=f"{i // 5 * .05:.3f}",
                       v3_control_loop_dt_us=1000,
                       v3_control_loop_dt_max_us=dt_max_us,
                       v3_yaw_position_error_rad=math.radians(
                           step_deg * (1 - fraction) if t >= .5 else 0),
                       v3_yaw_rate_error_rad_s=0.0,
                       v3_yaw_saturation_count=round(
                           saturation_count * min(max(t - 1, 0) / 3, 1)))
            writer.writerow(row)
    return path


def test_clean_five_degree_step_reports_metrics_and_passes(tmp_path):
    report = analyze_trace(write_step(tmp_path / "step.csv"))
    assert report["pass"] is True
    assert report["step_deg"] == pytest.approx(5.0)
    assert report["final_gain"] == pytest.approx(1.0, abs=0.01)
    assert 0.3 < report["rise_time_s"] < 0.7
    assert report["overshoot_percent"] == pytest.approx(0.0)
    assert 0.5 < report["settling_time_s"] < 1.5
    assert report["steady_state_error_deg"] < 0.01
    assert report["pitch_cross_coupling_deg"] == pytest.approx(0.0)
    assert report["control_dt_p99_ms"] == pytest.approx(2.0)
    assert report["control_dt_max_ms"] == pytest.approx(2.0)
    assert report["saturation_fraction"] == pytest.approx(0.0)
    assert report["final_ec_position_error_deg"] == pytest.approx(0.0, abs=0.01)
    assert report["final_ec_rate_error_deg_s"] == pytest.approx(0.0)


@pytest.mark.parametrize("change,expected", [
    ({"gain": 0.5}, "final_gain"),
    ({"overshoot": 0.35}, "overshoot_percent"),
    ({"pitch_drift": 0.3}, "pitch_cross_coupling_deg"),
    ({"dt_max_us": 3000}, "control_dt_p99_ms"),
    ({"saturation_count": 400}, "saturation_fraction"),
])
def test_acceptance_rejects_bad_response(tmp_path, change, expected):
    report = analyze_trace(write_step(tmp_path / "bad.csv", **change))
    assert report["pass"] is False
    assert expected in report["failed_criteria"]


def test_negative_step_uses_step_direction(tmp_path):
    report = analyze_trace(write_step(tmp_path / "negative.csv", step_deg=-5))
    assert report["pass"] is True
    assert report["step_deg"] == pytest.approx(-5.0)
    assert report["final_gain"] == pytest.approx(1.0, abs=0.01)


def test_pitch_step_reports_yaw_cross_coupling(tmp_path):
    path = write_step(tmp_path / "pitch.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    for row in rows:
        for left, right in (("v3_yaw_ref_rad", "v3_pitch_ref_rad"),
                            ("v3_yaw_actual_rad", "v3_pitch_actual_rad"),
                            ("v3_yaw_position_error_rad", "v3_pitch_position_error_rad"),
                            ("v3_yaw_rate_error_rad_s", "v3_pitch_rate_error_rad_s"),
                            ("v3_yaw_saturation_count", "v3_pitch_saturation_count")):
            row[left], row[right] = row[right], row[left]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    report = analyze_trace(path, axis="pitch")
    assert report["pass"] is True
    assert report["yaw_cross_coupling_deg"] == pytest.approx(0.0)
    assert "pitch_cross_coupling_deg" not in report


def test_saturation_fraction_uses_control_ticks_not_100hz_state_frames(tmp_path):
    report = analyze_trace(write_step(tmp_path / "few-saturated-ticks.csv",
                                      saturation_count=40))
    assert report["pass"] is True
    assert 0.01 < report["saturation_fraction"] < 0.05


def test_missing_state_or_telemetry_samples_fails_timing_gate(tmp_path):
    for kind in ("state", "telemetry"):
        path = write_step(tmp_path / f"missing-{kind}.csv")
        rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
        if kind == "state":
            rows = [row for i, row in enumerate(rows) if not 150 <= i < 170]
        else:
            for i in range(150, 170):
                rows[i]["v3_telemetry_valid"] = "0"
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=FIELDS)
            writer.writeheader()
            writer.writerows(rows)
        report = analyze_trace(path)
        assert report["pass"] is False
        assert ("state_rate_hz" if kind == "state" else "telemetry_rate_hz") in report["failed_criteria"]


def test_zero_absolute_reference_is_a_valid_baseline(tmp_path):
    report = analyze_trace(write_step(tmp_path / "zero.csv"))
    assert report["baseline_reference_deg"] == pytest.approx(0.0)
    assert report["pass"] is True


def test_duplicate_cached_state_and_telemetry_do_not_inflate_metrics(tmp_path):
    path = write_step(tmp_path / "duplicates.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows.insert(100, dict(rows[100]))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    report = analyze_trace(path)
    assert report["pass"] is True
    assert report["state_samples"] == 401
    assert report["telemetry_samples"] == 81


def test_new_reference_on_cached_state_waits_for_next_distinct_state(tmp_path):
    path = write_step(tmp_path / "cached.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    cached = dict(rows[49])
    cached["v3_yaw_ref_rad"] = str(math.radians(5.0))
    rows.insert(50, cached)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    report = analyze_trace(path)
    assert report["pass"] is True
    assert report["state_samples"] == 401


@pytest.mark.parametrize("field,value", [
    ("v3_yaw_rate_ref_rad_s", "0.01"),
    ("v3_pitch_rate_ref_rad_s", "-0.01"),
    ("v3_yaw_acc_ref_rad_s2", "0.01"),
    ("v3_pitch_acc_ref_rad_s2", "-0.01"),
    ("v3_velocity_valid", "1"),
    ("v3_acceleration_valid", "1"),
])
def test_angle_only_rejects_derivative_on_selected_reference(tmp_path, field, value):
    path = write_step(tmp_path / "derivative.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[250][field] = value
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(AnalysisError, match="angle-only"):
        analyze_trace(path)


def test_angle_only_rejects_derivative_on_cached_state_transaction(tmp_path):
    path = write_step(tmp_path / "cached-derivative.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    cached = dict(rows[249])
    cached["v3_yaw_rate_ref_rad_s"] = "0.01"
    rows.insert(250, cached)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(AnalysisError, match="angle-only"):
        analyze_trace(path)


@pytest.mark.parametrize("field,value", [
    ("v3_control_loop_dt_max_us", ""),
    ("v3_yaw_actual_rad", "nan"),
    ("v3_pose_epoch", "8"),
])
def test_missing_invalid_or_changed_epoch_fails_closed(tmp_path, field, value):
    path = write_step(tmp_path / "invalid.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[250][field] = value
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(AnalysisError):
        analyze_trace(path)


def test_matching_but_mixed_epochs_within_step_fail_closed(tmp_path):
    path = write_step(tmp_path / "mixed-epoch.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    for row in rows[250:]:
        row["v3_pose_epoch"] = "8"
        row["v3_state_pose_epoch"] = "8"
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(AnalysisError, match="mixed pose epochs"):
        analyze_trace(path)


@pytest.mark.parametrize("status", [0, 1 << 7, 1 << 10])
def test_non_tracking_fire_or_mechanical_limit_fails(tmp_path, status):
    path = write_step(tmp_path / "bad-status.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[250]["v3_status_flags"] = str(status)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    report = analyze_trace(path)
    assert report["pass"] is False
    assert "status_flags" in report["failed_criteria"]


def test_cli_writes_json_and_rejects_missing_trace(tmp_path):
    trace = write_step(tmp_path / "step.csv")
    output = tmp_path / "report.json"
    result = subprocess.run([sys.executable, "tools/analyze_v3_step_response.py",
                             "--trace", str(trace), "--output", str(output)],
                            capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    assert json.loads(output.read_text())["pass"] is True
    missing = subprocess.run([sys.executable, "tools/analyze_v3_step_response.py",
                              "--trace", str(tmp_path / "missing.csv"),
                              "--output", str(output)], capture_output=True, text=True)
    assert missing.returncode == 2
