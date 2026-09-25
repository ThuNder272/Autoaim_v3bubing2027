"""Synthetic evidence only; these tests do not certify hardware."""
import csv
import importlib.util
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest


SCRIPT = Path(__file__).resolve().parents[1] / "tools/analyze_v3_tracking.py"


def analyzer():
    assert SCRIPT.exists(), "tracking analyzer has not been implemented"
    spec = importlib.util.spec_from_file_location("tracking_analyzer", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def samples(*, drift=0, gain=1, lag=0, pitch_bias=0, fixed=False):
    rows = []
    for i in range(401):
        t = i / 100
        yaw = 0 if fixed else 5 * math.sin(2 * math.pi * t)
        actual = 0 if fixed else gain * 5 * math.sin(2 * math.pi * (t - lag))
        row = dict(v3_event_new=1, v3_transaction_sequence=i + 1,
                   v3_reference_sent=1, v3_target_valid=1, v3_control_enable=1,
                   v3_fire_request=0, v3_pose_epoch=7, v3_state_pose_epoch=7,
                   v3_state_sample_valid=1, v3_state_sequence=i,
                   v3_state_time_s=t, v3_status_flags=0x0F,
                   v3_yaw_ref_rad=math.radians(yaw),
                   v3_pitch_ref_rad=math.radians(-2 + drift * t / 4),
                   v3_yaw_actual_rad=math.radians(actual),
                   v3_pitch_actual_rad=math.radians(-2 + drift * t / 4 + pitch_bias),
                   v3_pitch_evidence_valid=1, v3_aim_planar_range_m=5,
                   v3_aim_world_z_m=0, v3_aim_ballistic_pitch_down_rad=math.radians(-2),
                   v3_telemetry_valid=int(i % 5 == 0),
                   v3_telemetry_sequence=i // 5, v3_telemetry_time_s=i // 5 * .05,
                   v3_control_loop_dt_max_us=2000,
                   v3_yaw_saturation_count=0, v3_pitch_saturation_count=0,
                   v3_rx_crc_error_count=0, v3_rx_drop_count=0,
                   v3_dropped_events_total=0, v3_link_crc_errors_total=0,
                   v3_link_unsafe_rejected_state_frames_total=0,
                   v3_link_post_lock_unsynced_state_frames_total=0,
                   v3_link_duplicate_state_frames_total=0,
                   v3_link_reordered_state_frames_total=0,
                   v3_link_decode_invalid_state_frames_total=0,
                   v3_link_invalid_quaternion_frames_total=0,
                   v3_clock_sync_valid=1, v3_trace_complete=0)
        row["v3_link_state_frames_total"] = i + 1
        row["v3_link_telemetry_frames_total"] = i // 5 + 1
        row["v3_command_sequence"] = i
        row["v3_reference_time_ec_us"] = i * 10000
        row["v3_clock_offset_us"] = 0
        rows.append(row)
    marker = dict.fromkeys(rows[0], 0)
    marker["v3_trace_complete"] = 1
    marker["v3_link_state_frames_total"] = 401
    marker["v3_link_telemetry_frames_total"] = 81
    rows.append(marker)
    return rows


def write(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    return path


def test_horizontal_constant_range_height_has_no_unexplained_drift(tmp_path):
    report = analyzer().analyze_trace(write(tmp_path / "synthetic.csv", samples()))
    assert report["pass"] is True
    assert report["hardware_accepted"] is False
    assert report["pitch_decomposition"]["unexplained_drift_deg"] < .2
    assert report["yaw"]["rms_error_deg"] == pytest.approx(0)
    assert report["yaw"]["p95_error_deg"] == pytest.approx(0)
    assert report["yaw"]["gain"] == pytest.approx(1)
    assert report["yaw"]["lag_s"] == pytest.approx(0)
    assert report["yaw"]["overshoot_percent"] == pytest.approx(0)
    assert report["pitch"]["gain"] is None
    assert report["counts"]["crc_faults"] == 0
    assert report["saturation_fraction"]["yaw"] == 0


@pytest.mark.parametrize("change,criterion", [
    ({"drift": .4}, "horizontal_pitch_drift"),
    ({"gain": .5}, "yaw_gain"),
    ({"pitch_bias": 1.1}, "pitch_error"),
])
def test_detects_drift_half_gain_and_actual_bias(tmp_path, change, criterion):
    report = analyzer().analyze_trace(write(tmp_path / "bad.csv", samples(**change)))
    assert not report["pass"]
    assert criterion in report["failed_criteria"]


def test_ballistic_range_and_world_z_changes_are_separated(tmp_path):
    rows = samples()
    for i, row in enumerate(rows[:-1]):
        z = .2 * i / 400
        distance = 5 + i / 400
        ballistics = math.radians(-2 - .5 * i / 400)
        row.update(v3_aim_world_z_m=z, v3_aim_planar_range_m=distance,
                   v3_aim_ballistic_pitch_down_rad=ballistics,
                   v3_pitch_ref_rad=-math.atan2(z, distance) + ballistics,
                   v3_pitch_actual_rad=-math.atan2(z, distance) + ballistics)
    report = analyzer().analyze_trace(write(tmp_path / "explained.csv", rows))
    parts = report["pitch_decomposition"]
    assert parts["unexplained_drift_deg"] == pytest.approx(0, abs=1e-10)
    assert parts["ballistic_and_range_delta_deg"] == pytest.approx(-.5)
    assert parts["vertical_state_delta_deg"] == pytest.approx(-1.909152433)
    assert report["pass"]


def test_gain_is_lag_compensated_and_wrap_safe(tmp_path):
    rows = samples(gain=.95, lag=.05)
    for row in rows[:-1]:
        for key in ("v3_yaw_ref_rad", "v3_yaw_actual_rad"):
            row[key] = math.remainder(row[key] + math.radians(179), 2 * math.pi)
    report = analyzer().analyze_trace(write(tmp_path / "lag.csv", rows))
    assert report["yaw"]["lag_s"] == pytest.approx(.05, abs=.011)
    assert report["yaw"]["gain"] == pytest.approx(.95, abs=.01)


def test_fixed_error_checks_peak_and_gain_is_unobservable(tmp_path):
    rows = samples(fixed=True, pitch_bias=.51)
    report = analyzer().analyze_trace(write(tmp_path / "fixed.csv", rows), profile="fixed")
    assert not report["pass"]
    assert "pitch_error" in report["failed_criteria"]
    assert report["yaw"]["gain"] is None


@pytest.mark.parametrize("bit", [4, 5, 6, 8, 9, 10, 11, 12])
def test_fire_output_with_each_safety_flag_fails(tmp_path, bit):
    rows = samples()
    rows[120]["v3_status_flags"] |= (1 << 7) | (1 << bit)
    report = analyzer().analyze_trace(write(tmp_path / "unsafe.csv", rows))
    assert report["counts"]["unsafe_fire_output_samples"] == 1
    assert "fire_safety" in report["failed_criteria"]


def test_crc_epoch_watchdog_drops_and_gate_counts(tmp_path):
    rows = samples()
    for row in rows[100:-1]:
        row["v3_rx_crc_error_count"] = 1
        row["v3_rx_drop_count"] = 3
    rows[150]["v3_status_flags"] |= 1 << 4
    rows[160]["v3_status_flags"] |= 1 << 8
    rows[170]["v3_fire_request"] = 1
    report = analyzer().analyze_trace(write(tmp_path / "counts.csv", rows))
    assert not report["pass"]
    assert report["counts"]["crc_faults"] == 1
    assert report["counts"]["ec_drops"] == 3
    assert report["counts"]["watchdog_samples"] == 1
    assert report["counts"]["epoch_fault_samples"] == 1
    assert report["counts"]["fire_request_events"] == 1
    assert report["counts"]["fire_output_samples"] == 0


def test_saturation_uses_control_ticks_and_counter_wrap(tmp_path):
    rows = samples()
    for row in rows[:-1]:
        row["v3_yaw_saturation_count"] = (65530 + row["v3_telemetry_sequence"]) % 65536
    report = analyzer().analyze_trace(write(tmp_path / "saturation.csv", rows))
    assert report["saturation_fraction"]["yaw"] == pytest.approx(.04)


@pytest.mark.parametrize("mutation,match", [
    (lambda r: r[100].pop("v3_aim_world_z_m"), "missing"),
    (lambda r: r[100].update(v3_yaw_actual_rad="nan"), "finite"),
    (lambda r: r[100].update(v3_pitch_evidence_valid=0), "pitch evidence"),
    (lambda r: r[100].update(v3_state_pose_epoch=8), "epoch"),
    (lambda r: r[100].update(v3_state_time_s=.5), "time"),
    (lambda r: r[100].update(v3_fire_request=2), "boolean"),
    (lambda r: r.pop(), "complete"),
    (lambda r: r[100].update(v3_aim_planar_range_m=0), "range"),
])
def test_missing_or_ambiguous_evidence_rejected(tmp_path, mutation, match):
    rows = samples()
    mutation(rows)
    module = analyzer()
    with pytest.raises(module.AnalysisError, match=match):
        module.analyze_trace(write(tmp_path / "invalid.csv", rows))


def test_duplicates_do_not_inflate_samples_but_changed_duplicates_fail(tmp_path):
    rows = samples()
    duplicate = dict(rows[100])
    duplicate["v3_reference_sent"] = 0
    rows.insert(101, duplicate)
    for i, row in enumerate(rows[:-1]):
        row["v3_transaction_sequence"] = i + 1
    module = analyzer()
    path = write(tmp_path / "duplicate.csv", rows)
    assert module.analyze_trace(path)["state_samples"] == 401
    duplicate["v3_pitch_actual_rad"] = 1
    with pytest.raises(module.AnalysisError, match="duplicate"):
        module.analyze_trace(write(path, rows))


def test_drop_and_rejected_state_evidence_cannot_pass(tmp_path):
    rows = samples()
    rows.pop(101)
    report = analyzer().analyze_trace(write(tmp_path / "gap.csv", rows))
    assert not report["pass"]
    assert report["counts"]["state_sequence_drops"] == 1
    assert report["counts"]["transaction_drops"] == 1


def test_hidden_tail_state_and_fault_in_completion_counters_fail(tmp_path):
    rows = samples()
    rows[-1]["v3_link_state_frames_total"] = 402
    report = analyzer().analyze_trace(write(tmp_path / "hidden.csv", rows))
    assert not report["pass"]
    assert "packet_count_audit" in report["failed_criteria"]
    rows[-1]["v3_link_state_frames_total"] = 401
    rows[-1]["v3_link_unsafe_rejected_state_frames_total"] = 1
    report = analyzer().analyze_trace(write(tmp_path / "tail.csv", rows))
    assert not report["pass"]


def test_slow_contiguous_stream_is_not_full_rate_evidence(tmp_path):
    rows = samples()
    for row in rows[:-1]:
        row["v3_state_time_s"] *= 2
        row["v3_telemetry_time_s"] *= 2
        row["v3_reference_time_ec_us"] *= 2
    report = analyzer().analyze_trace(write(tmp_path / "slow.csv", rows))
    assert not report["pass"]
    assert "state_timing" in report["failed_criteria"]
    assert "telemetry_timing" in report["failed_criteria"]


def test_range_at_constant_nonzero_height_is_not_vertical_motion(tmp_path):
    rows = samples()
    for i, row in enumerate(rows[:-1]):
        distance = 5 + i / 80
        row.update(v3_aim_world_z_m=1, v3_aim_planar_range_m=distance,
                   v3_pitch_ref_rad=-math.atan2(1, distance) + math.radians(-2),
                   v3_pitch_actual_rad=-math.atan2(1, distance) + math.radians(-2))
    report = analyzer().analyze_trace(write(tmp_path / "range.csv", rows))
    assert report["pitch_decomposition"]["vertical_state_delta_deg"] == pytest.approx(0)
    assert report["pitch_decomposition"]["ballistic_and_range_delta_deg"] == pytest.approx(5.599339337)
    assert report["pitch_decomposition"]["unexplained_drift_deg"] < 1e-9


def test_replay_does_not_require_energized_control(tmp_path):
    rows = samples()
    for row in rows[:-1]:
        row["v3_control_enable"] = 0
    path = write(tmp_path / "replay.csv", rows)
    assert not analyzer().analyze_trace(path)["pass"]
    report = analyzer().analyze_trace(path, profile="replay")
    assert report["pass"]
    assert not report["hardware_accepted"]


def test_cli_exit_codes_and_no_report_for_missing_trace(tmp_path):
    analyzer()
    source = write(tmp_path / "source.csv", samples())
    output = tmp_path / "report.json"
    good = subprocess.run([sys.executable, str(SCRIPT), "--trace", str(source),
                           "--output", str(output)], capture_output=True, text=True)
    assert good.returncode == 0, good.stderr
    assert json.loads(output.read_text())["pass"] is True
    write(source, samples(drift=.4))
    bad = subprocess.run([sys.executable, str(SCRIPT), "--trace", str(source),
                          "--output", str(output)], capture_output=True, text=True)
    assert bad.returncode == 1
    missing = subprocess.run([sys.executable, str(SCRIPT), "--trace", str(tmp_path / "absent.csv"),
                              "--output", str(tmp_path / "absent.json")], capture_output=True)
    assert missing.returncode == 2
    assert not (tmp_path / "absent.json").exists()


def insert_cached_command(rows, *, no_state=False, **changes):
    extra = dict(rows[100])
    extra.update(v3_state_sample_valid=0 if no_state else 1,
                 v3_status_flags=0 if no_state else 0x0F)
    extra.update(changes)
    rows.insert(101, extra)
    for i, row in enumerate(rows[:-1]):
        row["v3_transaction_sequence"] = i + 1
        row["v3_command_sequence"] = i
    return rows


@pytest.mark.parametrize("no_state", [False, True])
def test_every_sent_command_audits_control_even_without_new_state(tmp_path, no_state):
    rows = insert_cached_command(samples(), no_state=no_state, v3_control_enable=0)
    report = analyzer().analyze_trace(write(tmp_path / "control.csv", rows))
    assert not report["pass"]
    assert "control_enabled" in report["failed_criteria"]


def test_no_state_command_cannot_hide_missing_pitch_evidence(tmp_path):
    rows = insert_cached_command(samples(), no_state=True, v3_pitch_evidence_valid=0)
    module = analyzer()
    with pytest.raises(module.AnalysisError, match="pitch evidence"):
        module.analyze_trace(write(tmp_path / "evidence.csv", rows))


@pytest.mark.parametrize("status", [0x0C, 0x0D, 0x0E])
def test_invalid_imu_or_attitude_feedback_cannot_pass_without_fire(tmp_path, status):
    rows = samples()
    rows[120]["v3_status_flags"] = status
    report = analyzer().analyze_trace(write(tmp_path / "imu.csv", rows))
    assert not report["pass"]
    assert "tracking_attitude" in report["failed_criteria"]
    assert report["counts"]["invalid_tracking_attitude_samples"] == 1


@pytest.mark.parametrize("key,value", [
    ("v3_command_sequence", "nan"), ("v3_command_sequence", 65536),
    ("v3_command_sequence", 1.5), ("v3_reference_time_ec_us", "nan"),
    ("v3_reference_time_ec_us", 2**32), ("v3_reference_time_ec_us", -1),
    ("v3_clock_offset_us", "nan"),
])
def test_sent_identity_and_clock_mapping_must_be_valid(tmp_path, key, value):
    rows = insert_cached_command(samples(), no_state=True, **{key: value})
    # The insertion helper assigns sequence IDs after applying changes.
    rows[101][key] = value
    module = analyzer()
    with pytest.raises(module.AnalysisError, match=key):
        module.analyze_trace(write(tmp_path / "identity.csv", rows))


def test_isolated_ec_drop_count_fails_acceptance(tmp_path):
    rows = samples()
    for row in rows[100:-1]:
        row["v3_rx_drop_count"] = 3
    report = analyzer().analyze_trace(write(tmp_path / "drops.csv", rows))
    assert not report["pass"]
    assert "ec_drops" in report["failed_criteria"]


def test_reference_epoch_is_not_replaced_by_cached_state_time(tmp_path):
    rows = samples(gain=.95, lag=.05)
    for row in rows[:-1]:
        row["v3_reference_time_ec_us"] = (row["v3_reference_time_ec_us"] - 40000) % 2**32
    report = analyzer().analyze_trace(write(tmp_path / "epoch-time.csv", rows))
    assert report["yaw"]["lag_s"] == pytest.approx(.09, abs=.001)
    assert report["yaw"]["gain"] == pytest.approx(.95, abs=.005)


@pytest.mark.parametrize("offset,rounded", [(1234.5, 1235), (-1234.5, -1235)])
def test_ec_time_wrap_and_offset_use_cpp_rounding(tmp_path, offset, rounded):
    rows = samples(gain=.95, lag=.05)
    anchor_us = 2**32 - 25000
    for row in rows[:-1]:
        row["v3_state_time_s"] += anchor_us / 1e6
        row["v3_telemetry_time_s"] += anchor_us / 1e6
        row["v3_reference_time_ec_us"] = (row["v3_reference_time_ec_us"] + anchor_us + rounded) % 2**32
        row["v3_clock_offset_us"] = offset
        row["v3_command_sequence"] = (row["v3_command_sequence"] + 65530) % 65536
    report = analyzer().analyze_trace(write(tmp_path / "wrap.csv", rows))
    assert report["yaw"]["lag_s"] == pytest.approx(.05, abs=.001)
    assert report["alignment"]["first_reference_host_time_s"] == pytest.approx(anchor_us / 1e6, abs=1e-7, rel=0)


def test_reference_without_nearby_feedback_rejected(tmp_path):
    rows = insert_cached_command(samples(), no_state=True, v3_reference_time_ec_us=1400000)
    module = analyzer()
    with pytest.raises(module.AnalysisError, match="pair|mapping"):
        module.analyze_trace(write(tmp_path / "unpaired.csv", rows))


def test_command_only_and_state_only_rows_form_independent_timelines(tmp_path):
    original = samples()
    rows = []
    for row in original[:-1]:
        command = dict(row)
        command.update(v3_state_sample_valid=0, v3_status_flags=0, v3_telemetry_valid=0)
        feedback = dict(row)
        feedback.update(v3_reference_sent=0)
        rows.extend([command, feedback])
    for i, row in enumerate(rows):
        row["v3_transaction_sequence"] = i + 1
    rows.append(original[-1])
    report = analyzer().analyze_trace(write(tmp_path / "async.csv", rows))
    assert report["pass"]
    assert report["command_samples"] == 401
    assert report["state_samples"] == 401
    assert report["yaw"]["gain"] == pytest.approx(1)


def test_no_state_command_pitch_excursion_is_not_lost(tmp_path):
    rows = insert_cached_command(samples(), no_state=True, v3_reference_time_ec_us=1005000,
                                 v3_pitch_ref_rad=math.radians(-1.6))
    report = analyzer().analyze_trace(write(tmp_path / "pitch-command.csv", rows))
    assert not report["pass"]
    assert report["pitch_reference_events"] == 402
    assert report["pitch_decomposition"]["unexplained_drift_deg"] == pytest.approx(.4)


def test_replay_does_not_exempt_unsafe_fire_request_on_no_state_row(tmp_path):
    rows = insert_cached_command(samples(), no_state=True, v3_control_enable=0, v3_fire_request=1)
    report = analyzer().analyze_trace(write(tmp_path / "unsafe-request.csv", rows), profile="replay")
    assert not report["pass"]
    assert report["counts"]["unsafe_fire_request_events"] == 1


@pytest.mark.parametrize("changes,match", [
    ({"v3_clock_sync_valid": 0}, "synchronized"),
    ({"v3_clock_offset_us": 2**32}, "clock_offset"),
    ({"v3_reference_time_ec_us": 990000}, "monotonic"),
    ({"v3_reference_time_ec_us": 1000000, "v3_yaw_ref_rad": 1}, "conflicting"),
    ({"v3_status_flags": 0x10}, "without valid state"),
    ({"v3_pose_epoch": 8}, "epoch"),
])
def test_ambiguous_no_state_reference_cannot_be_aligned(tmp_path, changes, match):
    rows = insert_cached_command(samples(), no_state=True, **changes)
    module = analyzer()
    with pytest.raises(module.AnalysisError, match=match):
        module.analyze_trace(write(tmp_path / "ambiguous.csv", rows))


@pytest.mark.parametrize("sequence", [99, 100])
def test_sent_command_sequence_reorder_or_duplicate_rejected(tmp_path, sequence):
    rows = insert_cached_command(samples(), no_state=True)
    rows[101]["v3_command_sequence"] = sequence
    module = analyzer()
    with pytest.raises(module.AnalysisError, match="v3_command_sequence"):
        module.analyze_trace(write(tmp_path / "reordered-command.csv", rows))


@pytest.mark.parametrize("status", [0x0C, 0])
def test_invalid_attitude_outside_interpolated_span_is_still_audited(tmp_path, status):
    rows = samples()
    for row in rows[:-1]:
        row["v3_reference_time_ec_us"] += 40000
    rows[0]["v3_status_flags"] = status
    report = analyzer().analyze_trace(write(tmp_path / "edge-imu.csv", rows))
    assert report["alignment"]["feedback_outside_reference_span"] == 4
    assert report["counts"]["invalid_tracking_attitude_samples"] == 1
    assert not report["pass"]


def test_lag_includes_feedback_receive_latency(tmp_path):
    rows = samples(lag=.02)
    for row in rows[:-1]:
        row["v3_state_time_s"] += .03
        row["v3_telemetry_time_s"] += .03
    report = analyzer().analyze_trace(write(tmp_path / "receive-latency.csv", rows))
    assert report["yaw"]["lag_s"] == pytest.approx(.05, abs=.001)
    assert report["yaw"]["gain"] == pytest.approx(1, abs=.001)
