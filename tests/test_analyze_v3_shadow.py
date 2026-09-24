import csv
import json
import math
import subprocess
import sys
from pathlib import Path

import pytest

from tools.analyze_v3_shadow import REPORT_KEYS, analyze_trace


FIELDNAMES = [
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
]


def write_trace(
    path: Path,
    *,
    sample_count: int = 60_001,
    duration_s: float = 600.0,
    mutate=None,
    complete: bool = True,
    telemetry_start_sequence: int = 0,
) -> Path:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        for index in range(sample_count):
            timestamp = duration_s * index / (sample_count - 1)
            row = {
                "status": "TRACKING",
                "v3_event_new": 1,
                "v3_transaction_sequence": index + 1,
                "v3_dropped_events_total": 0,
                "v3_send_status": 0,
                "v3_reference_sent": 1,
                "v3_control_enable": 0,
                "v3_fire_request": 0,
                "v3_pose_epoch": "7.000000",
                "v3_state_sample_valid": 1,
                "v3_state_sequence": index % 65_536,
                "v3_state_time_s": f"{timestamp:.9f}",
                "v3_state_pose_epoch": 7,
                "v3_state_qw": 1.0,
                "v3_state_qx": 0.0,
                "v3_state_qy": 0.0,
                "v3_state_qz": 0.0,
                "v3_state_raw_q_norm": 1.0,
                "v3_status_flags": 0x0003,
                "v3_telemetry_valid": 1,
                "v3_telemetry_sequence": (telemetry_start_sequence + index // 5) % 65_536,
                "v3_telemetry_time_s": f"{duration_s * (index // 5) * 5 / (sample_count - 1):.9f}",
                "v3_rx_crc_error_count": 100,
                "v3_rx_drop_count": 200,
                "v3_link_crc_errors_total": 0,
                "v3_link_invalid_quaternion_frames_total": 0,
                "v3_link_duplicate_state_frames_total": 0,
                "v3_link_reordered_state_frames_total": 0,
                "v3_link_decode_invalid_state_frames_total": 0,
                "v3_link_post_lock_unsynced_state_frames_total": 0,
                "v3_link_unsafe_rejected_state_frames_total": 0,
                "v3_link_state_frames_total": index + 1,
                "v3_link_telemetry_frames_total": index // 5 + 1,
                "v3_clock_offset_us": 1000.0,
                "v3_clock_sync_valid": 1,
                "v3_trace_complete": 0,
            }
            if mutate is not None:
                mutate(index, row)
            writer.writerow(row)
        if complete:
            marker = dict(row)
            marker["v3_event_new"] = 0
            marker["v3_trace_complete"] = 1
            marker["status"] = "SHUTDOWN_COMPLETE"
            marker["v3_transaction_sequence"] = 0
            marker["v3_reference_sent"] = 0
            marker["v3_control_enable"] = 0
            marker["v3_fire_request"] = 0
            marker["v3_dropped_events_total"] = 0
            marker["v3_send_status"] = -1
            marker["v3_clock_sync_valid"] = 0
            marker["v3_state_sample_valid"] = 0
            marker["v3_state_sequence"] = 0
            marker["v3_state_pose_epoch"] = 0
            marker["v3_telemetry_valid"] = 0
            marker["v3_telemetry_sequence"] = 0
            marker["v3_rx_crc_error_count"] = 0
            marker["v3_rx_drop_count"] = 0
            marker["v3_status_flags"] = 0
            writer.writerow(marker)
    return path


def assert_stable_schema(report: dict) -> None:
    assert tuple(report) == REPORT_KEYS
    assert type(report["duration_s"]) is float
    assert type(report["state_rate_hz"]) is float
    assert type(report["max_state_gap_ms"]) is float
    assert type(report["crc_error_delta"]) is int
    assert type(report["drop_delta"]) is int
    assert type(report["epoch_mismatch_count"]) is int
    assert type(report["quaternion_invalid_count"]) is int
    assert type(report["clock_offset_jitter_ms"]) is float
    assert type(report["shadow_fire_output_count"]) is int
    assert type(report["pass"]) is bool


def test_valid_ten_minute_shadow_trace_passes_with_exact_schema(tmp_path: Path) -> None:
    report = analyze_trace(write_trace(tmp_path / "pass.csv"))

    assert_stable_schema(report)
    assert report == {
        "duration_s": 600.0,
        "state_rate_hz": 100.0,
        "max_state_gap_ms": pytest.approx(10.0),
        "crc_error_delta": 0,
        "drop_delta": 0,
        "epoch_mismatch_count": 0,
        "quaternion_invalid_count": 0,
        "clock_offset_jitter_ms": 0.0,
        "shadow_fire_output_count": 0,
        "pass": True,
    }


def test_hidden_unsafe_state_sequence_gap_fails_closed(tmp_path: Path) -> None:
    def hide_state(index: int, row: dict) -> None:
        if index >= 30_000:
            row["v3_state_sequence"] = (index + 1) % 65_536

    report = analyze_trace(write_trace(tmp_path / "hidden-fire-state.csv", mutate=hide_state))

    assert report["pass"] is False


def test_state_hidden_before_first_sample_fails_count_audit(tmp_path: Path) -> None:
    def hide_first_state(index: int, row: dict) -> None:
        row["v3_state_sequence"] = (index + 2) % 65_536
        row["v3_link_state_frames_total"] = index + 2

    report = analyze_trace(write_trace(tmp_path / "hidden-first-state.csv", mutate=hide_first_state))

    assert report["pass"] is False


def test_telemetry_hidden_before_first_sample_fails_count_audit(tmp_path: Path) -> None:
    def hide_first_telemetry(index: int, row: dict) -> None:
        row["v3_telemetry_sequence"] = (index // 5 + 1) % 65_536
        row["v3_link_telemetry_frames_total"] = index // 5 + 2

    report = analyze_trace(
        write_trace(tmp_path / "hidden-first-telemetry.csv", mutate=hide_first_telemetry)
    )

    assert report["pass"] is False


def test_packet_after_last_event_before_shutdown_fails_count_audit(tmp_path: Path) -> None:
    path = write_trace(tmp_path / "late-state.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[-1]["v3_link_state_frames_total"] = 60_002
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)

    assert analyze_trace(path)["pass"] is False


@pytest.mark.parametrize("counter", [
    "v3_link_duplicate_state_frames_total",
    "v3_link_reordered_state_frames_total",
    "v3_link_decode_invalid_state_frames_total",
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_unsafe_rejected_state_frames_total",
])
def test_rejected_state_is_not_hidden_by_accepted_sequence(tmp_path: Path, counter: str) -> None:
    def reject_state(index: int, row: dict) -> None:
        if index >= 30_000:
            row[counter] = 1

    assert analyze_trace(write_trace(tmp_path / "rejected-state.csv", mutate=reject_state))["pass"] is False


def test_rejected_state_after_last_event_is_audited_at_shutdown(tmp_path: Path) -> None:
    path = write_trace(tmp_path / "late-rejected.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[-1]["v3_link_duplicate_state_frames_total"] = "1"
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)
    assert analyze_trace(path)["pass"] is False


@pytest.mark.parametrize("counter", [
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_unsafe_rejected_state_frames_total",
])
def test_unsynced_or_unsafe_rejected_state_fails_closed(tmp_path: Path, counter: str) -> None:
    def reject_state(index: int, row: dict) -> None:
        if index >= 30_000:
            row[counter] = 1

    assert analyze_trace(write_trace(tmp_path / "unsynced-state.csv", mutate=reject_state))["pass"] is False


@pytest.mark.parametrize("counter", [
    "v3_link_post_lock_unsynced_state_frames_total",
    "v3_link_unsafe_rejected_state_frames_total",
])
def test_rejected_state_seen_only_at_marker_fails_closed(tmp_path: Path, counter: str) -> None:
    path = write_trace(tmp_path / "presync-unsafe.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[-1][counter] = "1"
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)
    assert analyze_trace(path)["pass"] is False


def test_minutes_of_slow_telemetry_cannot_be_offset_by_burst(tmp_path: Path) -> None:
    packet_count = 0
    last_packet_index = 0

    def uneven_telemetry(index: int, row: dict) -> None:
        nonlocal packet_count, last_packet_index
        cadence = 14 if 20_000 <= index < 32_000 else 3 if 32_000 <= index < 44_000 else 5
        if index == 0 or index - last_packet_index >= cadence:
            packet_count += 1
            last_packet_index = index
        row["v3_telemetry_sequence"] = (packet_count - 1) % 65_536
        row["v3_telemetry_time_s"] = f"{last_packet_index / 100:.9f}"
        row["v3_link_telemetry_frames_total"] = packet_count

    assert analyze_trace(write_trace(tmp_path / "slow-stretch.csv", mutate=uneven_telemetry))["pass"] is False


def test_jittered_twenty_hertz_telemetry_passes(tmp_path: Path) -> None:
    packet_count = 0
    last_packet_index = 0

    def jittered_telemetry(index: int, row: dict) -> None:
        nonlocal packet_count, last_packet_index
        cadence = 4 if packet_count % 2 == 0 else 6
        if index == 0 or index - last_packet_index >= cadence:
            packet_count += 1
            last_packet_index = index
        row["v3_telemetry_sequence"] = (65_530 + packet_count - 1) % 65_536
        row["v3_telemetry_time_s"] = f"{last_packet_index / 100:.9f}"
        row["v3_link_telemetry_frames_total"] = packet_count

    assert analyze_trace(write_trace(tmp_path / "jitter-wrap.csv", mutate=jittered_telemetry))["pass"] is True


@pytest.mark.parametrize("field,value", [
    ("v3_transaction_sequence", "1"),
    ("v3_dropped_events_total", "1"),
    ("v3_reference_sent", "1"),
    ("v3_control_enable", "1"),
    ("v3_fire_request", "1"),
    ("v3_state_sample_valid", "1"),
    ("v3_telemetry_valid", "1"),
    ("v3_link_state_frames_total", "1"),
    ("v3_status_flags", "128"),
    ("v3_status_flags", "256"),
    ("v3_status_flags", "1"),
    ("v3_state_sequence", "1"),
    ("v3_telemetry_sequence", "1"),
    ("status", "SHUTDOWN_COMPLETE"),
])
def test_non_event_row_rejects_v3_transaction_values(
    tmp_path: Path, field: str, value: str
) -> None:
    path = write_trace(tmp_path / "non-event.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    extra = dict(rows[2])
    extra.update({
        "status": "TRACKING", "v3_event_new": "0", "v3_trace_complete": "0",
        "v3_transaction_sequence": "0", "v3_dropped_events_total": "0",
        "v3_send_status": "-1", "v3_clock_sync_valid": "0",
        "v3_reference_sent": "0", "v3_control_enable": "0", "v3_fire_request": "0",
        "v3_state_sample_valid": "0", "v3_telemetry_valid": "0",
        "v3_state_sequence": "0", "v3_state_pose_epoch": "0",
        "v3_telemetry_sequence": "0", "v3_rx_crc_error_count": "0",
        "v3_rx_drop_count": "0",
        "v3_link_state_frames_total": "0", "v3_link_telemetry_frames_total": "0",
        "v3_link_crc_errors_total": "0",
        "v3_link_invalid_quaternion_frames_total": "0",
        "v3_link_duplicate_state_frames_total": "0",
        "v3_link_reordered_state_frames_total": "0",
        "v3_link_decode_invalid_state_frames_total": "0",
        "v3_link_post_lock_unsynced_state_frames_total": "0",
        "v3_link_unsafe_rejected_state_frames_total": "0",
        "v3_status_flags": "0",
    })
    extra[field] = value
    rows.insert(2, extra)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)
    assert analyze_trace(path)["pass"] is False


def test_ordinary_non_event_row_with_zero_status_sentinel_passes(tmp_path: Path) -> None:
    path = write_trace(tmp_path / "ordinary-row.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    ordinary = {name: "0" for name in FIELDNAMES}
    ordinary["status"] = "TRACKING"
    ordinary["v3_send_status"] = "-1"
    rows.insert(2, ordinary)
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)
    assert analyze_trace(path)["pass"] is True


@pytest.mark.parametrize("field,value", [
    ("v3_dropped_events_total", "1"),
    ("v3_control_enable", "1"),
    ("v3_fire_request", "1"),
    ("v3_status_flags", "128"),
    ("v3_status_flags", "256"),
    ("v3_status_flags", "1"),
])
def test_completion_marker_rejects_contradictory_fields(
    tmp_path: Path, field: str, value: str
) -> None:
    path = write_trace(tmp_path / "marker-invariant.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[-1][field] = value
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)
    assert analyze_trace(path)["pass"] is False


def test_event_rejects_invalid_send_status(tmp_path: Path) -> None:
    def invalid_send(index: int, row: dict) -> None:
        if index == 30_000:
            row["v3_send_status"] = 999

    assert analyze_trace(write_trace(tmp_path / "invalid-send.csv", mutate=invalid_send))["pass"] is False


def test_unsent_event_cannot_carry_control_or_fire_flag(tmp_path: Path) -> None:
    def unsafe_unsent(index: int, row: dict) -> None:
        if index == 30_000:
            row["v3_send_status"] = 2
            row["v3_reference_sent"] = 0
            row["v3_control_enable"] = 1
            row["v3_fire_request"] = 1

    assert analyze_trace(write_trace(tmp_path / "unsafe-unsent.csv", mutate=unsafe_unsent))["pass"] is False


@pytest.mark.parametrize("stop_index", [1_000, 30_000])
def test_stale_telemetry_fails_closed(tmp_path: Path, stop_index: int) -> None:
    last_sequence = (stop_index // 5) % 65_536
    last_time = stop_index / 100.0

    def stop_telemetry(index: int, row: dict) -> None:
        if index >= stop_index:
            row["v3_telemetry_sequence"] = last_sequence
            row["v3_telemetry_time_s"] = f"{last_time:.9f}"

    report = analyze_trace(write_trace(tmp_path / "stale-telemetry.csv", mutate=stop_telemetry))

    assert report["pass"] is False


def test_telemetry_sequence_wrap_at_twenty_hertz_passes(tmp_path: Path) -> None:
    report = analyze_trace(
        write_trace(tmp_path / "telemetry-wrap.csv", telemetry_start_sequence=65_530)
    )

    assert report["pass"] is True


def test_hidden_telemetry_packet_sequence_gap_fails_closed(tmp_path: Path) -> None:
    def hide_packet(index: int, row: dict) -> None:
        if index >= 30_000:
            row["v3_telemetry_sequence"] = (index // 5 + 1) % 65_536

    assert analyze_trace(write_trace(tmp_path / "telemetry-gap.csv", mutate=hide_packet))["pass"] is False


def test_distinct_telemetry_counter_wrap_is_counted_once(tmp_path: Path) -> None:
    def wrap_counters(index: int, row: dict) -> None:
        row["v3_rx_crc_error_count"] = 65_535 if index < 30_000 else 0
        row["v3_rx_drop_count"] = 65_535 if index < 30_000 else 0

    report = analyze_trace(write_trace(tmp_path / "counter-wrap.csv", mutate=wrap_counters))

    assert report["crc_error_delta"] == 1
    assert report["drop_delta"] == 1
    assert report["pass"] is False


def test_missing_clean_shutdown_marker_fails_closed(tmp_path: Path) -> None:
    report = analyze_trace(write_trace(tmp_path / "no-completion.csv", complete=False))

    assert report["pass"] is False


def test_spoofed_completion_flag_without_shutdown_record_fails(tmp_path: Path) -> None:
    path = write_trace(tmp_path / "bad-completion.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    rows[-1]["status"] = "TRACKING"
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        writer.writerows(rows)

    assert analyze_trace(path)["pass"] is False


def test_truncated_non_event_tail_row_fails_closed(tmp_path: Path) -> None:
    path = write_trace(tmp_path / "truncated-tail.csv")
    with path.open("a", encoding="utf-8") as stream:
        stream.write("0\n")

    assert analyze_trace(path)["pass"] is False


@pytest.mark.parametrize("complete,exit_code", [(True, 0), (False, 2)])
def test_cli_reports_clean_completion_decision(
    tmp_path: Path, complete: bool, exit_code: int
) -> None:
    trace = write_trace(tmp_path / "cli.csv", complete=complete)
    output = tmp_path / "report.json"
    result = subprocess.run(
        [sys.executable, "tools/analyze_v3_shadow.py", "--trace", str(trace),
         "--output", str(output)],
        capture_output=True, text=True, check=False,
    )

    assert result.returncode == exit_code
    report = json.loads(output.read_text(encoding="utf-8"))
    assert_stable_schema(report)
    assert report["pass"] is complete


@pytest.mark.parametrize(
    ("sample_count", "expected_rate", "expected_pass"),
    [
        (57_001, 95.0, True),
        (63_001, 105.0, True),
        (57_000, 94.99833333333333, False),
        (63_002, 105.00166666666667, False),
    ],
)
def test_state_rate_boundaries(
    tmp_path: Path, sample_count: int, expected_rate: float, expected_pass: bool
) -> None:
    report = analyze_trace(
        write_trace(tmp_path / f"rate-{sample_count}.csv", sample_count=sample_count)
    )

    assert report["state_rate_hz"] == pytest.approx(expected_rate)
    assert report["pass"] is expected_pass


@pytest.mark.parametrize(
    ("duration_s", "expected_pass"),
    [(600.0, True), (599.999, False)],
)
def test_duration_boundary(
    tmp_path: Path, duration_s: float, expected_pass: bool
) -> None:
    sample_count = int(round(duration_s * 100.0)) + 1
    report = analyze_trace(
        write_trace(
            tmp_path / f"duration-{duration_s}.csv",
            sample_count=sample_count,
            duration_s=duration_s,
        )
    )

    assert report["duration_s"] == pytest.approx(duration_s)
    assert report["pass"] is expected_pass


@pytest.mark.parametrize(
    ("gap_s", "expected_pass"),
    [(0.029999, True), (0.030000, False)],
)
def test_max_state_gap_boundary(
    tmp_path: Path, gap_s: float, expected_pass: bool
) -> None:
    pivot = 30_000
    shift = gap_s - 0.01

    def add_gap(index: int, row: dict) -> None:
        if index >= pivot:
            row["v3_state_time_s"] = f"{float(row['v3_state_time_s']) + shift:.9f}"

    report = analyze_trace(write_trace(tmp_path / f"gap-{gap_s}.csv", mutate=add_gap))

    assert report["max_state_gap_ms"] == pytest.approx(gap_s * 1000.0)
    assert report["pass"] is expected_pass


@pytest.mark.parametrize(
    ("jitter_us", "expected_pass"),
    [(999.999, True), (1000.0, False)],
)
def test_clock_offset_jitter_boundary_after_warmup(
    tmp_path: Path, jitter_us: float, expected_pass: bool
) -> None:
    def add_offset_span(index: int, row: dict) -> None:
        if index >= 3_000:
            row["v3_clock_offset_us"] = 1000.0 + (jitter_us if index % 2 else 0.0)

    report = analyze_trace(
        write_trace(tmp_path / f"jitter-{jitter_us}.csv", mutate=add_offset_span)
    )

    assert report["clock_offset_jitter_ms"] == pytest.approx(jitter_us / 1000.0)
    assert report["pass"] is expected_pass


@pytest.mark.parametrize(
    ("name", "mutate", "metric"),
    [
        (
            "crc-growth",
            lambda index, row: row.update(
                {"v3_rx_crc_error_count": 101 if index == 60_000 else 100}
            ),
            "crc_error_delta",
        ),
        (
            "epoch-mismatch",
            lambda index, row: row.update(
                {"v3_pose_epoch": 8 if index == 30_000 else 7}
            ),
            "epoch_mismatch_count",
        ),
        (
            "invalid-quaternion",
            lambda index, row: row.update(
                {"v3_state_qw": 0.5 if index == 30_000 else 1.0}
            ),
            "quaternion_invalid_count",
        ),
        (
            "state-fire-output",
            lambda index, row: row.update(
                {"v3_status_flags": 0x0083 if index == 30_000 else 0x0003}
            ),
            "shadow_fire_output_count",
        ),
        (
            "reference-fire-request",
            lambda index, row: row.update(
                {"v3_fire_request": 1 if index == 30_000 else 0}
            ),
            "shadow_fire_output_count",
        ),
        (
            "control-enabled",
            lambda index, row: row.update(
                {"v3_control_enable": 1 if index == 30_000 else 0}
            ),
            "shadow_fire_output_count",
        ),
    ],
)
def test_required_failure_modes(
    tmp_path: Path, name: str, mutate, metric: str
) -> None:
    report = analyze_trace(write_trace(tmp_path / f"{name}.csv", mutate=mutate))

    assert report[metric] == 1
    assert report["pass"] is False


def test_drop_growth_is_reported_but_is_not_a_pass_criterion(tmp_path: Path) -> None:
    def grow_drop_counter(index: int, row: dict) -> None:
        if index == 60_000:
            row["v3_rx_drop_count"] = 203

    report = analyze_trace(write_trace(tmp_path / "drop-growth.csv", mutate=grow_drop_counter))

    assert report["drop_delta"] == 3
    assert report["pass"] is True


@pytest.mark.parametrize("field", ["v3_transaction_sequence", "v3_dropped_events_total"])
def test_lost_publisher_event_rejects_shadow_trace(tmp_path: Path, field: str) -> None:
    def lose_event(index: int, row: dict) -> None:
        if index >= 30_000:
            row[field] = index + 2 if field == "v3_transaction_sequence" else 1

    report = analyze_trace(write_trace(tmp_path / f"lost-{field}.csv", mutate=lose_event))

    assert report["pass"] is False


def test_wire_quaternion_norm_is_checked_before_decoder_normalization(tmp_path: Path) -> None:
    def normalize_bad_wire_quaternion(index: int, row: dict) -> None:
        if index == 30_000:
            row["v3_state_raw_q_norm"] = 0.95

    report = analyze_trace(
        write_trace(tmp_path / "normalized-bad-wire-q.csv", mutate=normalize_bad_wire_quaternion)
    )

    assert report["quaternion_invalid_count"] == 1
    assert report["pass"] is False


def test_crc_growth_cannot_be_hidden_by_later_counter_reset(tmp_path: Path) -> None:
    def grow_then_reset(index: int, row: dict) -> None:
        if 30_000 <= index < 45_000:
            row["v3_rx_crc_error_count"] = 101

    report = analyze_trace(write_trace(tmp_path / "crc-reset.csv", mutate=grow_then_reset))

    assert report["crc_error_delta"] > 0
    assert report["pass"] is False


def test_vision_parser_crc_growth_rejects_shadow_trace(tmp_path: Path) -> None:
    def grow_parser_crc(index: int, row: dict) -> None:
        if index >= 30_000:
            row["v3_link_crc_errors_total"] = 1

    report = analyze_trace(write_trace(tmp_path / "rx-crc.csv", mutate=grow_parser_crc))

    assert report["crc_error_delta"] == 1
    assert report["pass"] is False


def test_decoder_rejected_wire_quaternion_rejects_shadow_trace(tmp_path: Path) -> None:
    def reject_wire_quaternion(index: int, row: dict) -> None:
        if index >= 30_000:
            row["v3_link_invalid_quaternion_frames_total"] = 1

    report = analyze_trace(write_trace(tmp_path / "rejected-wire-q.csv", mutate=reject_wire_quaternion))

    assert report["quaternion_invalid_count"] == 1
    assert report["pass"] is False


def test_warmup_excludes_first_thirty_seconds_from_offset_jitter(tmp_path: Path) -> None:
    def warmup_noise(index: int, row: dict) -> None:
        timestamp = float(row["v3_state_time_s"])
        if timestamp < 30.0:
            row["v3_clock_offset_us"] = 10_000.0 if index % 2 else -10_000.0

    report = analyze_trace(write_trace(tmp_path / "warmup.csv", mutate=warmup_noise))

    assert report["clock_offset_jitter_ms"] == 0.0
    assert report["pass"] is True


def test_zero_offset_without_clock_sync_cannot_pass(tmp_path: Path) -> None:
    def lose_sync_after_warmup(index: int, row: dict) -> None:
        if index >= 3_000:
            row["v3_clock_offset_us"] = 0.0
            row["v3_clock_sync_valid"] = 0

    report = analyze_trace(write_trace(tmp_path / "no-sync.csv", mutate=lose_sync_after_warmup))

    assert report["pass"] is False


def test_multiple_unsafe_outputs_in_one_transaction_count_once(tmp_path: Path) -> None:
    def unsafe_transaction(index: int, row: dict) -> None:
        if index == 30_000:
            row["v3_control_enable"] = 1
            row["v3_fire_request"] = 1
            row["v3_status_flags"] = 0x0083

    report = analyze_trace(write_trace(tmp_path / "unsafe-transaction.csv", mutate=unsafe_transaction))

    assert report["shadow_fire_output_count"] == 1
    assert report["pass"] is False


@pytest.mark.parametrize(
    ("name", "mutate"),
    [
        (
            "non-monotonic-time",
            lambda index, row: row.update(
                {"v3_state_time_s": "299.98"} if index == 30_000 else {}
            ),
        ),
        (
            "non-monotonic-sequence",
            lambda index, row: row.update(
                {"v3_state_sequence": 123} if index == 30_000 else {}
            ),
        ),
        (
            "missing-value",
            lambda index, row: row.update(
                {"v3_state_qw": ""} if index == 30_000 else {}
            ),
        ),
        (
            "nan",
            lambda index, row: row.update(
                {"v3_clock_offset_us": "nan"} if index == 30_000 else {}
            ),
        ),
        (
            "inf",
            lambda index, row: row.update(
                {"v3_state_time_s": "inf"} if index == 30_000 else {}
            ),
        ),
        (
            "mixed-epoch",
            lambda index, row: row.update(
                {"v3_state_pose_epoch": 8, "v3_pose_epoch": 8}
                if index >= 30_000
                else {}
            ),
        ),
    ],
)
def test_malformed_or_ambiguous_input_fails_closed(
    tmp_path: Path, name: str, mutate
) -> None:
    report = analyze_trace(write_trace(tmp_path / f"{name}.csv", mutate=mutate))

    assert_stable_schema(report)
    assert report["pass"] is False
    assert all(
        math.isfinite(value)
        for key, value in report.items()
        if key != "pass"
    )


def test_empty_csv_fails_closed(tmp_path: Path) -> None:
    path = tmp_path / "empty.csv"
    path.write_text(",".join(FIELDNAMES) + "\n", encoding="utf-8")

    report = analyze_trace(path)

    assert_stable_schema(report)
    assert report["pass"] is False


def test_missing_column_fails_closed(tmp_path: Path) -> None:
    path = write_trace(tmp_path / "missing-column.csv")
    rows = list(csv.DictReader(path.open(newline="", encoding="utf-8")))
    reduced_fields = [field for field in FIELDNAMES if field != "v3_state_qz"]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=reduced_fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)

    report = analyze_trace(path)

    assert_stable_schema(report)
    assert report["pass"] is False


def test_no_sent_shadow_reference_fails_closed(tmp_path: Path) -> None:
    def suppress_references(_index: int, row: dict) -> None:
        row["v3_reference_sent"] = 0

    report = analyze_trace(
        write_trace(tmp_path / "no-reference.csv", mutate=suppress_references)
    )

    assert report["pass"] is False
