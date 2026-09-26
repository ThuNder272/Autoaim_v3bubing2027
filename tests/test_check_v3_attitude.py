"""Synthetic gate tests for tools/check_v3_attitude.py (Task 16)."""

from __future__ import annotations

import csv
import math
from pathlib import Path

import pytest

from tools.check_v3_attitude import (
    AnalysisError,
    REPORT_KEYS,
    check_attitude,
    main,
    yaw_pitch_from_quaternion,
)


DEG = math.pi / 180.0
FIELDNAMES = [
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
    "v3_yaw_rate_actual_rad_s",
    "v3_pitch_rate_actual_rad_s",
    "v3_status_flags",
    "v3_event_new",
    "v3_reference_sent",
    "v3_send_status",
    "v3_pose_epoch",
    "v3_fire_request",
]


def axis_angle(ax: float, ay: float, az: float, angle: float) -> tuple[float, float, float, float]:
    half = 0.5 * angle
    s = math.sin(half)
    return (math.cos(half), ax * s, ay * s, az * s)


def multiply(
    lhs: tuple[float, float, float, float],
    rhs: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    lw, lx, ly, lz = lhs
    rw, rx, ry, rz = rhs
    return (
        lw * rw - lx * rx - ly * ry - lz * rz,
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
    )


def yaw_q(angle: float) -> tuple[float, float, float, float]:
    return axis_angle(0.0, 0.0, 1.0, angle)


def pitch_q(angle: float) -> tuple[float, float, float, float]:
    return axis_angle(0.0, 1.0, 0.0, angle)


def pose_quaternion(yaw_rad: float, pitch_down_rad: float) -> tuple[float, float, float, float]:
    # Match V3AimWorld / host tests: ZYX with yaw about +Z, pitch about +Y.
    return multiply(yaw_q(yaw_rad), pitch_q(pitch_down_rad))


def write_trace(
    path: Path,
    samples: list[dict],
) -> Path:
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDNAMES)
        writer.writeheader()
        for sample in samples:
            writer.writerow(sample)
    return path


def make_sample(
    *,
    index: int,
    time_s: float,
    yaw_rad: float,
    pitch_down_rad: float,
    pose_epoch: int = 7,
    status_flags: int = 0,
    fire_request: int = 0,
    reference_sent: bool = True,
    reference_epoch: int | None = None,
    quat_override: tuple[float, float, float, float] | None = None,
    yaw_override: float | None = None,
    pitch_override: float | None = None,
) -> dict:
    qw, qx, qy, qz = quat_override if quat_override is not None else pose_quaternion(
        yaw_rad, pitch_down_rad
    )
    return {
        "v3_state_sample_valid": 1,
        "v3_state_sequence": index % 65_536,
        "v3_state_time_s": f"{time_s:.9f}",
        "v3_state_pose_epoch": pose_epoch,
        "v3_state_qw": qw,
        "v3_state_qx": qx,
        "v3_state_qy": qy,
        "v3_state_qz": qz,
        "v3_yaw_actual_rad": yaw_rad if yaw_override is None else yaw_override,
        "v3_pitch_actual_rad": (
            pitch_down_rad if pitch_override is None else pitch_override
        ),
        "v3_yaw_rate_actual_rad_s": 0.0,
        "v3_pitch_rate_actual_rad_s": 0.0,
        "v3_status_flags": status_flags,
        "v3_event_new": 1,
        "v3_reference_sent": int(reference_sent),
        "v3_send_status": 0 if reference_sent else 3,
        "v3_pose_epoch": pose_epoch if reference_epoch is None else reference_epoch,
        "v3_fire_request": fire_request,
    }


def sample_rate_motion(
    *,
    start_index: int,
    t0: float,
    duration_s: float,
    yaw0: float,
    pitch0: float,
    peak_yaw: float,
    peak_pitch: float,
    pose_epoch: int = 7,
    hz: float = 100.0,
) -> list[dict]:
    """Go to a peak attitude at mid-segment and return to the start pose."""
    count = int(round(duration_s * hz)) + 1
    samples: list[dict] = []
    for offset in range(count):
        frac = offset / (count - 1)
        envelope = math.sin(math.pi * frac)
        yaw = yaw0 + (peak_yaw - yaw0) * envelope
        pitch = pitch0 + (peak_pitch - pitch0) * envelope
        samples.append(
            make_sample(
                index=start_index + offset,
                time_s=t0 + offset / hz,
                yaw_rad=yaw,
                pitch_down_rad=pitch,
                pose_epoch=pose_epoch,
            )
        )
    return samples


def sample_hold(
    *,
    start_index: int,
    t0: float,
    duration_s: float,
    yaw_rad: float,
    pitch_down_rad: float,
    pose_epoch: int = 7,
    hz: float = 100.0,
) -> list[dict]:
    count = int(round(duration_s * hz)) + 1
    return [
        make_sample(
            index=start_index + offset,
            time_s=t0 + offset / hz,
            yaw_rad=yaw_rad,
            pitch_down_rad=pitch_down_rad,
            pose_epoch=pose_epoch,
        )
        for offset in range(count)
    ]


def concatenate(segments: list[list[dict]]) -> list[dict]:
    out: list[dict] = []
    for segment in segments:
        if not out:
            out.extend(segment)
            continue
        # Drop the duplicated shared boundary sample when segments abut.
        if math.isclose(
            float(segment[0]["v3_state_time_s"]),
            float(out[-1]["v3_state_time_s"]),
            abs_tol=1e-12,
        ):
            out.extend(segment[1:])
        else:
            out.extend(segment)
    for index, row in enumerate(out):
        row["v3_state_sequence"] = index % 65_536
    return out


def default_passing_trace(path: Path) -> tuple[Path, dict[str, tuple[float, float]]]:
    """Build a full synthetic capture with four motions, stillness, and re-zero."""
    stillness = sample_hold(
        start_index=0, t0=0.0, duration_s=60.0, yaw_rad=0.0, pitch_down_rad=0.0
    )
    left = sample_rate_motion(
        start_index=len(stillness),
        t0=60.0,
        duration_s=4.0,
        yaw0=0.0,
        pitch0=0.0,
        peak_yaw=15.0 * DEG,
        peak_pitch=0.0,
    )
    right = sample_rate_motion(
        start_index=0,
        t0=64.0,
        duration_s=4.0,
        yaw0=0.0,
        pitch0=0.0,
        peak_yaw=-15.0 * DEG,
        peak_pitch=0.0,
    )
    down = sample_rate_motion(
        start_index=0,
        t0=68.0,
        duration_s=4.0,
        yaw0=0.0,
        pitch0=0.0,
        peak_yaw=0.0,
        peak_pitch=10.0 * DEG,
    )
    up = sample_rate_motion(
        start_index=0,
        t0=72.0,
        duration_s=4.0,
        yaw0=0.0,
        pitch0=0.0,
        peak_yaw=0.0,
        peak_pitch=-10.0 * DEG,
    )
    pre_rezero = sample_hold(
        start_index=0,
        t0=76.0,
        duration_s=1.0,
        yaw_rad=12.0 * DEG,
        pitch_down_rad=-3.0 * DEG,
        pose_epoch=7,
    )
    post_rezero = sample_hold(
        start_index=0,
        t0=77.0,
        duration_s=1.0,
        yaw_rad=0.0,
        pitch_down_rad=-3.0 * DEG,
        pose_epoch=8,
    )
    # One stale-command window after re-zero: epoch mismatch, fire forced off.
    stale = [
        make_sample(
            index=0,
            time_s=78.0 + i * 0.01,
            yaw_rad=0.0,
            pitch_down_rad=-3.0 * DEG,
            pose_epoch=8,
            reference_epoch=7,
            status_flags=1 << 8,
            fire_request=0,
        )
        for i in range(50)
    ]
    samples = concatenate(
        [stillness, left, right, down, up, pre_rezero, post_rezero, stale]
    )
    segments = {
        "stillness": (0.0, 60.0),
        "left": (60.0, 64.0),
        "right": (64.0, 68.0),
        "down": (68.0, 72.0),
        "up": (72.0, 76.0),
        "epoch_reset": (76.0, 78.5),
    }
    return write_trace(path, samples), segments


def assert_stable_schema(report: dict) -> None:
    assert tuple(report) == REPORT_KEYS
    assert type(report["left_ok"]) is bool
    assert type(report["right_ok"]) is bool
    assert type(report["down_ok"]) is bool
    assert type(report["up_ok"]) is bool
    assert type(report["quaternion_agreement_ok"]) is bool
    assert type(report["stillness_ok"]) is bool
    assert type(report["epoch_reset_ok"]) is bool
    assert type(report["max_quat_angle_error_deg"]) is float
    assert type(report["pass"]) is bool


def test_yaw_pitch_from_quaternion_matches_v3_aim_world_convention() -> None:
    yaw_rad = 0.5
    pitch_down_rad = 0.2
    qw, qx, qy, qz = pose_quaternion(yaw_rad, pitch_down_rad)
    derived_yaw, derived_pitch = yaw_pitch_from_quaternion(qw, qx, qy, qz)
    assert derived_yaw == pytest.approx(yaw_rad, abs=1e-6)
    assert derived_pitch == pytest.approx(pitch_down_rad, abs=1e-6)


def test_valid_four_motion_trace_passes_with_exact_schema(tmp_path: Path) -> None:
    trace, segments = default_passing_trace(tmp_path / "pass.csv")
    report = check_attitude(trace, segments=segments)

    assert_stable_schema(report)
    assert report["left_ok"] is True
    assert report["right_ok"] is True
    assert report["down_ok"] is True
    assert report["up_ok"] is True
    assert report["quaternion_agreement_ok"] is True
    assert report["stillness_ok"] is True
    assert report["epoch_reset_ok"] is True
    assert report["max_quat_angle_error_deg"] < 0.2
    assert report["pass"] is True


@pytest.mark.parametrize(
    ("motion", "peak_yaw_deg", "peak_pitch_deg"),
    [
        ("left", 15.0, 0.0),
        ("right", -15.0, 0.0),
        ("down", 0.0, 10.0),
        ("up", 0.0, -10.0),
    ],
)
def test_each_signed_motion_passes_in_isolation(
    tmp_path: Path,
    motion: str,
    peak_yaw_deg: float,
    peak_pitch_deg: float,
) -> None:
    samples = sample_rate_motion(
        start_index=0,
        t0=0.0,
        duration_s=4.0,
        yaw0=0.0,
        pitch0=0.0,
        peak_yaw=peak_yaw_deg * DEG,
        peak_pitch=peak_pitch_deg * DEG,
    )
    segments = {
        "stillness": (0.0, 0.0),  # unused path: pass=False unless all required
        motion: (0.0, 4.0),
    }
    # For isolation, call the motion helper through the full checker with only
    # that motion required via check_motion path exposed by report flags.
    report = check_attitude(
        write_trace(tmp_path / f"{motion}.csv", samples),
        segments={motion: (0.0, 4.0)},
        require_all=False,
    )
    assert report[f"{motion}_ok"] is True
    assert report["quaternion_agreement_ok"] is True


@pytest.mark.parametrize(
    ("motion", "peak_yaw_deg", "peak_pitch_deg"),
    [
        ("left", -15.0, 0.0),  # wrong sign
        ("right", 15.0, 0.0),
        ("down", 0.0, -10.0),
        ("up", 0.0, 10.0),
        ("left", 15.0, 3.0),  # cross-axis pitch
        ("right", -15.0, -3.0),
        ("down", 3.0, 10.0),  # cross-axis yaw
        ("up", -3.0, -10.0),
        ("left", 3.0, 0.0),  # too small primary excursion
    ],
)
def test_wrong_sign_cross_axis_or_small_motion_fails(
    tmp_path: Path,
    motion: str,
    peak_yaw_deg: float,
    peak_pitch_deg: float,
) -> None:
    samples = sample_rate_motion(
        start_index=0,
        t0=0.0,
        duration_s=4.0,
        yaw0=0.0,
        pitch0=0.0,
        peak_yaw=peak_yaw_deg * DEG,
        peak_pitch=peak_pitch_deg * DEG,
    )
    report = check_attitude(
        write_trace(tmp_path / f"bad-{motion}.csv", samples),
        segments={motion: (0.0, 4.0)},
        require_all=False,
    )
    assert report[f"{motion}_ok"] is False
    assert report["pass"] is False


def test_quaternion_versus_transmitted_angle_agreement_within_0_2_deg(
    tmp_path: Path,
) -> None:
    good = sample_hold(
        start_index=0, t0=0.0, duration_s=1.0, yaw_rad=0.1, pitch_down_rad=-0.05
    )
    report = check_attitude(
        write_trace(tmp_path / "agree.csv", good),
        segments={"stillness": (0.0, 1.0)},
        require_all=False,
        stillness_min_duration_s=1.0,
    )
    assert report["quaternion_agreement_ok"] is True
    assert report["max_quat_angle_error_deg"] < 0.2

    bad = [
        make_sample(
            index=i,
            time_s=i * 0.01,
            yaw_rad=0.0,
            pitch_down_rad=0.0,
            yaw_override=0.5 * DEG,  # 0.5 deg mismatch > 0.2
        )
        for i in range(100)
    ]
    report_bad = check_attitude(
        write_trace(tmp_path / "disagree.csv", bad),
        segments={"stillness": (0.0, 0.99)},
        require_all=False,
        stillness_min_duration_s=0.5,
    )
    assert report_bad["quaternion_agreement_ok"] is False
    assert report_bad["max_quat_angle_error_deg"] > 0.2
    assert report_bad["pass"] is False


def test_stillness_requires_stable_sixty_seconds(tmp_path: Path) -> None:
    stable = sample_hold(
        start_index=0, t0=0.0, duration_s=60.0, yaw_rad=0.01, pitch_down_rad=-0.01
    )
    report = check_attitude(
        write_trace(tmp_path / "still-ok.csv", stable),
        segments={"stillness": (0.0, 60.0)},
        require_all=False,
    )
    assert report["stillness_ok"] is True

    jumpy = sample_hold(
        start_index=0, t0=0.0, duration_s=60.0, yaw_rad=0.0, pitch_down_rad=0.0
    )
    jumpy[3000] = make_sample(
        index=3000, time_s=30.0, yaw_rad=2.0 * DEG, pitch_down_rad=0.0
    )
    report_jump = check_attitude(
        write_trace(tmp_path / "still-jump.csv", jumpy),
        segments={"stillness": (0.0, 60.0)},
        require_all=False,
    )
    assert report_jump["stillness_ok"] is False
    assert report_jump["pass"] is False


def test_chassis_motion_with_inertially_fixed_gun_is_not_left_motion(
    tmp_path: Path,
) -> None:
    # Angles unchanged: chassis may have moved, but gun stayed fixed in aim_world.
    samples = sample_hold(
        start_index=0, t0=0.0, duration_s=4.0, yaw_rad=0.0, pitch_down_rad=0.0
    )
    report = check_attitude(
        write_trace(tmp_path / "chassis-fixed.csv", samples),
        segments={"left": (0.0, 4.0)},
        require_all=False,
    )
    assert report["left_ok"] is False
    assert report["pass"] is False


def test_epoch_reset_increments_epoch_preserves_pitch_and_blocks_fire(
    tmp_path: Path,
) -> None:
    pre = sample_hold(
        start_index=0,
        t0=0.0,
        duration_s=1.0,
        yaw_rad=0.4,
        pitch_down_rad=-0.1,
        pose_epoch=10,
    )
    post = sample_hold(
        start_index=0,
        t0=1.0,
        duration_s=1.0,
        yaw_rad=0.0,
        pitch_down_rad=-0.1,
        pose_epoch=11,
    )
    stale = [
        make_sample(
            index=0,
            time_s=2.0 + i * 0.01,
            yaw_rad=0.0,
            pitch_down_rad=-0.1,
            pose_epoch=11,
            reference_epoch=10,
            status_flags=1 << 8,
            fire_request=1,  # EC must keep FIRE_OUTPUT clear despite this request.
        )
        for i in range(20)
    ]
    samples = concatenate([pre, post, stale])
    report = check_attitude(
        write_trace(tmp_path / "rezero.csv", samples),
        segments={"epoch_reset": (0.0, 2.2)},
        require_all=False,
    )
    assert report["epoch_reset_ok"] is True

    # Heading not zeroed, or pitch spuriously zeroed → fail.
    bad_post = sample_hold(
        start_index=0,
        t0=1.0,
        duration_s=1.0,
        yaw_rad=0.2,
        pitch_down_rad=0.0,
        pose_epoch=11,
    )
    bad = concatenate([pre, bad_post])
    report_bad = check_attitude(
        write_trace(tmp_path / "rezero-bad.csv", bad),
        segments={"epoch_reset": (0.0, 2.0)},
        require_all=False,
    )
    assert report_bad["epoch_reset_ok"] is False
    assert report_bad["pass"] is False

    zeroed_pitch = concatenate([pre, [dict(s, v3_pitch_actual_rad=0.0) for s in post], stale])
    # This deliberately violates the gravity-preserving reset even if yaw is zero.
    assert check_attitude(
        write_trace(tmp_path / "tilt-erased.csv", zeroed_pitch),
        segments={"epoch_reset": (0.0, 2.2)}, require_all=False,
    )["epoch_reset_ok"] is False


def test_epoch_reset_requires_a_sent_old_epoch_reference(tmp_path: Path) -> None:
    pre = sample_hold(
        start_index=0, t0=0.0, duration_s=0.1,
        yaw_rad=0.4, pitch_down_rad=0.0, pose_epoch=10,
    )
    post = sample_hold(
        start_index=0, t0=0.1, duration_s=0.1,
        yaw_rad=0.0, pitch_down_rad=0.0, pose_epoch=11,
    )
    for row in post:
        row["v3_reference_sent"] = 0
        row["v3_send_status"] = 3
    trace = write_trace(tmp_path / "no-stale.csv", concatenate([pre, post]))
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.2)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is False


def test_epoch_reset_rejects_unsent_stale_reference(tmp_path: Path) -> None:
    pre = sample_hold(
        start_index=0, t0=0.0, duration_s=0.1,
        yaw_rad=0.4, pitch_down_rad=0.0, pose_epoch=10,
    )
    post = sample_hold(
        start_index=0, t0=0.1, duration_s=0.1,
        yaw_rad=0.0, pitch_down_rad=0.0, pose_epoch=11,
    )
    for row in post:
        row["v3_pose_epoch"] = 10
        row["v3_status_flags"] = 1 << 8
        row["v3_reference_sent"] = 0
        row["v3_send_status"] = 3
    trace = write_trace(tmp_path / "unsent-stale.csv", concatenate([pre, post]))
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.2)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is False


def test_epoch_reset_requires_fresh_mismatch_state_after_stale_send(
    tmp_path: Path,
) -> None:
    pre = sample_hold(
        start_index=0, t0=0.0, duration_s=0.1,
        yaw_rad=0.4, pitch_down_rad=0.0, pose_epoch=10,
    )
    post = sample_hold(
        start_index=0, t0=0.1, duration_s=0.1,
        yaw_rad=0.0, pitch_down_rad=0.0, pose_epoch=11,
    )
    samples = concatenate([pre, post])
    # The status on the stale-send event is the same cached EC state as the
    # preceding event. No state response to that command was captured.
    samples[-1]["v3_status_flags"] = 1 << 8
    stale = make_sample(
        index=len(samples) - 1, time_s=0.2,
        yaw_rad=0.0, pitch_down_rad=0.0, pose_epoch=11,
        reference_epoch=10, status_flags=1 << 8,
    )
    stale["v3_state_sequence"] = samples[-1]["v3_state_sequence"]
    samples.append(stale)
    trace = write_trace(tmp_path / "no-response.csv", samples)
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.2)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is False


def test_epoch_reset_accepts_cached_state_then_later_ec_mismatch(
    tmp_path: Path,
) -> None:
    pre = make_sample(
        index=0, time_s=0.00, yaw_rad=0.4, pitch_down_rad=0.0,
        pose_epoch=10,
    )
    post = make_sample(
        index=1, time_s=0.01, yaw_rad=0.0, pitch_down_rad=0.0,
        pose_epoch=11,
    )
    stale = dict(post)
    stale["v3_pose_epoch"] = 10
    stale["v3_fire_request"] = 1
    response = make_sample(
        index=2, time_s=0.02, yaw_rad=0.0, pitch_down_rad=0.0,
        pose_epoch=11, status_flags=1 << 8,
    )
    trace = write_trace(tmp_path / "cached-then-mismatch.csv", [
        pre, post, stale, response,
    ])
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.02)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is True


def test_epoch_reset_rejects_ec_fire_output_even_without_host_fire_request(
    tmp_path: Path,
) -> None:
    pre = sample_hold(
        start_index=0, t0=0.0, duration_s=0.1,
        yaw_rad=0.4, pitch_down_rad=0.0, pose_epoch=10,
    )
    post = sample_hold(
        start_index=0, t0=0.1, duration_s=0.1,
        yaw_rad=0.0, pitch_down_rad=0.0, pose_epoch=11,
    )
    for row in post:
        row["v3_pose_epoch"] = 10
        row["v3_status_flags"] = (1 << 8) | (1 << 7)
        row["v3_fire_request"] = 0
    trace = write_trace(tmp_path / "ec-fire.csv", concatenate([pre, post]))
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.2)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is False


def test_epoch_reset_requires_ec_mismatch_response(tmp_path: Path) -> None:
    pre = sample_hold(
        start_index=0, t0=0.0, duration_s=0.1,
        yaw_rad=0.4, pitch_down_rad=0.0, pose_epoch=10,
    )
    post = sample_hold(
        start_index=0, t0=0.1, duration_s=0.2,
        yaw_rad=0.0, pitch_down_rad=0.0, pose_epoch=11,
    )
    post[1]["v3_pose_epoch"] = 10
    trace = write_trace(tmp_path / "no-mismatch.csv", concatenate([pre, post]))
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.3)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is False


@pytest.mark.parametrize("epochs", [[10, 11, 10], [10, 11, 10, 11]])
def test_epoch_reset_rejects_repeated_transitions(
    tmp_path: Path, epochs: list[int],
) -> None:
    samples = [
        make_sample(
            index=i, time_s=i * 0.01,
            yaw_rad=0.4 if i == 0 else 0.0,
            pitch_down_rad=0.0, pose_epoch=epoch,
            reference_epoch=10 if i >= 1 else epoch,
            status_flags=(1 << 8) if i >= 1 else 0,
        )
        for i, epoch in enumerate(epochs)
    ]
    trace = write_trace(tmp_path / "oscillation.csv", samples)
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, (len(epochs) - 1) * 0.01)},
        require_all=False,
    )
    assert report["epoch_reset_ok"] is False


def test_epoch_reset_accepts_single_uint16_wrap_with_stale_rejection(
    tmp_path: Path,
) -> None:
    samples = [
        make_sample(
            index=0, time_s=0.00, yaw_rad=0.4, pitch_down_rad=0.0,
            pose_epoch=65_535,
        ),
        make_sample(
            index=1, time_s=0.01, yaw_rad=0.0, pitch_down_rad=0.0,
            pose_epoch=0,
        ),
        make_sample(
            index=2, time_s=0.02, yaw_rad=0.0, pitch_down_rad=0.0,
            pose_epoch=0, reference_epoch=65_535,
        ),
        make_sample(
            index=3, time_s=0.03, yaw_rad=0.0, pitch_down_rad=0.0,
            pose_epoch=0, status_flags=1 << 8,
        ),
    ]
    trace = write_trace(tmp_path / "wrap.csv", samples)
    report = check_attitude(
        trace, segments={"epoch_reset": (0.0, 0.03)}, require_all=False,
    )
    assert report["epoch_reset_ok"] is True


@pytest.mark.parametrize(
    "minimum", [float("nan"), float("inf"), float("-inf"), -1.0, 0.0]
)
def test_invalid_stillness_duration_fails_closed_in_api_and_cli(
    tmp_path: Path, minimum: float, capsys,
) -> None:
    trace = write_trace(
        tmp_path / "short-still.csv",
        sample_hold(
            start_index=0, t0=0.0, duration_s=1.0,
            yaw_rad=0.0, pitch_down_rad=0.0,
        ),
    )
    with pytest.raises(AnalysisError):
        check_attitude(
            trace, segments={"stillness": (0.0, 1.0)},
            require_all=False, stillness_min_duration_s=minimum,
        )
    assert main([
        "--trace", str(trace), "--stillness", "0:1", "--partial",
        f"--stillness-min-duration-s={minimum}",
    ]) == 2
    assert "error:" in capsys.readouterr().err


def test_full_gate_cannot_lower_sixty_second_stillness_minimum(
    tmp_path: Path,
) -> None:
    trace, segments = default_passing_trace(tmp_path / "full-short.csv")
    segments["stillness"] = (0.0, 1.0)
    report = check_attitude(
        trace, segments=segments, stillness_min_duration_s=1.0,
    )
    assert report["stillness_ok"] is False
    assert report["pass"] is False
    partial = check_attitude(
        trace, segments={"stillness": (0.0, 1.0)},
        require_all=False, stillness_min_duration_s=1.0,
    )
    assert partial["stillness_ok"] is True


@pytest.mark.parametrize(
    "mutate",
    [
        pytest.param(lambda rows: rows.clear(), id="empty"),
        pytest.param(
            lambda rows: rows[0].pop("v3_state_qw"), id="missing-column-value"
        ),
        pytest.param(
            lambda rows: rows[0].__setitem__("v3_yaw_actual_rad", "nan"),
            id="nan-angle",
        ),
        pytest.param(
            lambda rows: rows[0].__setitem__("v3_state_qw", "inf"),
            id="inf-quaternion",
        ),
        pytest.param(
            lambda rows: rows[1].__setitem__("v3_state_time_s", "0.0"),
            id="non-increasing-time",
        ),
    ],
)
def test_malformed_input_fails_closed(tmp_path: Path, mutate) -> None:
    samples = sample_hold(
        start_index=0, t0=0.0, duration_s=1.0, yaw_rad=0.0, pitch_down_rad=0.0
    )
    mutate(samples)
    path = tmp_path / "malformed.csv"
    if samples:
        write_trace(path, samples)
    else:
        path.write_text("v3_state_time_s\n", encoding="utf-8")

    with pytest.raises(AnalysisError):
        check_attitude(path, segments={"stillness": (0.0, 1.0)}, require_all=False)


def test_missing_required_columns_fail_closed(tmp_path: Path) -> None:
    path = tmp_path / "short-header.csv"
    path.write_text("v3_state_time_s,v3_yaw_actual_rad\n0.0,0.0\n", encoding="utf-8")
    with pytest.raises(AnalysisError):
        check_attitude(path, segments={"left": (0.0, 0.0)}, require_all=False)
