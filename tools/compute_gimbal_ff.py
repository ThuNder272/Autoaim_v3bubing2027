#!/usr/bin/env python3
"""Offline yaw feedforward helper for Scenario 8 bench tests.

Uses the electronic-control yaw identification:

  cmd_ff = (J * alpha + B * omega + Tf * sign(omega)) / C

Angle kinematics are in radians. Gravity term mgr is ignored for now.
"""

from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable, Sequence


@dataclass(frozen=True)
class YawFeedforwardParams:
    j: float = 0.0921  # kg*m^2
    b: float = 0.5756  # N*m*s/rad
    c: float = 0.00079  # N*m per cmd
    tf: float = 2.9718  # N*m


@dataclass(frozen=True)
class TrajectorySample:
    t_s: float
    theta_rad: float
    omega_rad_s: float
    alpha_rad_s2: float
    cmd_ff: float


def sign(value: float) -> float:
    if value > 0.0:
        return 1.0
    if value < 0.0:
        return -1.0
    return 0.0


def compute_cmd_ff(
    omega_rad_s: float,
    alpha_rad_s2: float,
    params: YawFeedforwardParams = YawFeedforwardParams(),
) -> float:
    tau = (
        params.j * alpha_rad_s2
        + params.b * omega_rad_s
        + params.tf * sign(omega_rad_s)
    )
    return tau / params.c


def differentiate_angles(
    times_s: Sequence[float],
    thetas_rad: Sequence[float],
    params: YawFeedforwardParams = YawFeedforwardParams(),
) -> list[TrajectorySample]:
    if len(times_s) != len(thetas_rad):
        raise ValueError("times and thetas must have the same length")
    if len(times_s) < 2:
        raise ValueError("need at least 2 samples")

    n = len(times_s)
    omegas = [0.0] * n
    alphas = [0.0] * n

    for i in range(n):
        if i == 0:
            dt = times_s[1] - times_s[0]
            if dt <= 0:
                raise ValueError("times must be strictly increasing")
            omegas[i] = (thetas_rad[1] - thetas_rad[0]) / dt
        elif i == n - 1:
            dt = times_s[i] - times_s[i - 1]
            if dt <= 0:
                raise ValueError("times must be strictly increasing")
            omegas[i] = (thetas_rad[i] - thetas_rad[i - 1]) / dt
        else:
            dt = times_s[i + 1] - times_s[i - 1]
            if dt <= 0:
                raise ValueError("times must be strictly increasing")
            omegas[i] = (thetas_rad[i + 1] - thetas_rad[i - 1]) / dt

    for i in range(n):
        if i == 0:
            dt = times_s[1] - times_s[0]
            alphas[i] = (omegas[1] - omegas[0]) / dt
        elif i == n - 1:
            dt = times_s[i] - times_s[i - 1]
            alphas[i] = (omegas[i] - omegas[i - 1]) / dt
        else:
            dt = times_s[i + 1] - times_s[i - 1]
            alphas[i] = (omegas[i + 1] - omegas[i - 1]) / dt

    return [
        TrajectorySample(
            t_s=times_s[i],
            theta_rad=thetas_rad[i],
            omega_rad_s=omegas[i],
            alpha_rad_s2=alphas[i],
            cmd_ff=compute_cmd_ff(omegas[i], alphas[i], params),
        )
        for i in range(n)
    ]


def deg_to_rad(values: Iterable[float]) -> list[float]:
    return [math.radians(v) for v in values]


def load_angle_csv(path: Path, angle_unit: str) -> tuple[list[float], list[float]]:
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"empty csv: {path}")
        fields = {name.lower(): name for name in reader.fieldnames}
        time_key = fields.get("t_s") or fields.get("time_s") or fields.get("t")
        angle_key = (
            fields.get("theta_rad")
            or fields.get("yaw_rad")
            or fields.get("theta_deg")
            or fields.get("yaw_deg")
            or fields.get("yaw")
            or fields.get("theta")
        )
        if time_key is None or angle_key is None:
            raise ValueError(
                "csv needs columns like t_s + yaw_deg/yaw_rad (or theta_deg/theta_rad)"
            )

        times: list[float] = []
        angles: list[float] = []
        for row in reader:
            times.append(float(row[time_key]))
            angles.append(float(row[angle_key]))

    if angle_unit == "deg" or (
        angle_unit == "auto" and ("deg" in angle_key.lower() or angle_key.lower() in {"yaw", "theta"})
    ):
        if "rad" not in angle_key.lower():
            angles = deg_to_rad(angles)
    return times, angles


def write_trajectory_csv(path: Path, rows: Sequence[TrajectorySample]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(
            ["t_s", "theta_rad", "omega_rad_s", "alpha_rad_s2", "cmd_ff"]
        )
        for row in rows:
            writer.writerow(
                [
                    f"{row.t_s:.6f}",
                    f"{row.theta_rad:.8f}",
                    f"{row.omega_rad_s:.8f}",
                    f"{row.alpha_rad_s2:.8f}",
                    f"{row.cmd_ff:.4f}",
                ]
            )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="从角度序列差分出 ω/α，并按电控 yaw 参数计算 cmd_ff。"
    )
    parser.add_argument("--input", required=True, help="输入 CSV：t_s + yaw_deg/yaw_rad")
    parser.add_argument("--output", default="build/yaw_ff_trajectory.csv", help="输出 CSV")
    parser.add_argument(
        "--angle-unit",
        choices=("auto", "deg", "rad"),
        default="auto",
        help="输入角度单位；auto 时按列名猜测",
    )
    parser.add_argument("--j", type=float, default=0.0921)
    parser.add_argument("--b", type=float, default=0.5756)
    parser.add_argument("--c", type=float, default=0.00079)
    parser.add_argument("--tf", type=float, default=2.9718)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    params = YawFeedforwardParams(j=args.j, b=args.b, c=args.c, tf=args.tf)
    times, thetas = load_angle_csv(Path(args.input), args.angle_unit)
    rows = differentiate_angles(times, thetas, params)
    out = Path(args.output)
    write_trajectory_csv(out, rows)
    print(f"wrote {len(rows)} samples -> {out}")
    print(
        f"cmd_ff range: {min(r.cmd_ff for r in rows):.1f} .. {max(r.cmd_ff for r in rows):.1f}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
