#!/usr/bin/env python3
"""Send a fixed yaw/pitch aim packet for static sign calibration.

Uses the current 16-byte production TX layout, with fire disabled.
"""

from __future__ import annotations

import argparse
import time
from typing import Optional


HEADER = 0x43
TAIL = 0xFF


def _i16_le(value: int) -> tuple[int, int]:
    value = max(-32768, min(32767, int(value))) & 0xFFFF
    return value & 0xFF, (value >> 8) & 0xFF


def _u16_le(value: int) -> tuple[int, int]:
    value = max(0, min(65535, int(value))) & 0xFFFF
    return value & 0xFF, (value >> 8) & 0xFF


def build_fixed_aim_packet(
    yaw_deg: float,
    pitch_deg: float,
    *,
    has_target: bool = True,
    fire: bool = False,
    armor_x: int = 320,
    armor_y: int = 320,
    angle_scale: float = 100.0,
    tx_timestamp_ms: Optional[int] = None,
) -> bytes:
    yaw_lo, yaw_hi = _i16_le(round(yaw_deg * angle_scale))
    pitch_lo, pitch_hi = _i16_le(round(pitch_deg * angle_scale))
    x_lo, x_hi = _u16_le(armor_x)
    y_lo, y_hi = _u16_le(armor_y)
    if tx_timestamp_ms is None:
        tx_timestamp_ms = int(time.time() * 1000)
    ts = int(tx_timestamp_ms) & 0xFFFFFFFF
    return bytes(
        (
            HEADER,
            0x01 if has_target else 0x00,
            0x01 if fire else 0x00,
            yaw_lo,
            yaw_hi,
            pitch_lo,
            pitch_hi,
            x_lo,
            x_hi,
            y_lo,
            y_hi,
            ts & 0xFF,
            (ts >> 8) & 0xFF,
            (ts >> 16) & 0xFF,
            (ts >> 24) & 0xFF,
            TAIL,
        )
    )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="静态符号标定：发送固定 yaw/pitch（不开火）")
    parser.add_argument("--port", default="/dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--yaw", type=float, default=10.0, help="固定 yaw，单位 deg")
    parser.add_argument("--pitch", type=float, default=0.0, help="固定 pitch，单位 deg")
    parser.add_argument("--rate", type=float, default=50.0, help="发送频率 Hz")
    parser.add_argument("--duration", type=float, default=0.0, help="秒；0 表示直到 Ctrl-C")
    parser.add_argument(
        "--no-target-flag",
        action="store_true",
        help="发送 has_target=0（默认 has_target=1 方便电控跟随）",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        import serial
    except ImportError:
        print("缺少 pyserial：python3 -m pip install pyserial")
        return 2

    if args.rate <= 0 or args.duration < 0:
        print("--rate 必须 > 0，--duration 不能 < 0")
        return 2

    interval = 1.0 / args.rate
    has_target = not args.no_target_flag
    print(
        f"打开 {args.port} @ {args.baud}，固定 yaw={args.yaw} deg pitch={args.pitch} deg，"
        f"has_target={int(has_target)} fire=0"
    )
    print("观察云台转向：yaw>0 应按协议向左，pitch>0 应按协议向下。Ctrl-C 结束。")

    start = time.monotonic()
    next_tx = start
    count = 0
    try:
        with serial.Serial(args.port, args.baud, timeout=0) as uart:
            while args.duration == 0 or time.monotonic() - start < args.duration:
                now = time.monotonic()
                if now < next_tx:
                    time.sleep(min(0.001, next_tx - now))
                    continue
                packet = build_fixed_aim_packet(
                    args.yaw,
                    args.pitch,
                    has_target=has_target,
                    fire=False,
                )
                uart.write(packet)
                count += 1
                next_tx += interval
                if next_tx <= now:
                    next_tx = now + interval
                if count % max(1, int(args.rate)) == 0:
                    print(
                        f"TX {count} packets | yaw={args.yaw:.2f} pitch={args.pitch:.2f} | "
                        + " ".join(f"{b:02X}" for b in packet)
                    )
    except KeyboardInterrupt:
        print("\n已停止")
    except Exception as exc:
        print(f"发送失败：{exc}")
        return 1

    print(f"共发送 {count} 包")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
