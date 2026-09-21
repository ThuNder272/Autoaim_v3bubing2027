#!/usr/bin/env python3
"""Measure UART packet echo latency without starting the vision pipeline."""

from __future__ import annotations

import argparse
import csv
import statistics
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional


UINT32_MASK = 0xFFFFFFFF
TX_HEADER = 0x43
TX_TAIL = 0xFF
ECHO_HEADER = 0xAC
ECHO_VERSION = 0x01
ECHO_TAIL = 0xCA
ECHO_PACKET_SIZE = 16


def build_probe_packet(timestamp_ms: int) -> bytes:
    """Build a safe 16-byte command with target and fire disabled."""
    packet = bytearray(16)
    packet[0] = TX_HEADER
    packet[11:15] = (timestamp_ms & UINT32_MASK).to_bytes(4, "little")
    packet[15] = TX_TAIL
    return bytes(packet)


def parse_echoes(buffer: bytearray) -> list[int]:
    """Consume complete timestamp-echo frames and return echoed timestamps."""
    timestamps: list[int] = []
    while buffer:
        try:
            header_index = buffer.index(ECHO_HEADER)
        except ValueError:
            buffer.clear()
            break

        if header_index:
            del buffer[:header_index]
        if len(buffer) < ECHO_PACKET_SIZE:
            break

        if buffer[1] != ECHO_VERSION or buffer[ECHO_PACKET_SIZE - 1] != ECHO_TAIL:
            del buffer[0]
            continue

        frame = bytes(buffer[:ECHO_PACKET_SIZE])
        del buffer[:ECHO_PACKET_SIZE]
        timestamps.append(int.from_bytes(frame[2:6], "little"))
    return timestamps


@dataclass(frozen=True)
class LatencySample:
    timestamp_ms: int
    round_trip_ms: int
    half_rtt_ms: float


class LatencyStats:
    def __init__(self, max_round_trip_ms: int = 2000) -> None:
        self.max_round_trip_ms = max_round_trip_ms
        self.samples: list[LatencySample] = []
        self._last_timestamp_ms: Optional[int] = None

    def add(self, timestamp_ms: int, receive_ms: int) -> Optional[LatencySample]:
        timestamp_ms &= UINT32_MASK
        if timestamp_ms == 0:
            return None
        if self._last_timestamp_ms is not None and timestamp_ms == self._last_timestamp_ms:
            return None
        self._last_timestamp_ms = timestamp_ms

        round_trip_ms = ((receive_ms & UINT32_MASK) - timestamp_ms) & UINT32_MASK
        if round_trip_ms <= 0 or round_trip_ms >= self.max_round_trip_ms:
            return None

        sample = LatencySample(timestamp_ms, round_trip_ms, round_trip_ms / 2.0)
        self.samples.append(sample)
        return sample

    def summary(self) -> str:
        values = sorted(sample.half_rtt_ms for sample in self.samples)
        if not values:
            return "等待有效时间戳回显"
        p95_index = round((len(values) - 1) * 0.95)
        return (
            f"样本={len(values)} 最新={self.samples[-1].half_rtt_ms:.2f}ms "
            f"平均={statistics.fmean(values):.2f}ms "
            f"中位={statistics.median(values):.2f}ms "
            f"P95={values[p95_index]:.2f}ms "
            f"最小={values[0]:.2f}ms 最大={values[-1]:.2f}ms"
        )


def uint32_monotonic_ms() -> int:
    return (time.monotonic_ns() // 1_000_000) & UINT32_MASK


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="只测试 UART 发包到时间戳回显的延迟，不启动相机或自瞄链路。"
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="串口设备")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率")
    parser.add_argument("--rate", type=float, default=50.0, help="安全探测包发送频率 Hz")
    parser.add_argument(
        "--duration", type=float, default=0.0, help="测试秒数；0 表示运行到 Ctrl-C"
    )
    parser.add_argument("--csv", default="", help="可选 CSV 输出路径")
    return parser.parse_args()


def run(args: argparse.Namespace) -> int:
    try:
        import serial
    except ImportError:
        print("缺少 pyserial，请执行：python3 -m pip install pyserial")
        return 2

    if args.rate <= 0 or args.duration < 0:
        print("--rate 必须大于 0，--duration 不能小于 0")
        return 2

    csv_file = None
    csv_writer = None
    if args.csv:
        csv_path = Path(args.csv)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        csv_file = csv_path.open("w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            ["sample_time_s", "echoed_timestamp_ms", "round_trip_ms", "half_rtt_ms"]
        )

    stats = LatencyStats()
    receive_buffer = bytearray()
    interval_s = 1.0 / args.rate
    start_s = time.monotonic()
    next_send_s = start_s

    print(f"打开 {args.port} @ {args.baud}，发送频率 {args.rate:g} Hz")
    print("发送包固定 has_target=0、fire=0；显示值为发包/回包半 RTT 估算。")

    try:
        with serial.Serial(args.port, args.baud, timeout=0) as uart:
            while args.duration == 0 or time.monotonic() - start_s < args.duration:
                now_s = time.monotonic()
                if now_s >= next_send_s:
                    timestamp_ms = uint32_monotonic_ms()
                    uart.write(build_probe_packet(timestamp_ms))
                    next_send_s += interval_s
                    if next_send_s <= now_s:
                        next_send_s = now_s + interval_s

                available = uart.in_waiting
                if available:
                    receive_buffer.extend(uart.read(min(available, 4096)))
                    receive_ms = uint32_monotonic_ms()
                    for echoed_timestamp in parse_echoes(receive_buffer):
                        sample = stats.add(echoed_timestamp, receive_ms)
                        if sample is None:
                            continue
                        if csv_writer is not None:
                            csv_writer.writerow(
                                [
                                    time.monotonic() - start_s,
                                    sample.timestamp_ms,
                                    sample.round_trip_ms,
                                    sample.half_rtt_ms,
                                ]
                            )
                            csv_file.flush()
                        print(stats.summary(), flush=True)

                time.sleep(0.001)
    except KeyboardInterrupt:
        print("\n测试已停止")
    except Exception as exc:
        print(f"串口测试失败：{exc}")
        return 1
    finally:
        if csv_file is not None:
            csv_file.close()

    print(f"最终结果：{stats.summary()}")
    return 0 if stats.samples else 1


def main() -> int:
    return run(parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
