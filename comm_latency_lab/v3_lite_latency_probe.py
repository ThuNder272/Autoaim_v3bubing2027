#!/usr/bin/env python3
"""v3-lite 串口链路延迟与稳定性测试（COMMAND -> POSE.ack_command_sequence）。

对端必须是运行 v3-lite 协议固件的云台电控板（帧头 A5 5A），
线上协议定义见 docs/视觉电控_V3-lite通讯协议_v1.md。

脚本只发送 flags=0 的安全 COMMAND（不请求接管云台、无目标、不开火、
角度为 0），pose_epoch 取自最新收到的 POSE；通过 POSE 里的
ack_command_sequence 测量命令->回执延迟，并统计长时间运行的
超时丢包、POSE 到达周期抖动、间隙与解析错误。

ack 延迟的定义：从命令写入串口，到第一帧 ack_command_sequence
覆盖该序号的 POSE 到达本机。它包含电控处理、等待下一个 POSE
发送时隙的相位差与双向串口传输，因此略大于纯传输延迟。

安全说明：flags=0 不会请求控制也不会开火；但若云台拨杆本就在
自动挡，电控会因「无目标」自行进入 SCAN 扫描，与本脚本无关。
台架测试建议拨杆置手动挡或电机断电。

用法示例：
    python3 v3_lite_latency_probe.py --port /dev/ttyUSB0 --duration 600 --csv results/pc_bench_600s.csv
    python3 v3_lite_latency_probe.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import os
import select
import statistics
import sys
import threading
import time
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

SOF0 = 0xA5
SOF1 = 0x5A

MSG_COMMAND = 0x01
MSG_SYNC_REQUEST = 0x02
MSG_POSE = 0x81
MSG_SYNC_RESPONSE = 0x83

FRAME_SIZES = {
    MSG_COMMAND: 18,
    MSG_SYNC_REQUEST: 10,
    MSG_POSE: 24,
    MSG_SYNC_RESPONSE: 18,
}

FLAG_CONTROL_ENABLE = 0x01
FLAG_TARGET_VALID = 0x02
FLAG_FIRE_REQUEST = 0x04
FLAG_REFERENCE_TIME_VALID = 0x08

UINT16_MASK = 0xFFFF
# 解析缓冲保护上限：正常情况下远小于该值
MAX_BUFFER_SIZE = 8192


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE：poly 0x1021，init 0xFFFF，不反转，无 xorout。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= UINT16_MASK
    return crc


def seq_delta(candidate: int, previous: int) -> int:
    """按 C 语义把 u16 差值解释成有符号数：>0 表示 candidate 更新。"""
    return ((candidate - previous + 0x8000) & UINT16_MASK) - 0x8000


def build_command(
    sequence: int,
    pose_epoch: int,
    *,
    flags: int = 0,
    reference_time_ec_us: int = 0,
    aim_yaw_cdeg: int = 0,
    aim_pitch_cdeg: int = 0,
) -> bytes:
    """构造 18 字节 COMMAND 帧；默认 flags=0 的安全探测命令。"""
    frame = bytearray(FRAME_SIZES[MSG_COMMAND])
    frame[0] = SOF0
    frame[1] = SOF1
    frame[2] = MSG_COMMAND
    frame[3] = flags & 0x0F
    frame[4:6] = (sequence & UINT16_MASK).to_bytes(2, "little")
    frame[6] = pose_epoch & 0xFF
    frame[7] = 0
    frame[8:12] = (reference_time_ec_us & 0xFFFFFFFF).to_bytes(4, "little")
    frame[12:14] = (aim_yaw_cdeg & UINT16_MASK).to_bytes(2, "little")
    frame[14:16] = (aim_pitch_cdeg & UINT16_MASK).to_bytes(2, "little")
    crc = crc16_ccitt_false(frame[2:16])
    frame[16:18] = crc.to_bytes(2, "little")
    return bytes(frame)


def build_pose(
    *,
    control_mode: int = 1,
    status_flags: int = 0x07,
    pose_epoch: int = 7,
    ack_command_sequence: int = 0,
    sample_time_ec_us: int = 0,
    command_age_ms: int = 0,
) -> bytes:
    """构造 24 字节 POSE 帧（仅供 --self-test 的模拟电控使用）。"""
    frame = bytearray(FRAME_SIZES[MSG_POSE])
    frame[0] = SOF0
    frame[1] = SOF1
    frame[2] = MSG_POSE
    frame[3] = control_mode
    frame[4] = status_flags
    frame[5] = pose_epoch
    frame[6:8] = (ack_command_sequence & UINT16_MASK).to_bytes(2, "little")
    frame[8:12] = (sample_time_ec_us & 0xFFFFFFFF).to_bytes(4, "little")
    frame[12:14] = (16384 & UINT16_MASK).to_bytes(2, "little")  # qw = 1.0
    frame[20:22] = (command_age_ms & UINT16_MASK).to_bytes(2, "little")
    crc = crc16_ccitt_false(frame[2:22])
    frame[22:24] = crc.to_bytes(2, "little")
    return bytes(frame)


@dataclass
class PoseFrame:
    control_mode: int
    status_flags: int
    pose_epoch: int
    ack_command_sequence: int
    sample_time_ec_us: int
    command_age_ms: int


def decode_pose(frame: bytes) -> Optional[PoseFrame]:
    if len(frame) != FRAME_SIZES[MSG_POSE] or frame[2] != MSG_POSE:
        return None
    if crc16_ccitt_false(frame[2:22]) != int.from_bytes(frame[22:24], "little"):
        return None
    if frame[3] > 4:
        return None
    return PoseFrame(
        control_mode=frame[3],
        status_flags=frame[4],
        pose_epoch=frame[5],
        ack_command_sequence=int.from_bytes(frame[6:8], "little"),
        sample_time_ec_us=int.from_bytes(frame[8:12], "little"),
        command_age_ms=int.from_bytes(frame[20:22], "little"),
    )


class StreamParser:
    """字节流 -> 完整帧，重同步策略与 shared/gimbal_v3_lite_wire.c 一致。"""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.frames_ok = 0
        self.crc_errors = 0
        self.type_errors = 0
        self.frames_by_type: Counter[int] = Counter()

    def feed(self, data: bytes) -> list[bytes]:
        self.buffer.extend(data)
        frames: list[bytes] = []
        while True:
            # 丢弃帧头之前的杂字节（保留末尾可能是 SOF0 的一个字节）
            while len(self.buffer) >= 2 and not (
                self.buffer[0] == SOF0 and self.buffer[1] == SOF1
            ):
                del self.buffer[0]
            if len(self.buffer) < 2 or self.buffer[0] != SOF0:
                if len(self.buffer) > MAX_BUFFER_SIZE:
                    self.buffer.clear()
                break
            if len(self.buffer) < 3:
                break
            size = FRAME_SIZES.get(self.buffer[2])
            if size is None:
                self.type_errors += 1
                del self.buffer[:2]
                continue
            if len(self.buffer) < size:
                break
            frame = bytes(self.buffer[:size])
            crc_stored = int.from_bytes(frame[size - 2 : size], "little")
            if crc16_ccitt_false(frame[2 : size - 2]) != crc_stored:
                self.crc_errors += 1
                del self.buffer[:2]
                continue
            del self.buffer[:size]
            self.frames_ok += 1
            self.frames_by_type[frame[2]] += 1
            frames.append(frame)
        return frames


@dataclass
class ProbeStats:
    sent: int = 0
    acked: int = 0
    missed: int = 0
    ack_latencies_ms: list[float] = field(default_factory=list)
    pose_intervals_ms: list[float] = field(default_factory=list)
    pose_gaps_ms: list[float] = field(default_factory=list)
    epoch_changes: int = 0
    commands_suppressed_no_epoch: int = 0
    consecutive_misses: int = 0
    max_consecutive_misses: int = 0
    last_command_age_ms: Optional[int] = None
    max_command_age_ms: int = 0
    control_modes: Counter[int] = field(default_factory=Counter)
    status_flags_seen: Counter[int] = field(default_factory=Counter)

    def ack_summary(self) -> str:
        if not self.ack_latencies_ms:
            return "暂无回执样本"
        values = sorted(self.ack_latencies_ms)
        p95 = values[_percentile_index(values, 0.95)]
        return (
            f"样本={len(values)} "
            f"min={values[0]:.2f} mean={statistics.fmean(values):.2f} "
            f"P50={statistics.median(values):.2f} P95={p95:.2f} max={values[-1]:.2f}"
        )

    def pose_summary(self, gap_threshold_ms: float) -> str:
        if not self.pose_intervals_ms:
            return "暂无 POSE 帧"
        values = sorted(self.pose_intervals_ms)
        p95 = values[_percentile_index(values, 0.95)]
        period_mean = statistics.fmean(values)
        gaps = len(self.pose_gaps_ms)
        max_gap = max(self.pose_gaps_ms) if self.pose_gaps_ms else 0.0
        return (
            f"帧率≈{1000.0 / period_mean:.1f}Hz 周期P50={statistics.median(values):.2f}ms "
            f"P95={p95:.2f}ms 间隙>{gap_threshold_ms:.0f}ms次数={gaps} 最大间隙={max_gap:.2f}ms"
        )


def _percentile_index(sorted_values: list[float], fraction: float) -> int:
    return round((len(sorted_values) - 1) * fraction)


class CsvJournal:
    def __init__(self, path: Optional[Path]) -> None:
        self.file = None
        self.writer = None
        if path is not None:
            path.parent.mkdir(parents=True, exist_ok=True)
            self.file = path.open("w", newline="", encoding="utf-8")
            self.writer = csv.writer(self.file)
            self.writer.writerow(
                [
                    "time_s",
                    "event",
                    "sequence",
                    "ack_latency_ms",
                    "pose_period_ms",
                    "gap_ms",
                ]
            )

    def log(
        self,
        time_s: float,
        event: str,
        *,
        sequence: Optional[int] = None,
        ack_latency_ms: Optional[float] = None,
        pose_period_ms: Optional[float] = None,
        gap_ms: Optional[float] = None,
    ) -> None:
        if self.writer is None:
            return
        self.writer.writerow(
            [f"{time_s:.6f}", event, sequence, ack_latency_ms, pose_period_ms, gap_ms]
        )
        self.file.flush()

    def close(self) -> None:
        if self.file is not None:
            self.file.close()


def run_probe(
    uart,
    *,
    rate_hz: float,
    duration_s: float,
    ack_timeout_s: float,
    gap_threshold_ms: float,
    progress_interval_s: float,
    journal: CsvJournal,
) -> ProbeStats:
    stats = ProbeStats()
    parser = StreamParser()
    pending: list[tuple[int, float]] = []  # (sequence, send_perf_s)
    # 序号从电控当前 ack 的下一位开始，避免上一次测试的残留 ack 把
    # 本次第一批命令误判成「已回执」（模 2^16 的有符号比较跨会话会失真）
    sequence: Optional[int] = None
    current_epoch: Optional[int] = None
    last_pose_perf: Optional[float] = None
    last_pose_period_ms: Optional[float] = None

    interval_s = 1.0 / rate_hz
    start_s = time.perf_counter()
    next_send_s = start_s
    next_progress_s = start_s + progress_interval_s
    consecutive_miss_streak = 0

    print(
        f"开始探测：命令频率 {rate_hz:g} Hz，ack 超时 {ack_timeout_s * 1000:.0f} ms，"
        f"POSE 间隙阈值 {gap_threshold_ms:.0f} ms"
    )
    print("命令 flags=0（不接管云台、无目标、不开火）；等待 POSE 提供 pose_epoch…")

    while duration_s <= 0 or time.perf_counter() - start_s < duration_s:
        now = time.perf_counter()

        if now >= next_send_s:
            if current_epoch is not None and sequence is not None:
                uart.write(build_command(sequence, current_epoch))
                pending.append((sequence, now))
                sequence = (sequence + 1) & UINT16_MASK
                if sequence == 0:
                    sequence = 1
                stats.sent += 1
            else:
                stats.commands_suppressed_no_epoch += 1
            next_send_s += interval_s
            if next_send_s <= now:
                next_send_s = now + interval_s

        available = uart.in_waiting
        if available:
            for frame in parser.feed(uart.read(min(available, 4096))):
                if frame[2] != MSG_POSE:
                    continue
                pose = decode_pose(frame)
                if pose is None:
                    continue
                arrival = time.perf_counter()
                if last_pose_perf is not None:
                    period_ms = (arrival - last_pose_perf) * 1000.0
                    stats.pose_intervals_ms.append(period_ms)
                    last_pose_period_ms = period_ms
                    if period_ms > gap_threshold_ms:
                        stats.pose_gaps_ms.append(period_ms)
                        journal.log(
                            arrival - start_s, "pose_gap", gap_ms=round(period_ms, 3)
                        )
                last_pose_perf = arrival

                if pose.pose_epoch != 0 and pose.pose_epoch != current_epoch:
                    if current_epoch is not None:
                        stats.epoch_changes += 1
                        journal.log(arrival - start_s, "epoch_change")
                    current_epoch = pose.pose_epoch
                    print(
                        f"[{arrival - start_s:8.1f}s] pose_epoch -> {current_epoch}"
                    )

                stats.control_modes[pose.control_mode] += 1
                stats.status_flags_seen[pose.status_flags] += 1
                if sequence is None:
                    sequence = (pose.ack_command_sequence + 1) & UINT16_MASK
                    if sequence == 0:
                        sequence = 1
                if pose.command_age_ms != 0xFFFF:
                    stats.last_command_age_ms = pose.command_age_ms
                    stats.max_command_age_ms = max(
                        stats.max_command_age_ms, pose.command_age_ms
                    )

                while pending and seq_delta(pose.ack_command_sequence, pending[0][0]) >= 0:
                    seq, send_perf = pending.pop(0)
                    latency_ms = (arrival - send_perf) * 1000.0
                    stats.acked += 1
                    stats.ack_latencies_ms.append(latency_ms)
                    consecutive_miss_streak = 0
                    journal.log(
                        arrival - start_s,
                        "cmd_ack",
                        sequence=seq,
                        ack_latency_ms=round(latency_ms, 3),
                        pose_period_ms=(
                            round(last_pose_period_ms, 3)
                            if last_pose_period_ms is not None
                            else None
                        ),
                    )

        while pending and now - pending[0][1] > ack_timeout_s:
            seq, send_perf = pending.pop(0)
            stats.missed += 1
            consecutive_miss_streak += 1
            stats.max_consecutive_misses = max(
                stats.max_consecutive_misses, consecutive_miss_streak
            )
            journal.log(now - start_s, "cmd_miss", sequence=seq)
            if consecutive_miss_streak == 20:
                print(
                    "提示：已连续 20 条命令未回执。检查电控固件是否为 v3-lite、"
                    "pose_epoch 是否匹配、接线与共地。"
                )

        if now >= next_progress_s:
            total_ack = stats.acked + stats.missed
            miss_rate = (stats.missed / total_ack * 100.0) if total_ack else 0.0
            recent = stats.ack_latencies_ms[-50:]
            recent_text = (
                f"近50条P50={statistics.median(recent):.2f}ms" if recent else "暂无回执"
            )
            print(
                f"[{now - start_s:8.1f}s] 发送={stats.sent} 回执={stats.acked} "
                f"丢={stats.missed}({miss_rate:.1f}%) {recent_text} | "
                f"{stats.pose_summary(gap_threshold_ms)} | CRC错={parser.crc_errors}",
                flush=True,
            )
            next_progress_s = now + progress_interval_s

        time.sleep(0.001)

    print_final_summary(stats, parser, gap_threshold_ms)
    return stats


def print_final_summary(
    stats: ProbeStats, parser: StreamParser, gap_threshold_ms: float
) -> None:
    print("\n==== 最终统计 ====")
    total_ack = stats.acked + stats.missed
    ack_rate = (stats.acked / total_ack * 100.0) if total_ack else 0.0
    print(
        f"COMMAND 发送={stats.sent} 回执={stats.acked} 超时丢={stats.missed} "
        f"(回执率 {ack_rate:.1f}%)，无epoch抑制={stats.commands_suppressed_no_epoch}"
    )
    print(f"ack 延迟(ms)：{stats.ack_summary()}")
    print(
        f"POSE 流：{stats.pose_summary(gap_threshold_ms)}；"
        f"epoch 变化={stats.epoch_changes}"
    )
    by_type = ", ".join(
        f"0x{msg_type:02X}x{count}"
        for msg_type, count in sorted(parser.frames_by_type.items())
    )
    print(
        f"解析：frames_ok={parser.frames_ok} ({by_type}) "
        f"CRC错={parser.crc_errors} 未知类型={parser.type_errors}"
    )
    if stats.last_command_age_ms is not None:
        print(
            f"EC 侧 command_age_ms：最近={stats.last_command_age_ms} "
            f"最大={stats.max_command_age_ms}"
        )
    modes = ", ".join(
        f"mode{mode}x{count}" for mode, count in sorted(stats.control_modes.items())
    )
    print(f"control_mode 分布：{modes or '无'}")
    print(
        "注意：ack 延迟含电控处理与等待 POSE 发送时隙的相位差，"
        "大于纯串口传输延迟。"
    )


def check_golden_vectors() -> None:
    """与 tests/test_gimbal_v3_lite_wire.cpp 的 golden 帧对拍。"""
    golden_command_1 = bytes(
        (
            0xA5, 0x5A, 0x01, 0x0B, 0x34, 0x12, 0x07, 0x00, 0x04,
            0x03, 0x02, 0x01, 0xE8, 0x03, 0x0C, 0xFE, 0x9F, 0x4E,
        )
    )
    built = build_command(
        0x1234, 7, flags=0x0B, reference_time_ec_us=0x01020304,
        aim_yaw_cdeg=1000, aim_pitch_cdeg=-500,
    )
    assert built == golden_command_1, f"command golden 1 不匹配: {built.hex()}"

    golden_command_2 = bytes(
        (
            0xA5, 0x5A, 0x01, 0x0B, 0x01, 0x00, 0x01, 0x00, 0x87,
            0xD6, 0x12, 0x00, 0xE8, 0x03, 0x00, 0x00, 0xAB, 0x69,
        )
    )
    built = build_command(
        1, 1, flags=0x0B, reference_time_ec_us=1234567,
        aim_yaw_cdeg=1000, aim_pitch_cdeg=0,
    )
    assert built == golden_command_2, f"command golden 2 不匹配: {built.hex()}"

    golden_pose = bytes(
        (
            0xA5, 0x5A, 0x81, 0x02, 0x0F, 0x07, 0x34, 0x12,
            0x44, 0x33, 0x22, 0x11, 0x00, 0x40, 0x00, 0x00,
            0x00, 0x00, 0x00, 0x00, 0x08, 0x00, 0x49, 0x81,
        )
    )
    parser = StreamParser()
    frames = parser.feed(golden_pose)
    assert len(frames) == 1, "pose 帧未解析出"
    pose = decode_pose(frames[0])
    assert pose is not None and pose.control_mode == 2
    assert pose.status_flags == 0x0F
    assert pose.pose_epoch == 7
    assert pose.ack_command_sequence == 0x1234
    assert pose.sample_time_ec_us == 0x11223344
    assert pose.command_age_ms == 8

    # 混入杂字节 + CRC 破坏帧，验证重同步与错误计数
    noisy = b"\x00\x7f" + golden_command_1 + b"\xA5\x5A\x01" + golden_pose
    parser2 = StreamParser()
    frames = parser2.feed(noisy)
    assert len(frames) == 2, f"噪声流应解析出 2 帧，实际 {len(frames)}"
    assert parser2.crc_errors >= 1, "破坏帧未被计入 CRC 错误"
    print("golden 向量与噪声重同步测试通过")


def run_self_test() -> int:
    """本机 pty 回环：模拟电控回 POSE/回执，验证探测全链路。"""
    try:
        import serial
    except ImportError:
        print("缺少 pyserial，请执行：python3 -m pip install pyserial")
        return 2

    check_golden_vectors()

    master_fd, slave_fd = os.openpty()
    slave_path = os.ttyname(slave_fd)
    stop_event = threading.Event()
    sim_state = {"ack_seq": 0}

    def simulator() -> None:
        parser = StreamParser()
        next_pose = time.perf_counter()
        pose_period = 1.0 / 250.0
        ec_time_us = 0
        while not stop_event.is_set():
            readable, _, _ = select.select([master_fd], [], [], 0.002)
            if readable:
                data = os.read(master_fd, 4096)
                for frame in parser.feed(data):
                    if frame[2] == MSG_COMMAND:
                        sim_state["ack_seq"] = int.from_bytes(frame[4:6], "little")
            now = time.perf_counter()
            if now >= next_pose:
                ec_time_us = (ec_time_us + 4000) & 0xFFFFFFFF
                os.write(
                    master_fd,
                    build_pose(
                        ack_command_sequence=sim_state["ack_seq"],
                        sample_time_ec_us=ec_time_us,
                        command_age_ms=5,
                    ),
                )
                next_pose += pose_period
                if next_pose < now:
                    next_pose = now + pose_period

    thread = threading.Thread(target=simulator, daemon=True)
    thread.start()

    print(f"\nself-test：模拟电控挂在 {slave_path}，运行 3 秒\n")
    exit_code = 1
    try:
        with serial.Serial(slave_path, 115200, timeout=0) as uart:
            stats = run_probe(
                uart,
                rate_hz=20.0,
                duration_s=3.0,
                ack_timeout_s=0.2,
                gap_threshold_ms=50.0,
                progress_interval_s=1.0,
                journal=CsvJournal(None),
            )
        ok = (
            stats.sent >= 30
            and stats.acked >= 25
            and stats.missed == 0
            and len(stats.pose_intervals_ms) >= 300
            and stats.epoch_changes == 0
        )
        print(f"\nself-test 判定：{'PASS' if ok else 'FAIL'}")
        print(
            f"  发送={stats.sent} 回执={stats.acked} 丢={stats.missed} "
            f"POSE帧={len(stats.pose_intervals_ms)}"
        )
        exit_code = 0 if ok else 1
    finally:
        stop_event.set()
        thread.join(timeout=1.0)
        os.close(master_fd)
        os.close(slave_fd)
    return exit_code


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="v3-lite 串口链路延迟/稳定性测试（详细说明见同目录 README.md）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--port", default="/dev/ttyUSB0", help="串口设备")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率")
    parser.add_argument("--rate", type=float, default=20.0, help="COMMAND 发送频率 Hz")
    parser.add_argument(
        "--duration", type=float, default=0.0, help="测试秒数；0 表示运行到 Ctrl-C"
    )
    parser.add_argument(
        "--ack-timeout", type=float, default=0.2, help="命令回执超时秒数"
    )
    parser.add_argument(
        "--gap-threshold", type=float, default=50.0, help="POSE 间隙告警阈值 ms"
    )
    parser.add_argument(
        "--progress-interval", type=float, default=2.0, help="进度打印间隔秒数"
    )
    parser.add_argument("--csv", default="", help="可选 CSV 输出路径")
    parser.add_argument(
        "--self-test", action="store_true", help="本机回环自测（无需硬件）"
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.self_test:
        return run_self_test()

    if args.rate <= 0 or args.duration < 0 or args.ack_timeout <= 0:
        print("--rate/--ack-timeout 必须大于 0，--duration 不能小于 0")
        return 2

    try:
        import serial
    except ImportError:
        print("缺少 pyserial，请执行：python3 -m pip install pyserial")
        return 2

    journal = CsvJournal(Path(args.csv) if args.csv else None)
    try:
        with serial.Serial(args.port, args.baud, timeout=0) as uart:
            print(f"打开 {args.port} @ {args.baud}")
            stats = run_probe(
                uart,
                rate_hz=args.rate,
                duration_s=args.duration,
                ack_timeout_s=args.ack_timeout,
                gap_threshold_ms=args.gap_threshold,
                progress_interval_s=args.progress_interval,
                journal=journal,
            )
    except KeyboardInterrupt:
        print("\n测试已停止")
        return 0
    except Exception as exc:
        print(f"串口测试失败：{exc}")
        return 1
    finally:
        journal.close()
    return 0 if stats.acked > 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
