#!/usr/bin/env python3
"""v3-lite 云台姿态模拟器：给离线视频回放提供串口姿态源。

sf2_main 的 v3-lite 链路对每帧 POSE 都要求时钟同步已生效
（io/gimbal_v3_lite_link.cpp：sync 无效时 POSE 直接丢弃），因此本模拟器：
- 自建 PTY 对（无需 socat），把从站路径打到 stdout 首行 "PTY <path>"
- 应答视觉侧 SYNC_REQUEST，EC 时钟直接用 CLOCK_MONOTONIC
  （与视觉侧 std::chrono::steady_clock 同源，offset≈0）
- 按设定频率下发静止云台 POSE：单位四元数、零角速度、固定 pose_epoch

线协议见 shared/gimbal_protocol/gimbal_v3_lite_wire.h。

用法：
    python3 tools/v3_pose_sim.py [--rate 200] [--epoch 7]
运行方（run_offline_video.sh）负责在本进程退出时把它杀掉。
"""

from __future__ import annotations

import argparse
import os
import pty
import select
import sys
import time

SOF0, SOF1 = 0xA5, 0x5A
MSG_COMMAND, MSG_SYNC_REQUEST = 0x01, 0x02
MSG_POSE, MSG_SYNC_RESPONSE = 0x81, 0x83
FRAME_SIZES = {
    MSG_COMMAND: 18,
    MSG_SYNC_REQUEST: 10,
    MSG_POSE: 24,
    MSG_SYNC_RESPONSE: 18,
}
STATUS_IMU_VALID = 0x01
STATUS_ZERO_READY = 0x02
MODE_HOLD = 1
Q14 = 1 << 14
UINT16_MASK = 0xFFFF
UINT32_MASK = 0xFFFFFFFF


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= UINT16_MASK
    return crc


def monotonic_us() -> int:
    return int(time.clock_gettime(time.CLOCK_MONOTONIC) * 1e6)


def finish_frame(frame: bytearray, crc_end: int) -> bytes:
    crc = crc16_ccitt_false(frame[2:crc_end])
    frame[crc_end:crc_end + 2] = crc.to_bytes(2, "little")
    return bytes(frame)


def build_sync_response(sync_id: int, t1: int, t2: int, t3: int) -> bytes:
    frame = bytearray(FRAME_SIZES[MSG_SYNC_RESPONSE])
    frame[0], frame[1], frame[2] = SOF0, SOF1, MSG_SYNC_RESPONSE
    frame[3] = sync_id & 0xFF
    frame[4:8] = (t1 & UINT32_MASK).to_bytes(4, "little")
    frame[8:12] = (t2 & UINT32_MASK).to_bytes(4, "little")
    frame[12:16] = (t3 & UINT32_MASK).to_bytes(4, "little")
    return finish_frame(frame, 16)


def build_pose(epoch: int, ack_seq: int, sample_time_us: int,
               command_age_ms: int) -> bytes:
    frame = bytearray(FRAME_SIZES[MSG_POSE])
    frame[0], frame[1], frame[2] = SOF0, SOF1, MSG_POSE
    frame[3] = MODE_HOLD
    frame[4] = STATUS_IMU_VALID | STATUS_ZERO_READY
    frame[5] = epoch & 0xFF
    frame[6:8] = (ack_seq & UINT16_MASK).to_bytes(2, "little")
    frame[8:12] = (sample_time_us & UINT32_MASK).to_bytes(4, "little")
    frame[12:14] = Q14.to_bytes(2, "little")  # qw = 1.0，其余轴 0
    frame[20:22] = (command_age_ms & UINT16_MASK).to_bytes(2, "little")
    return finish_frame(frame, 22)


def parse_frames(buffer: bytearray):
    """字节流 -> 完整帧；坏帧丢弃一字节重同步，与 C 解析器策略一致。"""
    frames = []
    while True:
        if len(buffer) < 3:
            break
        if buffer[0] != SOF0 or buffer[1] != SOF1:
            del buffer[0]
            continue
        size = FRAME_SIZES.get(buffer[2])
        if size is None:
            del buffer[0]
            continue
        if len(buffer) < size:
            break
        frame = bytes(buffer[:size])
        crc_end = size - 2
        if crc16_ccitt_false(frame[2:crc_end]) != int.from_bytes(
                frame[crc_end:crc_end + 2], "little"):
            del buffer[0]
            continue
        del buffer[:size]
        frames.append(frame)
    return frames


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rate", type=float, default=200.0,
                        help="POSE 下发频率 Hz（默认 200，姿态保鲜 50ms 需 >=20）")
    parser.add_argument("--epoch", type=int, default=7,
                        help="pose_epoch（非 0 即可，默认 7）")
    args = parser.parse_args()

    master, slave = pty.openpty()
    slave_path = os.ttyname(slave)
    print(f"PTY {slave_path}", flush=True)

    buffer = bytearray()
    ack_seq = 0
    last_command_monotonic = None
    period = 1.0 / args.rate
    next_pose = time.monotonic()
    while True:
        timeout = max(0.0, next_pose - time.monotonic())
        ready, _, _ = select.select([master], [], [], timeout)
        if ready:
            try:
                data = os.read(master, 256)
            except OSError:
                print("[v3_pose_sim] master closed, exiting", file=sys.stderr)
                return 1
            buffer.extend(data)
            for frame in parse_frames(buffer):
                if frame[2] == MSG_SYNC_REQUEST:
                    sync_id = frame[3]
                    t1 = int.from_bytes(frame[4:8], "little")
                    now = monotonic_us()
                    os.write(master, build_sync_response(
                        sync_id, t1, now, now))
                elif frame[2] == MSG_COMMAND:
                    ack_seq = int.from_bytes(frame[4:6], "little")
                    last_command_monotonic = time.monotonic()
        if time.monotonic() >= next_pose:
            if last_command_monotonic is None:
                command_age_ms = 0xFFFF
            else:
                command_age_ms = min(
                    0xFFFF,
                    int((time.monotonic() - last_command_monotonic) * 1000))
            os.write(master, build_pose(
                args.epoch, ack_seq, monotonic_us(), command_age_ms))
            next_pose += period
    return 0


if __name__ == "__main__":
    sys.exit(main())
