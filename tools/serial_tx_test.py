#!/usr/bin/env python3
"""Standalone V3-lite serial TX/RX test tool for verifying C-board UART link."""

import argparse
import math
import struct
import sys
import time

import serial

SOF0 = 0xA5
SOF1 = 0x5A
MSG_COMMAND = 0x01
MSG_SYNC_REQUEST = 0x02
MSG_POSE = 0x81
MSG_SYNC_RESPONSE = 0x83

FLAG_CONTROL_ENABLE = 0x01
FLAG_TARGET_VALID = 0x02
FLAG_REFERENCE_TIME_VALID = 0x08

FRAME_SIZES = {
    MSG_COMMAND: 18,
    MSG_SYNC_REQUEST: 10,
    MSG_POSE: 24,
    MSG_SYNC_RESPONSE: 18,
}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_command_frame(
    seq: int,
    pose_epoch: int,
    ref_time_us: int,
    yaw_deg: float,
    pitch_deg: float,
    flags: int,
) -> bytes:
    yaw_cdeg = max(-18000, min(17999, int(round(yaw_deg * 100.0))))
    pitch_cdeg = max(-18000, min(18000, int(round(pitch_deg * 100.0))))
    body = struct.pack(
        "<BBBBHBB I hh",
        SOF0,
        SOF1,
        MSG_COMMAND,
        flags & 0x0F,
        seq & 0xFFFF,
        pose_epoch & 0xFF,
        0,
        ref_time_us & 0xFFFFFFFF,
        yaw_cdeg,
        pitch_cdeg,
    )
    crc = crc16_ccitt_false(body[2:])
    return body + struct.pack("<H", crc)


class FrameParser:
    def __init__(self) -> None:
        self.buf = bytearray()
        self.expected = 0
        self.pose_ok = 0
        self.sync_ok = 0
        self.crc_err = 0
        self.last_pose = None

    def feed(self, data: bytes) -> None:
        for b in data:
            n = len(self.buf)
            if n == 0:
                if b == SOF0:
                    self.buf.append(b)
            elif n == 1:
                if b == SOF1:
                    self.buf.append(b)
                elif b == SOF0:
                    self.buf = bytearray([SOF0])
                else:
                    self.buf.clear()
            elif n == 2:
                if b in FRAME_SIZES:
                    self.buf.append(b)
                    self.expected = FRAME_SIZES[b]
                else:
                    self.buf.clear()
                    self.expected = 0
            else:
                self.buf.append(b)
                if len(self.buf) == self.expected:
                    frame = bytes(self.buf)
                    self.buf.clear()
                    self.expected = 0
                    self._handle_frame(frame)

    def _handle_frame(self, frame: bytes) -> None:
        expected_crc = struct.unpack_from("<H", frame, len(frame) - 2)[0]
        actual_crc = crc16_ccitt_false(frame[2:-2])
        if expected_crc != actual_crc:
            self.crc_err += 1
            return
        msg_type = frame[2]
        if msg_type == MSG_POSE:
            self.pose_ok += 1
            mode, status, epoch, ack_seq, sample_us, qw, qx, qy, qz, cmd_age = struct.unpack_from(
                "<BBBH I hhhh H", frame, 3
            )
            self.last_pose = {
                "mode": mode,
                "status": status,
                "epoch": epoch,
                "ack_seq": ack_seq,
                "sample_us": sample_us,
                "cmd_age": cmd_age,
                "q": (qw / 16384.0, qx / 16384.0, qy / 16384.0, qz / 16384.0),
            }
        elif msg_type == MSG_SYNC_RESPONSE:
            self.sync_ok += 1


def main() -> int:
    parser = argparse.ArgumentParser(description="V3-lite 串口持续发包测试脚本")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="串口设备路径 (默认: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=115200, help="波特率 (默认: 115200)")
    parser.add_argument("--hz", type=float, default=100.0, help="发送频率 Hz (默认: 100)")
    parser.add_argument("--yaw", type=float, default=0.0, help="固定发送的 yaw 角度/度 (默认: 0.0)")
    parser.add_argument("--pitch", type=float, default=0.0, help="固定发送的 pitch 角度/度 (默认: 0.0)")
    parser.add_argument("--sweep", action="store_true", help="开启缓慢正弦摆动 yaw (±10°) 方便观察响应")
    parser.add_argument("--print-hex", action="store_true", help="打印首帧十六进制报文")
    args = parser.parse_args()

    try:
        ser = serial.Serial(args.port, args.baud, timeout=0)
    except serial.SerialException as exc:
        print(f"[serial_tx_test] 打开串口失败 {args.port}: {exc}", file=sys.stderr)
        return 1

    print(
        f"[serial_tx_test] 已打开 {args.port} @ {args.baud}bps, "
        f"发送频率={args.hz}Hz, yaw={args.yaw}°, pitch={args.pitch}°, sweep={args.sweep}"
    )
    print("[serial_tx_test] 按 Ctrl+C 停止")

    rx_parser = FrameParser()
    period = 1.0 / max(1.0, args.hz)
    seq = 1
    tx_count = 0
    rx_bytes = 0
    t_start = time.monotonic()
    last_report = t_start
    next_send = t_start
    printed_hex = False

    try:
        while True:
            now = time.monotonic()
            if now >= next_send:
                epoch = 1
                ref_us = int((now - t_start) * 1e6) & 0xFFFFFFFF
                if rx_parser.last_pose is not None:
                    if rx_parser.last_pose["epoch"] != 0:
                        epoch = rx_parser.last_pose["epoch"]
                    ref_us = rx_parser.last_pose["sample_us"]

                yaw = args.yaw
                if args.sweep:
                    yaw += 10.0 * math.sin(2.0 * math.pi * 0.5 * (now - t_start))

                flags = FLAG_CONTROL_ENABLE | FLAG_TARGET_VALID | FLAG_REFERENCE_TIME_VALID
                frame = build_command_frame(seq, epoch, ref_us, yaw, args.pitch, flags)
                ser.write(frame)
                tx_count += 1
                seq = (seq + 1) & 0xFFFF
                if seq == 0:
                    seq = 1
                if args.print_hex and not printed_hex:
                    print(f"[serial_tx_test] 首帧TX(18B): {frame.hex(' ')}")
                    printed_hex = True
                next_send += period
                if next_send < now - period:
                    next_send = now + period

            chunk = ser.read(512)
            if chunk:
                rx_bytes += len(chunk)
                rx_parser.feed(chunk)

            if now - last_report >= 1.0:
                pose_info = "none"
                if rx_parser.last_pose is not None:
                    p = rx_parser.last_pose
                    pose_info = (
                        f"mode={p['mode']} status=0x{p['status']:02x} epoch={p['epoch']} "
                        f"ack={p['ack_seq']} age={p['cmd_age']}ms"
                    )
                print(
                    f"[t={now - t_start:5.1f}s] tx_frames={tx_count} (last_seq={seq - 1}) | "
                    f"rx_bytes={rx_bytes} pose_ok={rx_parser.pose_ok} crc_err={rx_parser.crc_err} | "
                    f"last_pose: {pose_info}"
                )
                last_report = now

            sleep_s = max(0.0, min(0.005, next_send - time.monotonic()))
            if sleep_s > 0:
                time.sleep(sleep_s)
    except KeyboardInterrupt:
        print("\n[serial_tx_test] 已停止")
    finally:
        ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
