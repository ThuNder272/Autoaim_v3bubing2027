#!/usr/bin/env python3
"""自瞄检测结果 UDP 接收示例（自定义图传 UI 客户端参考实现）。

用法:
    python receive_demo.py                     # 监听 0.0.0.0:12000
    python receive_demo.py --port 12000 --full # 打印完整 JSON

只依赖标准库。收到的包结构见 udp_detection_protocol.md。
拿到 num_id 后，用裁判系统数据查该机器人血量，叠画到框上即可。
"""

import argparse
import json
import socket
import time

COLOR_NAMES = ["blue", "red", "extinguish", "purple"]
NUM_NAMES = ["sentry", "one", "two", "three", "four", "five", "outpost", "base", "not_armor"]

# num_id -> 机器人角色（按 RM 规则），供 UI 标注参考
NUM_ROLE = {
    0: "哨兵", 1: "英雄", 2: "步兵", 3: "步兵", 4: "步兵", 5: "步兵",
    6: "前哨站", 7: "基地", 8: "非装甲板",
}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0", help="绑定地址 (默认 0.0.0.0)")
    parser.add_argument("--port", type=int, default=12000, help="UDP 端口 (默认 12000)")
    parser.add_argument("--full", action="store_true", help="打印完整 JSON")
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.host, args.port))
    sock.settimeout(10.0)
    print(f"listening on {args.host}:{args.port} ... (Ctrl+C 退出)")

    last_frame_id = -1
    received = 0
    dropped_stale = 0
    try:
        while True:
            try:
                data, addr = sock.recvfrom(65536)
            except socket.timeout:
                print("(10s 无数据)")
                continue
            try:
                msg = json.loads(data)
            except json.JSONDecodeError:
                continue
            if msg.get("type") != "sf2_detections":
                continue

            # 丢掉乱序旧包
            frame_id = msg["frame_id"]
            if frame_id <= last_frame_id:
                dropped_stale += 1
                continue
            last_frame_id = frame_id
            received += 1

            if args.full:
                print(json.dumps(msg, ensure_ascii=False))
                continue

            dets = []
            for d in msg["detections"]:
                role = NUM_ROLE.get(d["num_id"], "?")
                x, y, w, h = d["bbox"]
                dets.append(f"{d['label']}({role}) conf={d['conf']:.2f} @({x},{y},{w},{h})")
            stamp = time.strftime("%H:%M:%S")
            print(
                f"[{stamp}] frame={frame_id} status={msg['status']} fps={msg['fps']:.0f} "
                f"img={msg['width']}x{msg['height']} enemy={msg['enemy_color']} "
                f"targets={len(msg['detections'])}"
            )
            for line in dets:
                print(f"    {line}")
    except KeyboardInterrupt:
        pass
    finally:
        print(f"\nreceived={received} dropped_stale={dropped_stale}")


if __name__ == "__main__":
    main()
