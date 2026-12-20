import sys
sys.path.insert(0, '/home/ubuntu22/Astra/Autoaim_workv3/comm_latency_lab')
import serial, time, statistics
from v3_lite_latency_probe import StreamParser, decode_pose, build_command, crc16_ccitt_false, SOF0, SOF1

def build_sync(sid):
    f = bytearray(10)
    f[0], f[1], f[2] = SOF0, SOF1, 0x02
    f[3] = sid & 0xFF
    f[8:10] = crc16_ccitt_false(f[2:8]).to_bytes(2, 'little')
    return bytes(f)

uart = serial.Serial('/dev/ttyUSB0', 115200, timeout=0)
parser = StreamParser()
epoch = None; seq = None
pending = []           # (seq, t_perf)
poses = []             # (t, ack, age, epoch, mode)
syncs = []             # (t, rtt_ms, ec_int_ms)
sync_pending = {}
sid = 0
t0 = time.perf_counter()
deadline = t0 + 15.0
next_cmd = 0.0; next_sync = 0.0
while time.perf_counter() < deadline:
    now = time.perf_counter()
    if epoch is not None and seq is not None and now >= next_cmd:
        uart.write(build_command(seq, epoch))
        pending.append((seq, now))
        seq = (seq + 1) & 0xFFFF or 1
        next_cmd = now + 0.05
    if now >= next_sync:
        sid = (sid + 1) & 0xFF
        uart.write(build_sync(sid))
        sync_pending[sid] = time.monotonic_ns() // 1000
        next_sync = now + 1/30
    n = uart.in_waiting
    if n:
        arrive = time.perf_counter()
        for f in parser.feed(uart.read(n)):
            if f[2] == 0x81:
                p = decode_pose(f)
                if p:
                    if seq is None: seq = (p.ack_command_sequence + 1) & 0xFFFF or 1
                    if p.pose_epoch: epoch = p.pose_epoch
                    poses.append((arrive, p.ack_command_sequence, p.command_age_ms, p.pose_epoch, p.control_mode))
            elif f[2] == 0x83:
                s = f[3]
                if s in sync_pending:
                    t4 = time.monotonic_ns() // 1000
                    rtt = (t4 - sync_pending.pop(s)) / 1000
                    t2 = int.from_bytes(f[8:12], 'little'); t3 = int.from_bytes(f[12:16], 'little')
                    syncs.append((arrive, rtt, abs(((t3 - t2 + 2**31) % 2**32 - 2**31) / 1000)))
    time.sleep(0.0005)
uart.close()

# 命令->ack 延迟（批处理语义）
acks = []
for t, ack, age, ep, mode in poses:
    while pending and ((ack - pending[0][0] + 0x8000) & 0xFFFF) - 0x8000 >= 0:
        s_, ts_ = pending.pop(0)
        acks.append(((t - ts_) * 1000, t - t0))
lat = sorted(v for v, _ in acks)
pct = lambda v, p: v[round((len(v)-1)*p)]
print(f'命令 {len(acks)} 条: P50={pct(lat,.5):.1f} P95={pct(lat,.95):.1f} max={lat[-1]:.1f} ms, >30ms 有 {sum(1 for v in lat if v>30)} 条')
sl = sorted(r for _, r, _ in syncs); ei = sorted(e for _, _, e in syncs)
print(f'sync {len(syncs)} 条: RTT max={sl[-1]:.1f}ms, 电控内部 max={ei[-1]:.1f}ms')
# 时间对齐: 命令慢事件的时刻 vs sync 慢事件
cmd_slow = [round(at,2) for v, at in acks if v > 30]
sync_slow = [round(at,2) for _, r, at in syncs if r > 15]
print(f'命令>30ms 时刻: {cmd_slow[:15]}')
print(f'sync>15ms 时刻: {sync_slow[:15]}')
# pose 流里的 epoch/mode 是否稳定
eps = {e for _,_,_,e,_ in poses}; modes = {m for _,_,_,_,m in poses}
print(f'pose epoch 取值: {eps}, mode 取值: {modes}, pose 帧数: {len(poses)}')
