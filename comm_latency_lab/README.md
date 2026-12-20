# comm_latency_lab — 通讯链路延迟测试工作空间

独立于主程序的串口链路测试工具集。当前包含一个脚本：

- `v3_lite_latency_probe.py` — 面向 v3-lite 协议电控板的
  「命令→回执延迟 + 长时间稳定性」测试。

线上协议定义见 [`docs/视觉电控_V3-lite通讯协议_v1.md`](../docs/视觉电控_V3-lite通讯协议_v1.md)。

## 快速开始

先跑本机回环自测（不需要任何硬件，验证脚本自身正确性）：

```bash
python3 comm_latency_lab/v3_lite_latency_probe.py --self-test
```

自测包含两部分：与仓库 C++ 测试（`tests/test_gimbal_v3_lite_wire.cpp`）
的 golden 帧对拍，以及用 pty 模拟电控板的全链路回环。

连接真实电控板后（台架、拨杆手动挡或电机断电）：

```bash
# 十分钟稳定性实测（对应 README 待办里的 UART 十分钟实测）
python3 comm_latency_lab/v3_lite_latency_probe.py \
    --port /dev/ttyUSB0 --duration 600 \
    --csv comm_latency_lab/results/pc_bench_600s.csv

# 快速看一眼链路健康度，跑到 Ctrl-C 为止
python3 comm_latency_lab/v3_lite_latency_probe.py --port /dev/ttyUSB0
```

依赖：Python 3 + pyserial（`python3 -m pip install pyserial`）。

## 串口端口

| 平台 | 典型端口 |
|---|---|
| PC（USB 转 TTL） | `/dev/ttyUSB0`（默认） |
| NUC | `/dev/ttyUSB0` 或 `/dev/ttyACM0`，按接线确认 |
| NX（参考） | `/dev/ttyTHS1` / `/dev/ttyTHS2`，按接线确认 |

找不到端口时用 `ls /dev/ttyUSB* /dev/ttyACM*` 确认；权限不足时
`sudo usermod -aG dialout $USER` 后重新登录。

## 它测什么、怎么测

脚本只发送 **flags=0 的安全 COMMAND**（`CONTROL_ENABLE=0`、
`TARGET_VALID=0`、`FIRE_REQUEST=0`、角度 0），不会请求接管云台、
不会开火。`pose_epoch` 自动取自最新收到的 POSE，学不到有效 epoch 前
不发命令。

测量内容：

1. **命令→回执延迟**：命令序号 N 写入串口的时刻，到第一帧
   `ack_command_sequence` 覆盖 N 的 POSE 到达本机的时刻。
   该值包含电控处理、等待下一个 POSE 发送时隙的相位差和双向串口
   传输，因此**大于**纯串口传输延迟，可当作命令下发路径的观测上限。
2. **长时间稳定性**：回执率、超时丢包（默认 200ms 判超时）、
   POSE 到达周期 P50/P95 与最大间隙（默认 >50ms 记一次间隙）、
   CRC 错误、未知帧类型、pose_epoch 变化次数、EC 侧
   `command_age_ms`、`control_mode` 分布。

## 输出

终端每 2 秒打印一行进度，结束时打印汇总。`--csv` 逐事件写入
（`results/` 目录已被 git 忽略，不会弄脏仓库）：

| 列 | 含义 |
|---|---|
| `time_s` | 测试开始起的秒数 |
| `event` | `cmd_ack` / `cmd_miss` / `pose_gap` / `epoch_change` |
| `sequence` | 命令序号（cmd_* 事件） |
| `ack_latency_ms` | 回执延迟（cmd_ack） |
| `pose_period_ms` | 回执时刻的 POSE 周期（cmd_ack） |
| `gap_ms` | 间隙时长（pose_gap） |

## 常用参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--port` | `/dev/ttyUSB0` | 串口设备 |
| `--baud` | `115200` | 波特率（协议固定 115200 8N1） |
| `--rate` | `20` | COMMAND 发送频率 Hz |
| `--duration` | `0` | 测试秒数，0 = 到 Ctrl-C |
| `--ack-timeout` | `0.2` | 回执超时秒数 |
| `--gap-threshold` | `50` | POSE 间隙告警阈值 ms |
| `--csv` | 无 | CSV 输出路径 |

## 安全注意

- 命令 flags=0 不请求控制、不开火，但**若云台拨杆本就在自动挡**，
  电控会因「无目标」自行进入 SCAN 扫描——这是电控状态机的正常
  行为，与本脚本无关。台架测试建议拨杆手动挡或电机断电。
- 不要在比赛或有人站在云台运动范围时长时间跑探测。

## 与其他工具的关系

- 主程序自带的时钟同步（SYNC_REQUEST/RESPONSE）也会持续测 RTT 并写进
  frame trace CSV 的 `v3_clock_rtt_us` 列；那是「跑完整视觉链路时」的数据，
  本工作空间的脚本是「不开视觉链路、单独测链路」用的。
- `tools/test_uart_latency.py` 是旧协议（0x43/0xAC 回显）版本，
  对 v3-lite 电控板无效，仅适用于 `firmware/chain_debug_nx` 调试固件。
