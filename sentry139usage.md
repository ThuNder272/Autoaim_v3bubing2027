cd /home/nvidia/AutoAim_work_v2

sudo chmod a+rw /dev/ttyTHS1

export LD_LIBRARY_PATH=/home/nvidia/daheng_sdk/runtime_unpack/Galaxy_camera/lib/armv8${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

DISPLAY=:0 XAUTHORITY=/home/nvidia/.Xauthority \
./build/sf2_main configs/live_mer139.yaml

# Jetson NX：139 哨兵启动步骤（带窗口、真实串口、暂不开火）

本流程使用 MER-139 相机和真实电控串口，会向电控发送瞄准包，但保持
`fire.enabled: false`。

## 1. 进入 NX 项目目录

```bash
cd /home/nvidia/AutoAim_work_v2
```

## 2. 确认程序和 NX 本机 TensorRT 引擎

```bash
ls -l build/sf2_main assets/rm4pt_best_nx_local.engine
./build/sf2_trt_probe assets/rm4pt_best_nx_local.engine
```

最后应显示 `[trt_probe] ok`。

## 3. 首次启动前生成 139 哨兵 NX 配置

必须先执行本步骤，否则程序会报告：

```text
[sf2_main] fatal error: bad file: configs/sentry_mer139_nx_tracking.yaml
```

```bash
cp configs/sentry_mer139.yaml configs/sentry_mer139_nx_tracking.yaml

sed -i \
  's#engine_path:.*#engine_path: ../assets/rm4pt_best_nx_local.engine#' \
  configs/sentry_mer139_nx_tracking.yaml

ls -l configs/sentry_mer139_nx_tracking.yaml
```

## 4. 确认真实电控串口

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyTHS* 2>/dev/null
```

139 哨兵配置默认使用 `/dev/ttyUSB0`。如果实际串口是 `/dev/ttyTHS1`，执行：

```bash
sed -i 's#port: /dev/ttyUSB0#port: /dev/ttyTHS1#' \
  configs/sentry_mer139_nx_tracking.yaml
```

仅在出现 `Permission denied` 时执行（端口名应改成实际电控串口）：

```bash
sudo chmod a+rw /dev/ttyUSB0
```

## 5. 启动前确认保持不开火

```bash
grep -E 'show_window:|engine_path:|port:|simulate_feedback:' \
  configs/sentry_mer139_nx_tracking.yaml
grep -A8 '^fire:' configs/sentry_mer139_nx_tracking.yaml
```

必须确认：

- `show_window: true`
- `engine_path: ../assets/rm4pt_best_nx_local.engine`
- `port` 是真实电控串口
- `simulate_feedback: false`
- `fire.enabled: false`

## 6. 正式启动指令

NX 未安装 Miniconda 时不要执行 `run_sf2.sh`，直接运行：

```bash
cd /home/nvidia/AutoAim_work_v2
export LD_LIBRARY_PATH=/home/nvidia/daheng_sdk/runtime_unpack/Galaxy_camera/lib/armv8${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

DISPLAY=:0 XAUTHORITY=/home/nvidia/.Xauthority \
./build/sf2_main configs/sentry_mer139_nx_tracking.yaml
```

按 `q` 关闭显示窗口，也可以在终端按 `Ctrl+C` 停止程序。





# 实车测试用法

## 0. 当前优先：静态符号标定

确认视觉 yaw/pitch 正方向与云台一致（不开火）：

```bash
cd /home/ubuntu22/Astra/AutoAim_work_v2
sudo chmod a+rw /dev/ttyUSB0   # 仅当 Permission denied 时

python3 tools/send_fixed_aim.py \
  --port /dev/ttyUSB0 \
  --yaw 10 \
  --pitch 0 \
  --rate 50
```

- `yaw=+10` 应向左（若相反，改配置 `serial.tx_invert_yaw`）
- 再测 `pitch=+5`：应向下（若相反，改 `serial.tx_invert_pitch`）
- 场景 8 接口说明：`docs/time_serial_protocol.md`（RX-A/RX-B 字段与符号约定）

## 0.1 场景 8 离线前馈（yaw）

输入角度 CSV（含 `t_s` 与 `yaw_deg` 或 `yaw_rad`），输出 `θ/ω/α/cmd_ff`：

```bash
python3 tools/compute_gimbal_ff.py \
  --input path/to/yaw_angles.csv \
  --output build/yaw_ff_trajectory.csv \
  --angle-unit deg
```

默认参数：`J=0.0921, B=0.5756, C=0.00079, Tf=2.9718`（电控 yaw 标定）。

---

# 3 号步兵 UART 发包/回包延迟测试

本测试只测以下区间：

```text
视觉主机写出测试包 → 电控收到并回显时间戳 → 视觉主机收到回包
```

它不启动相机、模型推理、目标检测、跟踪、解算、云台运动或开火逻辑，因此不是整套自瞄链路延迟。

显示的 `half_rtt_ms` 是 `往返时间 / 2`，属于估算单程通讯延迟。结果仍会包含 UART 传输、电控回显任务调度和主机串口读取调度时间。

## 电控协议要求

视觉发送固定 16 字节安全测试包：

```text
byte0      = 0x43
byte1      = 0x00  // has_target=0
byte2      = 0x00  // fire=0
byte3~10   = 0
byte11~14  = uint32 发送时间戳，毫秒，小端
byte15     = 0xFF
```

电控收到后，将 `byte11~14` 原样复制到下面的回包：

```text
byte0      = 0xAC
byte1      = 0x01
byte2~5    = 收到的视觉时间戳，原样回显
byte6~14   = 任意值，延迟测试不解析
byte15     = 0xCA
```

不要在 `byte2~5` 填电控自身的 `HAL_GetTick()`；本测试要求回显视觉发送的时间戳。

## 启动指令

进入仓库：

```bash
cd /home/ubuntu22/Astra/AutoAim_work_v2
```

如果环境缺少串口库：

```bash
python3 -m pip install pyserial
```

使用 `/dev/ttyUSB0` 测试 60 秒，50 Hz 发包，并保存 CSV：

```bash
python3 tools/test_uart_latency.py \
  --port /dev/ttyUSB0 \
  --baud 115200 \
  --rate 50 \
  --duration 60 \
  --csv build/uart_latency.csv
```

如果 3 号步兵使用 `/dev/ttyTHS1`：

```bash
python3 tools/test_uart_latency.py \
  --port /dev/ttyTHS1 \
  --baud 115200 \
  --rate 50 \
  --duration 60 \
  --csv build/uart_latency.csv
```

持续运行到手动按 `Ctrl+C`：

```bash
python3 tools/test_uart_latency.py --port /dev/ttyUSB0 --baud 115200 --rate 50
```

## 输出说明

终端示例：

```text
样本=100 最新=5.00ms 平均=5.55ms 中位=5.50ms P95=7.50ms 最小=3.50ms 最大=8.00ms
```

- `最新`：最新一次有效回显的半 RTT。
- `平均/中位/P95`：所有不重复有效回显的统计值。
- `最小/最大`：有效样本范围。
- 电控重复回传同一个旧时间戳时，该重复包不会进入统计。
- 往返时间为 `0 ms` 或不小于 `2000 ms` 的异常样本不会进入统计。

CSV 字段中的 `round_trip_ms` 是完整往返时间，`half_rtt_ms` 是显示使用的估算单程通讯延迟。

## 常见问题

串口权限不足：

```bash
sudo usermod -aG dialout "$USER"
```

执行后重新登录；临时测试也可使用：

```bash
sudo chmod a+rw /dev/ttyUSB0
```

找不到串口时检查设备名：

```bash
ls /dev/ttyUSB* /dev/ttyACM* /dev/ttyTHS* 2>/dev/null
```

一直没有有效样本时，依次检查：

1. 电控是否按 16 字节解析 `0x43 ... 0xFF`。
2. 电控是否原样回显视觉包的 `byte11~14`。
3. 回包是否严格为 16 字节、`byte0=0xAC`、`byte1=0x01`、`byte15=0xCA`。
4. 串口设备名、波特率和接线是否正确。
