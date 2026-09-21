# 电控 UART 三帧协议与时间语义

权威规格：`docs/current_serial_protocol(1).md` 与 `docs/superpowers/specs/2026-09-03-ec-uart-protocol-rewrite-design.md`。

物理层：**115200 8N1，无软/硬流控**。Jetson Orin NX 默认 **`/dev/ttyTHS1`**。

## 1. 当前线上三帧（定稿）

| 方向 | 帧 | 长度 | 帧头/帧尾 |
|---|---|---:|---|
| 视觉 → 电控 | TX | 16 B | `0x43 … 0xFF` |
| 电控 → 视觉 | RX-A（角度反馈） | 8 B | `0xAA … 0xBB` |
| 电控 → 视觉 | RX-B（时间戳回显 + 可选四元数） | 16 B | `0xAC 0x01 … 0xCA` |

> **历史/废弃，不可实现：** 12 字节 TX；RX-B bytes 2–5 填板端 `board_time_ms`；独立“旧 16 字节姿态包”与 RX-B 并存的发包指导。以上均不是当前代码语义。

### 1.1 TX 字段与 yaw 控制语义

| 字节 | 字段 | 类型/单位 |
|---|---|---|
| 0 | 帧头 `0x43` | `uint8` |
| 1 | `has_target` | `0` 无有效目标，`1` 有有效目标 |
| 2 | `fire` | `0/1`；无有效目标时必须为 `0` |
| 3–4 | `aim_yaw` | `int16` LE，单位 `0.01°` |
| 5–6 | `aim_pitch` | `int16` LE，单位 `0.01°` |
| 7–8 | `armor_x` | `uint16` LE，像素 |
| 9–10 | `armor_y` | `uint16` LE，像素 |
| 11–14 | `tx_timestamp_ms` | `uint32` LE |
| 15 | 帧尾 `0xFF` | `uint8` |

`aim_yaw` 是目标相对相机光轴的水平角误差，不是编码器角或世界绝对角；左正、右负。电控必须按有符号数解析：

```c
int16_t yaw_raw = (int16_t)(((uint16_t)rx[4] << 8) | (uint16_t)rx[3]);
float aim_yaw_deg = yaw_raw / 100.0f;
```

在 `relative_position` 模式中，视觉发送完整相对角，不乘旧 bang-bang 模式使用的 `0.55` 阻尼增益。

`serial.yaw_control_mode` 定义电控契约：

- `legacy_bangbang`（缺省）：兼容未升级固件的旧刹停/扫描行为。
- `relative_position`：电控每次收到 `has_target=1` 的包，以当前实际编码器为基准重新生成位置目标：

```c
yaw_target_ecd = normalize_ecd(
    yaw_current_ecd + deg_to_ecd(aim_yaw_deg));
```

禁止写成 `yaw_target_ecd += deg_to_ecd(aim_yaw_deg)`，否则重复收到同一误差会让目标持续跑远。`has_target=0` 时忽略 yaw 数值、保持上一位置目标并禁止开火，不得自动进入扫描。扫描如有需要，应使用独立模式。

`relative_position` 模式要求电控使用最短环形编码器误差做位置外环，再经过速度限幅和加速度斜坡进入速度/电流内环；静摩擦补偿放在速度侧，不能把视觉角度重新量化成 `0/±固定值`。

## 2. TX 时间戳（bytes 11–14）

- 视觉发送时写入 **主机墙钟毫秒** 低 32 位（`uint32` LE），与 `has_target` 无关。
- 电控须在 RX-B bytes 2–5 **原样回显**该值，用于半 RTT 估算。
- `relative_position` 无目标包会保留上一 yaw 便于诊断，但 `has_target=0`，电控必须忽略该角度。

延迟计算：

```text
elapsed_ms = (host_wall_ms_now - echoed_tx_ms) mod 2^32
transport_latency_ms = elapsed_ms / 2    （仅当 0 < elapsed_ms < 2000）
```

OSD/trace 字段 `transport_latency_ms` 即上述半 RTT；`-1` 表示尚无有效测量。
`echoed_tx_ms=0` 是兼容探测包/旧无目标包的 sentinel：结构合法的 RX-B 仍刷新 `echo_fresh`，
但不产生延迟样本，也不计入超窗。重复或超窗的非零 echo 同样刷新 freshness，
仅分别增加 `echo_dup` / `echo_oow`，并保留最近一次有效延迟值。

## 3. RX-B：回显 vs 四元数（语义分离）

| 区域 | 含义 | 无效时影响 |
|---|---|---|
| bytes 0–5, 15 | 帧结构 + **echoed_tx_ms** | 整帧 RX-B 无效；`echo_fresh=0` |
| bytes 6–14 | 可选四元数 + `flags.bit0` | 仅影响 IMU 姿态历史；**不影响**回显有效性 |

bytes 6–14 全零是合法 RX-B；仍应更新 `echo_fresh` 与 `transport_latency_ms`。
若 timestamp 为 NoTarget sentinel 0，则只更新 `echo_fresh`，延迟值保持不变。

四元数有效条件：`flags.bit0=1` 且模长误差 ≤ 0.1。无效四元数不进入姿态队列，但不作废时间戳回显。

## 4. RX-A 用途与 freshness 字段

RX-A（8 字节）用途：

1. `latest_feedback()` / 火控误差比较
2. legacy 姿态历史（回退 `pose_at()`）
3. OSD `fb_valid`（**仅**表示最近 RX-A 解析成功，不等于整条 RX 健康）

诊断 freshness（相互独立）：

| 字段 | 含义 |
|---|---|
| `legacy_fresh` | 200 ms 内收到有效 RX-A |
| `echo_fresh` | 200 ms 内收到有效 RX-B 回显 |
| `pose_fresh` / `ec_feedback_fresh` | `pose_at(query_time)` 命中（后者为兼容别名） |

## 5. RX-A 字段定义与角度编码

代码位置：帧结构 `io/uart_link.hpp`（`FeedbackFrame`）、解析 `io/uart_link.cpp`、
消费 `app/runtime.cpp`、开火门控 `tracking/fire_controller.cpp`。

### 5.1 字节布局（8 B，小端，无 CRC）

只靠 `0xAA` 帧头 + `0xBB` 帧尾对齐；中间字节错乱时从下一个 `0xAA` 重新找包。

| 字节 | 字段 | 说明 |
|---|---|---|
| 0 | `0xAA` | 帧头 |
| 1 | `mode` | 预留；当前视觉不使用，固定发 `0` |
| 2–3 | `yaw_raw` | `uint16` LE，线性映射编码（见 5.2） |
| 4–5 | `pitch_raw` | `uint16` LE，同上 |
| 6 | `shoot_state` | 预留；当前视觉不使用，固定发 `0` |
| 7 | `0xBB` | 帧尾 |

视觉实际依赖的只有 `yaw` 和 `pitch`；`yaw_rate` / `pitch_rate` 由视觉对相邻帧
差分得到，电控不必回传。

### 5.2 角度编码（uint16 线性映射，不是 int16*100）

```c
angle_deg = raw * 360.0 / 65535.0 - 180.0;
raw = round((angle_deg + 180.0) / 360.0 * 65535.0);   // 编码前先限幅到 [-180, 180]
```

边界：`-180° → 0`，`0° → 32768`，`+180° → 65535`。

示例（`yaw=10.0°`、`pitch=-5.0°`、`mode=0`、`shoot_state=0`）：
`yaw_raw=0x871B`、`pitch_raw=0x7C71`，小端发送 `AA 00 1B 87 71 7C 00 BB`。

### 5.3 符号约定（必须与 TX 控制角同一套定义）

- 云台系：前 `+x`、左 `+y`、上 `+z`
- **yaw 左正右负**（`yaw > 0` 目标朝左）；**pitch 下正上负**（`pitch > 0` 目标朝下）
- 电控历史定义相反时可临时用 `serial.rx_invert_yaw` / `serial.rx_invert_pitch`
  反向；对接时仍建议统一到协议定义，否则开火判定会因误差符号不一致而失效。
- 如果电控机械 pitch 必须保留原符号，但该符号与视觉姿态解算相反，可设置
  `serial.pose_invert_pitch: true`。它只反转写入 legacy 姿态历史的 pitch，不改变
  `latest_feedback()`、发送方向、机械软限位或开火判断使用的反馈值。

### 5.4 可直接转发电控的简版说明

```text
当前视觉已经实现的电控反馈协议是 8 字节：

byte0  = 0xAA
byte1  = mode
byte2  = yaw_raw_L
byte3  = yaw_raw_H
byte4  = pitch_raw_L
byte5  = pitch_raw_H
byte6  = shoot_state
byte7  = 0xBB

其中真正必须有意义的字段只有 yaw 和 pitch。
mode 先发 0，shoot_state 先发 0 即可。

yaw/pitch 的编码方式：
angle_deg = raw * 360 / 65535 - 180
raw = round((angle_deg + 180) / 360 * 65535)

小端发送。

角度符号统一按：
yaw 左正右负
pitch 下正上负

建议回传频率 >= 50Hz，推荐 100~200Hz。
当前视觉对反馈超时判定是 200ms。

如果要接姿态时间对齐，再额外发一条 16 字节 RX-B 包：

byte0    = 0xAC
byte1    = 0x01
byte2~5  = echoed_tx_ms (uint32 LE) — 原样回显视觉 TX 时间戳，不是板端时间
byte6~13 = 可选四元数 qx,qy,qz,qw (int16/1e4)，全零合法
byte14   = flags，bit0=quat_valid
byte15   = 0xCA

时间戳回显有效性独立于四元数：bytes 6–14 全零仍可用于延迟测量。
视觉会优先用四元数做解算链姿态时间对齐，旧 8 字节包继续保留给状态/火控用。

物理层：115200 8N1，无流控；NX 用 /dev/ttyTHS1。
验收：先 PTY/回环单测，再接 EC；OSD 看 legacy_fresh 与 echo_fresh，勿只用 fb_valid。
```

## 6. 频率建议

```yaml
serial:
  feedback_timeout_ms: 200
  pose_timeout_ms: 200
```

- RX-A：≥ 50 Hz，推荐 100–200 Hz，稳定周期
- RX-B 回显：建议与视觉 TX 同频或更高
- 可选四元数：≥ 100 Hz（若启用 IMU 姿态对齐）

## 7. 与 8 字节包的关系

RX-B **不能替代** RX-A。只发 RX-B 时：可能有 `echo_fresh=1`，但 `legacy_fresh=0`、`fb_valid=0`，默认 `require_fresh_feedback: true` 会阻止开火。

同一 UART 流可连续发送 RX-A 与 RX-B（顺序任意）；解析器按帧头分流。

## 8. 联调顺序

1. 本机 `ctest -R test_uart_`（PTY，无硬件）
2. 软件回环（socat/短接 TX-RX）：验证 TX 16B；回环 `0x43…` 字节通常计 **`noise_bytes`**，不增 RX-A/RX-B invalid（除非噪声误触发 `0xAA`/`0xAC` 候选且尾/版本错）
3. 接 EC：pinmux、3.3V TTL、**共地**、TX↔RX 交叉
4. 确认 `legacy_fresh`、`echo_fresh`、`pose_fresh` 可独立变化

未通过物理层检查前，不得声称“串口已通”。

## 9. 常见错误

- 把 RX-B bytes 2–5 写成板端时间 → 延迟统计错误，验收不通过
- 只发 RX-B 不发 RX-A → 火控认为反馈不新鲜
- 用 `fb_valid` 判断整条 RX 链路 → 应看 `legacy_fresh` / `echo_fresh` / 错误计数
- 仍发 12 字节 TX → 解析错位
- 主机 `system_clock` 被 NTP/人工校时跳变时，单个 elapsed 可能变成 0 或超出
  2000 ms 窗口并计入 `echo_oow`；这是墙钟回显方案的预期保护，后续正常样本会恢复。
