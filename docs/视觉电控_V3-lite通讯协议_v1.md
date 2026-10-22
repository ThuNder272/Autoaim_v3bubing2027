# 视觉—电控 V3-lite 通讯协议 v1

> 协议标识：`absolute_inertial_v3_lite_v1`  
> 本文是视觉端与电控端共同遵守的线上协议定义。多字节字段均为小端，除特别说明外，整数均为无符号整数。  
> 2026-10-13：`POSE.control_mode` 新增 `SCAN=4`。该值是正常工作状态，不是故障。

## 1. 物理层与通用约定

- 串口：USART，115200 baud，8N1，无流控。
- 帧头：固定为 `A5 5A`。
- 帧尾：无。
- 多字节整数：小端。
- 有符号整数：二进制补码。
- 时间：32 位微秒计数，按模 `2^32` 运算。
- 所有帧长度固定，由 `message_type` 唯一决定。

### 1.1 CRC16

算法为 CRC-16/CCITT-FALSE：

- polynomial：`0x1021`
- init：`0xFFFF`
- refin/refout：false
- xorout：`0x0000`
- 计算范围：`frame[2 : frame_size - 2]`，包含 `message_type`，不包含帧头与末尾 CRC
- CRC 在线上按小端存放：低字节在前，高字节在后

参考实现：

```c
uint16_t crc16_ccitt_false(const uint8_t *data, size_t size)
{
  uint16_t crc = 0xFFFFu;
  for (size_t i = 0; i < size; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (unsigned bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) != 0u
        ? (uint16_t)((crc << 1) ^ 0x1021u)
        : (uint16_t)(crc << 1);
    }
  }
  return crc;
}
```

## 2. 消息总览

| 方向 | 消息 | type | 固定帧长 |
|---|---|---:|---:|
| 视觉 → 电控 | COMMAND | `0x01` | 18 B |
| 视觉 → 电控 | SYNC_REQUEST | `0x02` | 10 B |
| 电控 → 视觉 | POSE | `0x81` | 24 B |
| 电控 → 视觉 | SYNC_RESPONSE | `0x83` | 18 B |

任何未知 `message_type` 均为非法帧。

## 3. COMMAND（视觉 → 电控，`0x01`，18 B）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | SOF0 | `0xA5` |
| 1 | 1 | u8 | SOF1 | `0x5A` |
| 2 | 1 | u8 | type | `0x01` |
| 3 | 1 | u8 | flags | 见下文 |
| 4 | 2 | u16 | command_sequence | 命令序号，模 `2^16` 递增 |
| 6 | 1 | u8 | pose_epoch | 必须与最新可用 POSE 一致，且不得为 0 |
| 7 | 1 | u8 | reserved | 必须为 0 |
| 8 | 4 | u32 | reference_time_ec_us | 命令参考时刻，电控时钟域，单位 µs |
| 12 | 2 | i16 | aim_yaw_cdeg | 绝对 yaw，单位 0.01° |
| 14 | 2 | i16 | aim_pitch_cdeg | 绝对 pitch，单位 0.01°，上正下负 |
| 16 | 2 | u16 | crc16 | 小端 |

### 3.1 flags

| bit | 名称 | 语义 |
|---:|---|---|
| 0 | `CONTROL_ENABLE` | 允许电控接管云台 |
| 1 | `TARGET_VALID` | 本帧包含真实有效目标 |
| 2 | `FIRE_REQUEST` | 请求开火 |
| 3 | `REFERENCE_TIME_VALID` | `reference_time_ec_us` 有效 |
| 4..7 | reserved | 必须为 0 |

### 3.2 COMMAND 强制校验

任一条件不满足时，电控应整帧拒绝，不执行部分字段：

1. CRC、帧头、type、帧长必须正确。
2. `flags & 0xF0 == 0`。
3. `reserved == 0`。
4. `pose_epoch != 0`，并与电控当前 epoch 一致。
5. `-18000 <= aim_yaw_cdeg < 18000`，yaw 上界为开区间。
6. `-18000 <= aim_pitch_cdeg <= 18000`。
7. `FIRE_REQUEST` 必须同时带 `CONTROL_ENABLE | TARGET_VALID`。
8. `TARGET_VALID` 必须同时带 `REFERENCE_TIME_VALID`。
9. 有效目标的 `reference_time_ec_us` 必须落在电控当前时钟约 ±50 ms 的接受窗口内。

### 3.3 角度符号

- yaw：世界系 ZYX yaw；视觉端可通过装配配置做整体方向翻转，但不得改变线上协议定义。
- pitch：上正下负。正值表示炮管相对水平面抬头，负值表示低头。
- 例：抬头 `5.00°` 发送 `+500`，低头 `5.00°` 发送 `-500`。
- 视觉内部仍使用 `pitch_down_rad`（低头为正）。编码 `aim_pitch_cdeg` 前必须取反；从四元数解出内部俯仰后也必须取反。取反之后，线上数值才是上正下负。

V3-lite v1 COMMAND 不包含角速度或角加速度前馈字段。

## 4. SYNC_REQUEST（视觉 → 电控，`0x02`，10 B）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | SOF0 | `0xA5` |
| 1 | 1 | u8 | SOF1 | `0x5A` |
| 2 | 1 | u8 | type | `0x02` |
| 3 | 1 | u8 | sync_id | 同步事务编号，模 `2^8` |
| 4 | 4 | u32 | t1_vision_us | 视觉发送时刻 |
| 8 | 2 | u16 | crc16 | 小端 |

## 5. POSE（电控 → 视觉，`0x81`，24 B）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | SOF0 | `0xA5` |
| 1 | 1 | u8 | SOF1 | `0x5A` |
| 2 | 1 | u8 | type | `0x81` |
| 3 | 1 | u8 | control_mode | `0..4`，见 §5.1 |
| 4 | 1 | u8 | status_flags | 见 §5.2 |
| 5 | 1 | u8 | pose_epoch | 姿态基准代际；0 表示不可用于控制 |
| 6 | 2 | u16 | ack_command_sequence | 最近接受的 COMMAND 序号 |
| 8 | 4 | u32 | sample_time_ec_us | 本姿态采样时刻，电控时钟域 |
| 12 | 2 | i16 | qw_q14 | 四元数 w，Q14 |
| 14 | 2 | i16 | qx_q14 | 四元数 x，Q14 |
| 16 | 2 | i16 | qy_q14 | 四元数 y，Q14 |
| 18 | 2 | i16 | qz_q14 | 四元数 z，Q14 |
| 20 | 2 | u16 | command_age_ms | 最近有效命令年龄；无命令时可为 `0xFFFF` |
| 22 | 2 | u16 | crc16 | 小端 |

### 5.1 control_mode

| 值 | 名称 | 语义 |
|---:|---|---|
| 0 | `MANUAL_IDLE` | 手动或空闲；拨杆不在自动挡，归中或松力矩 |
| 1 | `HOLD` | 保持进入该状态时锁存的惯性角，不追过时目标 |
| 2 | `TRACK` | 正在执行视觉给出的绝对目标角 |
| 3 | `FAULT` | 姿态不可用，例如 IMU 超时或零点丢失 |
| 4 | `SCAN` | 电控正在自动扫描，等待视觉给出新目标 |

其他值非法，接收方必须整帧拒绝。

`SCAN` 是正常自动工作状态，不得在解析阶段归一化成 `FAULT`、`HOLD` 或 `MANUAL_IDLE`。

### 5.2 status_flags

| bit | 名称 | 语义 |
|---:|---|---|
| 0 | `IMU_VALID` | IMU 姿态有效 |
| 1 | `ZERO_READY` | 世界系零位已建立 |
| 2 | `AUTO_ENABLED` | 电控允许自动控制 |
| 3 | `TARGET_ACTIVE` | 电控正在执行有效目标 |
| 4 | `WATCHDOG_HOLD` | 看门狗导致保持 |
| 5 | `MECHANICAL_LIMIT` | 触发机械限位 |
| 6 | `FIRE_OUTPUT` | 当前有开火输出 |
| 7 | `REFERENCE_TIME_FAULT` | 参考时间非法或过期 |

判定电控是否允许自动接管应看 `AUTO_ENABLED`，不能仅用 `control_mode == MANUAL_IDLE`。

### 5.3 四元数

- 顺序：`w, x, y, z`。
- 实际值：`q = q14 / 16384.0`。
- 接收后应检查模长并归一化。
- 可用姿态至少要求：
  - `pose_epoch != 0`
  - `IMU_VALID=1`
  - `ZERO_READY=1`
  - 四元数有限且模长合理

电控四元数表示世界系到云台当前姿态的统一约定；两端必须使用同一 ZYX 欧拉角定义。

## 6. SYNC_RESPONSE（电控 → 视觉，`0x83`，18 B）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---:|---:|---|---|---|
| 0 | 1 | u8 | SOF0 | `0xA5` |
| 1 | 1 | u8 | SOF1 | `0x5A` |
| 2 | 1 | u8 | type | `0x83` |
| 3 | 1 | u8 | sync_id | 原样回显请求编号 |
| 4 | 4 | u32 | t1_vision_us | 原样回显视觉发送时刻 |
| 8 | 4 | u32 | t2_ec_receive_us | 电控收到请求的时刻 |
| 12 | 4 | u32 | t3_ec_send_us | 电控发送响应的时刻 |
| 16 | 2 | u16 | crc16 | 小端 |

视觉在收到响应时记录 `t4_vision_us`，按四时间戳估算：

```text
round_trip = (t4 - t1) - (t3 - t2)
offset_ec_minus_vision = ((t2 - t1) + (t3 - t4)) / 2
ec_time = vision_time + offset_ec_minus_vision
```

所有差值均按 32 位模时钟处理。视觉应使用多次低 RTT 样本建立映射；同步失效或代际变化时，不得使用旧姿态历史发送新命令。

## 7. 握手与正常发送顺序

视觉启动后并行接收 POSE 和建立时钟映射：

1. 持续接收 POSE；同时周期发送 SYNC_REQUEST 并接收 SYNC_RESPONSE。
2. 使用有效的低 RTT 同步样本建立视觉时钟到电控时钟的映射。
3. 对时有效后，接收并保存满足 `pose_epoch != 0`、`IMU_VALID=1`、`ZERO_READY=1` 的 POSE。
4. 对时和有效 POSE 两个条件均满足后，使用最新 POSE 的 `pose_epoch` 发送 COMMAND。
5. 有真实目标时设置 `TARGET_VALID=1 | REFERENCE_TIME_VALID=1`。
6. 无真实目标但链路仍健康时，继续发送 `CONTROL_ENABLE=1`、`TARGET_VALID=0` 的 COMMAND；角度填当前姿态或安全保持角。

不得在尚未收到有效 epoch 或尚未完成对时时发送 `TARGET_VALID=1`。

## 8. 电控控制状态机

电控分别维护两个年龄，二者不得混用：

- 命令年龄：距离最近一次收到合法 COMMAND 的时间。
- 目标年龄：距离最近一次收到 `TARGET_VALID=1` 的时间。

阈值：

- `AIM_COMMAND_FRESH_US = 50 ms`
- `AIM_COMMAND_DISCONNECT_US = 150 ms`
- `AIM_TARGET_LOST_SCAN_US = 500 ms`

| 条件 | 电控行为 | control_mode |
|---|---|---|
| 从未收到 COMMAND，自动挡有效且姿态可用 | 自动扫描 | `SCAN` |
| 命令年龄 ≤50 ms，`TARGET_VALID=1` | 执行目标角 | `TRACK` |
| 命令年龄 ≤50 ms，目标年龄 <500 ms，`TARGET_VALID=0` | 保持当前惯性角 | `HOLD` |
| 命令年龄 ≤50 ms，目标年龄 ≥500 ms，`TARGET_VALID=0` | 自动扫描 | `SCAN` |
| 50 ms < 命令年龄 ≤150 ms | 保持当前惯性角 | `HOLD` |
| 命令年龄 >150 ms | 自动扫描 | `SCAN` |
| 姿态不可用 | 停止自动控制 | `FAULT` |
| 拨杆不在自动挡 | 手动或空闲 | `MANUAL_IDLE` |

状态迁移原则：

- `SCAN` 或 `HOLD` 收到合法 `TARGET_VALID=1` 后立即进入 `TRACK`。
- `TRACK` 撤销 `TARGET_VALID` 后进入 `HOLD`。
- 无目标持续达到 500 ms 后进入 `SCAN`。
- 命令断联超过 150 ms 后进入 `SCAN`。
- 姿态不可用时优先进入 `FAULT`。

视觉看到 `SCAN` 后继续识别并正常接收姿态；找到目标后照常发送 `TARGET_VALID=1`，不得因为 `SCAN` 停止协议通信。

## 9. 开火安全约束

- 只有 `control_mode == TRACK` 才可能允许开火。
- `HOLD`、`SCAN`、`FAULT`、`MANUAL_IDLE` 均禁止开火。
- 还必须同时满足：目标有效、命令已 ACK、epoch 一致、对时有效、姿态有效、无机械限位、无参考时间故障、位置与速度误差满足安全阈值。
- 当前视觉部署配置保持 `fire.enabled: false`；协议中的 `FIRE_REQUEST` 仅保留接口定义，不代表已开放实机开火。

## 10. 接收解析与重同步

推荐接收状态机：

1. 丢弃非 `A5` 前导字节。
2. 要求连续帧头 `A5 5A`。
3. 根据 type 取得固定帧长。
4. 收满后校验 CRC。
5. 成功则发射一帧并保留缓冲区后缀。
6. 未知 type 或 CRC 失败时，仅丢弃当前两字节帧头，再从剩余缓冲区寻找下一个 `A5 5A`。

不得在 CRC 失败时盲目丢弃一个完整候选帧，否则载荷内已有的新帧头可能被一并吞掉。

## 11. Golden 字节

### 11.1 COMMAND

输入：

```text
flags=0x0B
command_sequence=1
pose_epoch=1
reference_time_ec_us=1234567
aim_yaw_cdeg=1000
aim_pitch_cdeg=0
```

期望：

```text
A5 5A 01 0B 01 00 01 00 87 D6 12 00 E8 03 00 00 AB 69
```

### 11.2 SYNC_REQUEST

输入：

```text
sync_id=1
t1_vision_us=1234567
```

期望：

```text
A5 5A 02 01 87 D6 12 00 31 11
```

任何一端无法生成或解析上述字节时，不得继续实机控制联调。

## 12. SCAN 联调验收

电控烧入支持 `SCAN=4` 的固件、拨杆位于自动挡后：

1. 视觉不发 COMMAND 时，仍能持续收到合法 POSE。
2. POSE 中 `control_mode=4`，且 `IMU_VALID=1`、`ZERO_READY=1`。
3. 视觉发送合法 `TARGET_VALID=1` 后，模式立即变为 `TRACK=2`。
4. 视觉保持发包但撤销 `TARGET_VALID` 后，模式先变为 `HOLD=1`。
5. 无目标持续 500 ms 后，模式变为 `SCAN=4`。
6. SCAN 期间重新发送 `TARGET_VALID=1`，模式立即回到 `TRACK=2`。
7. 停止 COMMAND 超过 150 ms，模式回到 `SCAN=4`。
8. SCAN 全程 POSE 不得被视觉丢弃，四元数、epoch、ACK 和状态位应持续更新。

