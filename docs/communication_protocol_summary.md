# Autoaim_workv3 通讯协议总结

本文档基于 `Autoaim_workv3` 源码整理，涵盖以下两套通信协议：
1. **视觉 ↔ 电控（C 板）串口协议**：`gimbal_v3_lite`（配置项 `serial.protocol: absolute_inertial_v3_lite_v1`）
2. **视觉 → 自定义图传客户端广播协议**：`sf2_detections`（UDP JSON）

> 相关源码与原始文档：
> - 线协议编解码：[gimbal_v3_lite_wire.h](../shared/gimbal_protocol/gimbal_v3_lite_wire.h)、[gimbal_v3_lite_wire.c](../shared/gimbal_protocol/gimbal_v3_lite_wire.c)
> - C++ 协议封装：[gimbal_v3_lite.hpp](../protocol/gimbal_v3_lite.hpp)、[gimbal_v3_lite.cpp](../protocol/gimbal_v3_lite.cpp)、[aim_world_types.hpp](../protocol/aim_world_types.hpp)
> - 图传广播文档：[udp_detection_protocol.md](./udp_detection_protocol.md)

---

## 一、云台串口协议：`gimbal_v3_lite`

### 1. 通用帧格式

- **字节序**：全字段小端序（Little-Endian）
- **帧头（SOF）**：固定 2 字节 `0xA5`、`0x5A`
- **消息类型（Type）**：1 字节，决定固定帧长
- **载荷（Payload）**：定长字节，随消息类型变化
- **校验（CRC16）**：2 字节小端序 **CRC16-CCITT-FALSE**
  - 初值：`0xFFFF`，多项式：`0x1021`，无输入/输出反转，无最终异或
  - 校验范围：从 `frame[2]`（Type）到载荷末尾，共 `frame_size - 4` 字节（不包含帧头与 CRC 本身）

| 消息类型 | Type | 传输方向 | 固定帧长 | 说明 |
|---|---|---|---|---|
| `COMMAND` | `0x01` | 视觉 → 电控 | 18 字节 | 下发绝对惯性系瞄准角、开火请求与参考时间 |
| `SYNC_REQUEST` | `0x02` | 视觉 → 电控 | 10 字节 | 视觉发起时钟同步请求（记录 `t1`） |
| `POSE` | `0x81` | 电控 → 视觉 | 24 字节 | 上报云台姿态四元数、状态标志与指令确认号 |
| `SYNC_RESPONSE` | `0x83` | 电控 → 视觉 | 18 字节 | 电控返回时钟同步应答（附带 `t2`、`t3`） |

---

### 2. 各消息帧定义

#### 2.1 `COMMAND`（`0x01`，视觉 → 电控，18 字节）

| 字节偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `0..1` | 2 | `uint8[2]` | SOF | `0xA5, 0x5A` |
| `2` | 1 | `uint8` | `type` | `0x01` |
| `3` | 1 | `uint8` | `flags` | 控制标志位（高 4 位必须为 0） |
| `4..5` | 2 | `uint16` | `command_sequence` | 指令序号（支持 16 位回绕比较：`(int16_t)(cand - prev) > 0`） |
| `6` | 1 | `uint8` | `pose_epoch` | 姿态纪元号，**不能为 0**（否则编码/解码拒绝） |
| `7` | 1 | `uint8` | `reserved` | 保留字节，**必须为 0** |
| `8..11` | 4 | `uint32` | `reference_time_ec_us` | 参考时刻（电控微秒时钟） |
| `12..13` | 2 | `int16` | `aim_yaw_cdeg` | 目标绝对 Yaw，单位 `0.01°`（cdeg），范围 `[-18000, 18000)` |
| `14..15` | 2 | `int16` | `aim_pitch_cdeg` | 目标绝对 Pitch，单位 `0.01°`（cdeg），范围 `[-18000, 18000]` |
| `16..17` | 2 | `uint16` | `crc16` | CRC16-CCITT-FALSE，校验 `frame[2..15]` |

**`flags` 位定义（`GIMBAL_V3_LITE_FLAG_*`）：**

| 掩码 | 名称 | 含义 |
|---|---|---|
| `0x01` | `CONTROL_ENABLE` | 允许视觉接管/控制云台 |
| `0x02` | `TARGET_VALID` | 当前瞄准目标有效 |
| `0x04` | `FIRE_REQUEST` | 请求发射弹丸 |
| `0x08` | `REFERENCE_TIME_VALID` | `reference_time_ec_us` 有效 |

**合法性与符号约定：**
- `FIRE_REQUEST` 置位时，必须同时置位 `CONTROL_ENABLE | TARGET_VALID`。
- `TARGET_VALID` 置位时，必须同时置位 `REFERENCE_TIME_VALID`。
- C++ 内部 `AbsoluteAimCommand::pitch_down_rad` 为**向下为正**；编码至线协议 `aim_pitch_cdeg` 时**取反**（向上为正）。

---

#### 2.2 `POSE`（`0x81`，电控 → 视觉，24 字节）

| 字节偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `0..1` | 2 | `uint8[2]` | SOF | `0xA5, 0x5A` |
| `2` | 1 | `uint8` | `type` | `0x81` |
| `3` | 1 | `uint8` | `control_mode` | 云台当前控制模式（`0..4`） |
| `4` | 1 | `uint8` | `status_flags` | 电控状态标志位 |
| `5` | 1 | `uint8` | `pose_epoch` | 当前姿态纪元号 |
| `6..7` | 2 | `uint16` | `ack_command_sequence` | 电控已确认的最新 `command_sequence` |
| `8..11` | 4 | `uint32` | `sample_time_ec_us` | IMU 采样时刻（电控微秒时钟） |
| `12..13` | 2 | `int16` | `qw_q14` | 四元数 `w`（Q14 定点数，实际值 = `raw / 16384.0`） |
| `14..15` | 2 | `int16` | `qx_q14` | 四元数 `x`（Q14 定点数，实际值 = `raw / 16384.0`） |
| `16..17` | 2 | `int16` | `qy_q14` | 四元数 `y`（Q14 定点数，实际值 = `raw / 16384.0`） |
| `18..19` | 2 | `int16` | `qz_q14` | 四元数 `z`（Q14 定点数，实际值 = `raw / 16384.0`） |
| `20..21` | 2 | `uint16` | `command_age_ms` | 电控侧当前指令龄（ms，`0xFFFF` 表示无有效指令） |
| `22..23` | 2 | `uint16` | `crc16` | CRC16-CCITT-FALSE，校验 `frame[2..21]` |

**`control_mode` 枚举：**
- `0`：`MANUAL_IDLE`（手动空闲）
- `1`：`HOLD`（保持当前角）
- `2`：`TRACK`（视觉跟踪）
- `3`：`FAULT`（故障）
- `4`：`SCAN`（扫描）

**`status_flags` 位定义（`GIMBAL_V3_LITE_STATUS_*`）：**

| 掩码 | 名称 | 含义 |
|---|---|---|
| `0x01` | `IMU_VALID` | IMU 数据有效 |
| `0x02` | `ZERO_READY` | 零点/初始化就绪 |
| `0x04` | `AUTO_ENABLED` | 自瞄使能 |
| `0x08` | `TARGET_ACTIVE` | 电控侧当前处于有效目标跟踪状态 |
| `0x10` | `WATCHDOG_HOLD` | 看门狗超时触发保持 |
| `0x20` | `MECHANICAL_LIMIT` | 触及机械限位 |
| `0x40` | `FIRE_OUTPUT` | 正在输出发射指令 |
| `0x80` | `REFERENCE_TIME_FAULT` | 参考时间超窗故障 |

**解码校验：**
- `attitude_valid` 成立条件：`IMU_VALID` 与 `ZERO_READY` 均置位，且 `pose_epoch != 0`。
- 四元数原始模长必须位于 `[0.98, 1.02]` 区间内，否则整帧视为非法并丢弃；通过后归一化使用。

---

#### 2.3 时钟同步帧

采用类 NTP 4 时间戳对时，用于将视觉侧 `steady_clock` 与电控微秒时钟对齐：

- **`SYNC_REQUEST`（`0x02`，视觉 → 电控，10 字节）**

| 字节偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `0..1` | 2 | `uint8[2]` | SOF | `0xA5, 0x5A` |
| `2` | 1 | `uint8` | `type` | `0x02` |
| `3` | 1 | `uint8` | `sync_id` | 对时请求 ID |
| `4..7` | 4 | `uint32` | `t1_vision_us` | 视觉发送时刻（微秒） |
| `8..9` | 2 | `uint16` | `crc16` | CRC16-CCITT-FALSE，校验 `frame[2..7]` |

- **`SYNC_RESPONSE`（`0x83`，电控 → 视觉，18 字节）**

| 字节偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `0..1` | 2 | `uint8[2]` | SOF | `0xA5, 0x5A` |
| `2` | 1 | `uint8` | `type` | `0x83` |
| `3` | 1 | `uint8` | `sync_id` | 对应请求 ID |
| `4..7` | 4 | `uint32` | `t1_vision_us` | 回传视觉发送时刻 |
| `8..11` | 4 | `uint32` | `t2_ec_receive_us` | 电控收到请求时刻（电控时钟微秒） |
| `12..15` | 4 | `uint32` | `t3_ec_send_us` | 电控发出应答时刻（电控时钟微秒） |
| `16..17` | 2 | `uint16` | `crc16` | CRC16-CCITT-FALSE，校验 `frame[2..15]` |

---

## 二、自定义图传 UDP 广播协议：`sf2_detections`

- **传输层**：UDP 广播（默认 `255.255.255.255:12000`）或单播，每处理一帧发送一包完整 JSON 文本（无目标时发送空数组 `detections: []`）。
- **核心顶层字段**：
  - `type`：固定 `"sf2_detections"`，`ver`：版本号 `1`
  - `frame_id`：单调递增帧号（客户端可据此丢弃乱序旧包）
  - `ts_us`：视觉端 steady clock 时间戳（微秒）
  - `width` / `height`：像素坐标对应的图像分辨率
  - `enemy_color`：当前敌方颜色过滤配置（`"blue"` / `"red"`）
  - `status`：视觉状态（`TRACKING` / `HOLD` / `NO_POSE` / `NO_POSE_HOLD` / `NO_TARGET`）
  - `fps`：视觉处理帧率
- **目标数组 `detections[]` 字段**：
  - `bbox`：`[x, y, w, h]`（整数像素，左上角原点）
  - `corners`：`[[x0,y0], [x1,y1], [x2,y2], [x3,y3]]`（左上→右上→右下→左下浮点像素，未解出时缺省）
  - `color_id`：`0`=blue、`1`=red、`2`=extinguish、`3`=purple
  - `num_id`：`0`=sentry、`1`=one(英雄)、`2..5`=two..five(步兵)、`6`=outpost、`7`=base、`8`=not_armor
  - `label`：可读标签 `"<color>:<num>"`
  - `conf` / `quad_conf`：检测框置信度 / 角点置信度
