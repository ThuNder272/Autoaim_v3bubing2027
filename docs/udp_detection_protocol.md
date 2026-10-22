# 自瞄检测结果 UDP 广播协议（自定义图传 UI 用）

视觉端每帧把**装甲板检测结果**（框 + 机器人编号）用 UDP JSON 发一份出来，
供自定义客户端在图传画面上叠加显示（血量由客户端自行查裁判系统数据叠加）。

- 传输：UDP，目标端口 `12000`（可在配置里改）
- 默认目的地址 `255.255.255.255`（同网段广播）；也可在配置里改成客户端单播 IP
- 频率：每处理一帧发一包（车上约 90–120 Hz），**没有目标时也发空列表**，客户端据此清掉旧框
- 每包就是一个完整的 JSON 文本，无分片；单包通常 < 1.5 KB

## 1. 开关配置（视觉端）

config yaml 里加：

```yaml
udp_broadcast:
  enabled: true          # 开关；不写这段 = 不广播
  ip: "255.255.255.255"  # 广播地址或客户端单播 IP
  port: 12000
  max_targets: 12        # 单包最多带几个目标
```

`live_mer139_v3.yaml`、`sentry_mer139.yaml` 已默认开启。

## 2. JSON 字段

```json
{
  "type": "sf2_detections",
  "ver": 1,
  "frame_id": 1234,
  "ts_us": 1091057104,
  "width": 1440,
  "height": 1080,
  "enemy_color": "blue",
  "status": "NO_POSE",
  "fps": 0.0,
  "detections": [
    {
      "bbox": [688, 611, 107, 48],
      "corners": [[690.232, 611.672], [793.424, 610.849], [793.547, 656.548], [690.047, 658.451]],
      "color_id": 0,
      "num_id": 3,
      "label": "blue:three",
      "conf": 0.890,
      "quad_conf": 0.890
    }
  ]
}
```

| 字段 | 说明 |
|---|---|
| `frame_id` | 帧号，单调递增；客户端可用它丢弃乱序旧包 |
| `ts_us` | 该帧时间戳（微秒，视觉端 steady clock） |
| `width` / `height` | 坐标所在的图像分辨率（像素坐标以此为准） |
| `enemy_color` | 本局设定的敌方颜色（检测器只输出敌方装甲板） |
| `status` | 视觉状态机：`TRACKING` / `HOLD` / `NO_POSE` / `NO_POSE_HOLD` / `NO_TARGET` |
| `fps` | 视觉端处理帧率 |
| `detections[].bbox` | `[x, y, w, h]`，整数像素，左上角为原点 |
| `detections[].corners` | 灯条四边形四角（浮点像素，顺序左上→右上→右下→左下）；检测器没解出角点时该字段缺失 |
| `detections[].color_id` / `num_id` | 类别，见下表 |
| `detections[].label` | 可读标签 `"<color>:<num>"` |
| `detections[].conf` / `quad_conf` | 检测框置信度 / 角点置信度 |

## 3. 类别表（机器人在不在这就看这个）

模型共 36 类 = 4 色 × 9 编号，`class_id = color_id * 9 + num_id`：

| color_id | 颜色 | num_id | 编号含义 |
|---|---|---|---|
| 0 | blue | 0 | 哨兵 sentry |
| 1 | red | 1 | 1 号（英雄） |
| 2 | extinguish（熄灭） | 2–5 | 2/3/4/5 号步兵 |
| 3 | purple | 6 | 前哨站 outpost |
| — | — | 7 | 基地 base |
| — | — | 8 | 非装甲板 not_armor |

客户端拿 `num_id` 映射机器人 ID → 查裁判系统对应机器人实时血量 → 画到框上即可。
注意**当前检测链路按 `enemy_color` 过滤，只广播敌方颜色的装甲板**（自瞄看到什么就发什么）。

## 4. 客户端注意事项

- UDP 不保证送达，偶发丢包正常：按 `frame_id` 丢弃比已显示帧更旧的包即可
- 坐标是**相机图像像素系**（`width × height` 字段标明当前分辨率）。图传画面分辨率不同时，
  客户端按 `目标图传宽 / width` 等比缩放后再画
- 视觉端 socket 非阻塞、发送失败只告警一次：客户端不在也不会影响自瞄
- 接收示例见同目录 `receive_demo.py`：`python receive_demo.py --port 12000`
