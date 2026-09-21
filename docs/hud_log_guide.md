# 窗口参数日志清单（排查采集用）

用法：按"三、采集场景"操作，每个场景用手机拍下整个窗口（或抄录 HUD 数值），
交给分析对照下表。不用抄全部——按场景标注的观察项来。

## 一、启动日志（终端开头必须确认）

| 行 | 正常 | 异常含义 |
|---|---|---|
| `[uart] opened /dev/ttyTHS1 @ 115200` | 出现 | 没出现 = 串口没通，后面全部白测 |
| `[detector] loaded ... backend=tensorrt` | tensorrt | onnx/opencv = 引擎没加载，FPS 会掉 |
| `[camera] Daheng camera opened` | 出现 | 相机问题 |
| `[uart] simulated feedback enabled` | 不该出现 | 出现 = 配置开了模拟反馈，姿态是假的 |

## 二、HUD 各行含义（从上到下 13 行）

### 第 1 行 `fps= det= targets=`
- `det`：本帧检测到的装甲板数。对不准目标时 det=0 → 检测/颜色/曝光问题，与瞄准无关
- `targets`：跟踪器里的目标数

### 第 2 行 `tracker= aim_valid= status=`
- `tracker`：`detecting`(确认中) → `tracking`(锁定) → `temp_lost` → `lost`
- `status`：`TRACKING`=在发瞄准指令；`NO_TARGET`=没在发；`HOLD`=丢帧保持
- "锁不上"看这行：一直 detecting = 确认失败；反复 tracking↔lost = EKF/关联问题

### 第 3 行 `aim= id= cmd= delta= reason=`
- `aim`：`current`=本帧实时解算；`reuse_last`=重放旧指令(超过 0.18s 会断)；`none`=没在瞄
- `delta`：红框(EKF)离装甲板中心的像素距离
  - 静止时应 <10
  - **云台转动时持续拉大 = EKF 跑飞（自运动补偿没起作用或方向反了）**
- `reason`：`ready`=正常；`jump_gate`/`detection_delta_gate`=选点被拒；`no_gimbal_pose`=没姿态

### 第 4 行 `preview= source= dt= delta= age=`
- 预览选点状态，异常时才需要抄

### 第 5 行 `yaw= pitch= dist=` ——下发的相对指令（核心）
- 正常规律：**装甲板在画面哪边，指令就往哪边给值；装甲板居中时 ≈0**
  - 目标在左 → yaw>0；在右 → yaw<0；在上 → pitch<0（负=抬头）
- 指令冻结不变（画面在动）= 重大异常（重放旧指令/追幽灵）
- 方向反了 = 符号问题（tx_invert_yaw / rx_invert_yaw）

### 第 6 行 `pnp= valid= err= bbox=`
- `err`：PnP 重投影误差，>1 = 画质/角点有问题
- `bbox=1`：用了 bbox 兜底（角点质量差）

### 第 7 行 `pose= age= q= tx=`
- `age`：姿态年龄 ms，**>50ms = EC 回包慢/断续**；`pose=offline` = 姿态断了
- `tx=1`：本帧有目标

### 第 8 行 `pose_yaw= pose_pitch=` ——云台编码器姿态（核心）
- 云台实际角。手拨云台时必须跟着变、方向和实际一致

### 第 9 行 `uart open= tx_ok= drop=`
- `open=1` 必须；`drop/short` 增长 = 串口质量差

### 第 10 行 `legacy_fresh= echo_fresh= pose_fresh= mode=`
- 三个 fresh 都应 =1；`mode` = 电控报的模式

### 第 11 行 `fb_yaw= fb_pitch= fb_rate=( , )`
- `fb_rate`：云台角速度。**cmd≈0 时 fb_rate 还很大 = 云台自己在转（电控侧巡逻/漂移）**

### 第 12 行 `fire_reason= stable= err=`
- `err` = 剩余相对修正量（线上指令幅度），对准并稳定时应≈0
- `fire_reason` 取值：`ready`（开火）/ `stable_frames`（稳定计数中）/
  `cmd_active`（修正指令仍大于 `on_target_max_cmd_deg`，默认 1°——拉入未完成或被软限位顶住）/
  `gimbal_moving`（云台角速度超过 `max_gimbal_rate_dps`，默认 10°/s）/
  `feedback_stale` / `cmd_jump` / `pnp_missing` / `pnp_bad` / `aim_tracker_mismatch` /
  `aim_not_current` / `aim_invalid` / `no_target` / `tracker_not_tracking` / `hold` / `disabled`
- 2026-09-12 起：原 `gimbal_error` 判据（相对指令减绝对编码反馈）已废弃，
  该比较基准不匹配，真机上永远超差；现判据为「剩余指令小 + 云台静止」

### 第 13 行 `top_det= conf= quad=`
- 检测类别颜色（如 blue:four）；`conf` = 检测置信度，`quad` = 角点回归置信度
- conf 长期低于 0.5 或 quad 低于 0.3 → 检测/角点不可靠，优先查曝光与对焦

## 三、采集场景（每个拍一张窗口 + 注明场景）

1. **静止锁定**：云台扶稳、装甲板放画面中心附近
   → 看 `delta`、`yaw/pitch` 是否 ≈0、`tracker` 能否进 tracking
2. **目标偏一边**：装甲板放画面左侧约 1/4 处，云台先别动
   → 看 `yaw` 是否为正、数值和偏移量是否成比例
3. **自由追踪（复现"飘"）**：正常跑，让它飘 10 秒，中间每隔 2 秒拍一张
   → 看 `pose_yaw` 走向、`delta` 是否拉大、`aim` 是否变成 reuse_last
4. **手拨测试（关键，判别自运动补偿方向）**：EC 手动/断电状态下用手把云台向左拨约 10° 再回正
   - `pose_yaw` 变化方向和幅度：向左拨应单向变化约 10°；方向反了/幅度差很多
     → **自运动补偿方向错了，是"更难锁"的原因，需要翻 rx_invert_yaw**
   - 拨的过程中红框是否贴着装甲板：贴 = 补偿对；越拨越远 = 补偿反了

## 四、快速判读表

| 症状 | 看哪里 |
|---|---|
| det=0 | 检测层：enemy_color、曝光、引擎加载日志 |
| tracker 一直 detecting | 确认计数 / EKF 初始化 |
| delta 随云台转动拉大 | EKF 自运动补偿失效或反向（场景 4） |
| yaw 冻结不随画面变 | aim=reuse_last / 追幽灵 |
| yaw 方向与装甲板位置反 | 符号问题（tx/rx invert） |
| cmd≈0 但 fb_rate 大 | 电控自己在转（巡逻/漂移） |
| pose age >50ms | EC 回包慢，Δψ 补偿质量差 |
