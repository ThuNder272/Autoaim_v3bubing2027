# 自瞄目标运动状态、检测预测方法与应对策略

## 1. 文档目的

本文用于系统说明当前仓库的自瞄技术实现，重点覆盖以下三部分：

- 打击目标在比赛中常见的运动状态。
- 当前项目已经实现的检测、解算、跟踪、预测、选板、开火链路。
- 当前项目针对不同运动状态的具体应对策略，尤其包含反陀螺相关逻辑。

本文只描述当前仓库已经实现的方案，不把其他队伍常见但本仓库未落地的做法写成现状。

## 2. 当前系统总链路

当前项目的主链路可以概括为：

`相机/视频 -> YOLO 检测 -> 装甲板角点/框重建 -> PnP 解算 -> EKF 跟踪与预测 -> 反陀螺/选板 -> 弹道解算 -> 指令门控 -> 串口下发`

具体模块对应关系如下：

- 图像输入：`io/daheng_camera.cpp` 或 OpenCV 视频输入。
- 检测器：`vision/yolo_detector.cpp`
- 检测结果适配：`tracking/auto_aim_bridge.cpp::adapt_detections`
- 装甲板数据结构：`tasks/auto_aim/armor.*`
- 位姿解算：`tasks/auto_aim/solver.*`
- 目标状态估计：`tasks/auto_aim/target.*`
- 跟踪器状态机：`tasks/auto_aim/tracker.*`
- 瞄准与反陀螺：`tasks/auto_aim/aimer.*`
- 预瞄、选板、防跳变、命令复用：`tracking/auto_aim_bridge.*`
- 开火门控：`tracking/fire_controller.*`
- 电控下发协议：`protocol/armor_packet.*`

运行时主循环位于 `app/runtime.cpp`。该循环在每帧内完成：

1. 读取图像与时间戳。
2. 从串口历史中查找与该图像时刻对齐的云台姿态。
3. 调用检测器得到装甲板候选。
4. 交给 `AutoAimBridge` 完成跟踪、预测、选板和命令构造。
5. 交给 `FireController` 做最终开火门控。
6. 下发 `AimPacketCommand`，并把关键调试信息写入 `FrameTrace`。

## 3. 坐标、状态量与核心数据接口

### 3.1 发送给下位机的控制量

当前协议中的核心控制量定义在 `protocol/armor_packet.hpp`：

- `yaw_deg`：最终期望云台偏航角，单位为度。
- `pitch_deg`：最终期望云台俯仰角，单位为度。
- `armor_x / armor_y`：当前选定瞄准装甲板在图像中的中心坐标。
- `has_target`：当前是否存在可用目标。
- `fire`：当前帧是否允许开火。

### 3.2 检测结果接口

`vision::Detection2D` 包含：

- `bbox`
- `corners[4]`
- `has_corners`
- `confidence`
- `quad_confidence`
- `color_id`
- `num_id`
- `label`

当前项目的检测器既能输出普通框，也能输出四角点。后续 PnP 优先使用角点；若角点不可用，则退化为 bbox 近似四边形。

### 3.3 目标 EKF 状态定义

`tasks/auto_aim/target.cpp` 中目标状态为 11 维：

```text
x = [xc, vx, yc, vy, zc, vz, a, w, r, l, h]^T
```

物理意义如下：

- `xc, yc, zc`：整车旋转中心在世界坐标系中的位置。
- `vx, vy, vz`：旋转中心线速度。
- `a`：参考装甲板角位置。
- `w`：目标绕旋转中心的角速度。
- `r`：主半径，表示装甲板中心相对旋转中心的半径。
- `l`：长短半径差，四块板目标在某些板位使用 `r + l`。
- `h`：高低差，四块板目标在某些板位使用 `zc + h`。

该状态设计可以同时覆盖：

- 普通 4 板步兵/英雄目标。
- 2 板平衡目标。
- 3 板前哨站/基地目标。

### 3.4 观测量定义

EKF 的观测量是 4 维：

```text
z = [yaw, pitch, distance, angle]^T
```

其中：

- `yaw, pitch, distance` 来自装甲板中心三维位置 `xyz_in_world` 转球坐标。
- `angle` 来自装甲板在世界坐标系下的偏航角 `ypr_in_world[0]`。

`tools/math_tools.cpp` 中使用的球坐标变换为：

```text
yaw = atan2(y, x)
pitch = atan2(z, sqrt(x^2 + y^2))
distance = sqrt(x^2 + y^2 + z^2)
```

## 4. 打击目标常见运动状态与项目应对方式

本节先从战术目标运动形态出发，再说明当前项目如何识别和处理。

### 4.1 低速平移或轻微机动

典型表现：

- 目标整体位移连续，装甲板切换较少。
- 角速度较低，单块装甲板长时间可见。
- 目标像面中心变化平滑，PnP 抖动较小。

当前项目的主要应对方式：

- `Tracker` 使用 `lost -> detecting -> tracking -> temp_lost` 状态机，避免一两帧误检立刻建轨。
- `Target` 中的位置、速度、角度、角速度采用常速度模型预测。
- `Aimer::rank_armor_ids` 在 `target.jumped == false` 时只返回当前装甲板 `id=0`，不启用反陀螺逻辑。
- `AutoAimBridge` 会优先选择与当前观测、上一次控制命令、preview 一致的板，保证输出平滑。

在这种工况下，系统更多依赖普通跟踪和弹道补偿，而不是复杂换板策略。

### 4.2 快速横移、斜切、冲刺

典型表现：

- 世界坐标系下目标中心位置变化快。
- 画面中装甲板中心移动速度高。
- 目标姿态变化未必大，但图像平面位移可能很大。

当前应对方式：

- EKF 中 `xc/yc/zc` 带速度项，因此能对短期快速平移做外推。
- `Aimer` 在瞄准前先根据 `timestamp` 与当前时刻的延迟做一次前向预测，然后再迭代加入飞行时间补偿。
- 高速与低速使用不同的发弹延迟补偿：
  - `high_speed_delay_time`
  - `low_speed_delay_time`
  - 通过 `decision_speed` 判断切换
- `AutoAimBridge` 使用自适应检测门限 `adaptive_detection_gate_px()`，按目标尺寸缩放允许的预测-观测偏差，近目标门限更大、远目标门限更小。

这意味着当前系统并不是“拿当前测量直接打”，而是：

1. 先用 EKF 预测目标未来状态。
2. 再结合子弹飞行时间做二次迭代预测。
3. 最后再用当前观测去约束预测结果，防止预测飘走。

### 4.3 短时遮挡、闪烁丢失、检测断续

典型表现：

- 目标短时间被队友、障碍物、枪口火焰、曝光变化遮挡。
- 某些帧没有检测结果，但目标并未真正消失。

当前应对方式：

- `Tracker` 的 `temp_lost` 状态允许短时无观测继续保留目标。
- `max_temp_lost_count` 控制普通目标允许连续丢失的帧数。
- `outpost_max_temp_lost_count` 对前哨站给更大容忍度。
- `AutoAimBridge` 提供两层复用：
  - `aim_reuse_timeout_s` 内允许复用上次 aim 命令。
  - `preview_reuse_timeout_s` 内允许复用上次 preview 结果。
- preview 还支持平滑：
  - 当本帧 preview 和上一帧差距过大，但当前又没有可靠 aim 目标时，使用 `blend_polygon()` 做平滑过渡。

这部分策略的核心思想是“短时观测缺失不立即放弃控制”，但同时设置了严格的超时和跳变门限，避免长时间盲射。

### 4.4 装甲板切换

典型表现：

- 目标仍然是同一台车，但当前可见装甲板从 A 切换到 B。
- 常出现在目标绕竖直轴转动、斜向经过云台视场边缘、或图像框质量剧烈变化时。

当前应对方式分两层：

1. `Target::update()` 中的板位确认防抖。
2. `AutoAimBridge` 中的命令级切板防抖。

第一层中，`Target::preview_match()` 会为每个候选板计算：

- `best_score`：观测板角度与预测板角度之间的误差。
- `best_distance_error`：观测距离与预测距离误差。

若最优板不是上一次板位，但上一次板位仍然“差得不多”，则：

- 使用 `target_switch_hold_margin_rad`
- 使用 `target_switch_confirm_frames`

在多帧连续确认之前，仍保持原板位。

第二层中，`AutoAimBridge` 又会根据：

- preview 是否支持新板
- tracker 是否已经切换
- 与上一帧 aim 中心的差值是否过大
- 是否处于 `aim_command_switch_cooldown_ms`

决定是否真的允许控制命令切换到新板。

因此当前项目并不是“跟踪器一换板，控制立刻换板”，而是采用“观测层防抖 + 控制层防抖”的双重约束。

### 4.5 小陀螺

典型表现：

- 目标绕自身中心持续旋转。
- 单块装甲板在视场中出现和消失非常频繁。
- 如果仍然只追最近或最正中的板，会在多个板之间来回抖动。

当前项目对小陀螺的处理在 `Aimer::rank_armor_ids()` 中实现。

触发机制：

- 角速度取 `abs(target.ekf_x()[7])`
- `spin_enter_speed` 为进入阈值
- `spin_exit_speed` 为退出阈值
- 使用迟滞避免边界抖动

默认配置中：

- `spin_enter_speed = 2.0 rad/s`
- `spin_exit_speed = 1.5 rad/s`

进入 spin 模式后，不再单纯选择“当前最正”的板，而是引入“来向板”和“离向板”判据：

- `comming_angle_deg`
- `leaving_angle_deg`

逻辑本质如下：

1. 先计算整车旋转中心在世界坐标系中的 yaw：`center_yaw = atan2(yc, xc)`。
2. 再计算每块装甲板相对于整车中心连线的角差 `delta_angle`。
3. 只保留满足进入射击扇区的板。
4. 按角速度方向判断该板是“正在进入可打区域”还是“正在离开可打区域”。

这样做的原因是：

- 在陀螺工况下，刚进入可打区域的板具有更长的可见时间窗口。
- 已经离开窗口边缘的板即便当前误差更小，也更容易在飞行时间内脱离最佳命中区。

这是当前项目反陀螺策略的核心。

### 4.6 前哨站高速旋转

前哨站属于特殊旋转目标，当前项目对它有三类特判：

1. `Tracker::set_target()` 中初始化为 3 板目标。
   - `armor_num = 3`
   - `radius = 0.2765`
2. `Target::predict()` 中当目标已收敛且前哨站角速度绝对值大于 2 时，直接钳制为 `±2.51 rad/s`。
3. `Aimer::rank_armor_ids()` 中前哨站始终走 spin 逻辑，不依赖普通步兵的进入/退出阈值。

前哨站使用更宽的来向角：

- `coming_angle = 70 deg`
- `leaving_angle = 30 deg`

同时在 `Tracker` 中：

- `outpost_max_temp_lost_count` 更大
- 收敛要求更严格，普通目标 `update_count_ > 3` 即可认为收敛，前哨站要求 `update_count_ > 10`

其根本原因是前哨站的旋转结构稳定、角速度高、装甲板数少，必须更依赖稳定的模型和更长的观测窗口，不能像普通步兵那样激进切换。

### 4.7 平衡步兵与基地特例

平衡目标和基地在当前项目中都不是完全按普通四块板处理。

平衡目标：

- 由大装甲板 `three/four/five` 判定。
- 初始化时按 2 板目标建模。
- `Solver::update_pose_from_rt()` 中不做 `yaw` 优化。

原因是当前 `yaw` 优化使用的装甲板姿态假设不适用于平衡结构，强行优化反而可能引入系统误差。

基地：

- 初始化时按 3 板目标处理。
- 半径设为 `0.3205`

这些特例说明当前系统并不是“所有目标统一一套模型”，而是按兵种/结构类型选择不同的目标拓扑假设。

### 4.8 长时间间隔、大延迟、相机掉帧

典型表现：

- 图像时间戳相邻帧差突然变大。
- 相机卡顿、USB 抖动、推理阻塞、录像回放异常。

当前应对方式：

- `Tracker::track()` 中如果 `dt > 0.1 s` 且当前不处于 `lost`，直接把状态打回 `lost`。
- `Runtime` 在读取姿态时使用 `pose_time_offset_ms` 和姿态历史进行时间对齐，尽量减小图像与云台姿态的时序误差。

这类保护的目标是“宁可重新建轨，也不要拿过期状态继续外推”。

## 5. 检测方法详解

### 5.1 后端选择与回退机制

检测器支持三种后端：

- OpenCV ONNX
- OpenVINO IR
- TensorRT engine

优先级由 `detector.backend` 决定。当前默认配置是：

```yaml
detector:
  backend: "tensorrt"
```

实际行为不是“只要配置了 TensorRT 就强制使用”，而是：

1. 先检查 `engine_path` 是否存在。
2. 再运行 `sf2_trt_probe` 对 engine 做预探测。
3. 若探测失败、加载失败、推理时抛异常，则自动退回 `model_path`。

这样可以避免 `.engine` 损坏或 TensorRT 运行时异常导致整个主程序崩溃。

### 5.2 输入预处理

`YoloDetector::prepare_input()` 的处理步骤如下：

1. 如果 `use_roi = true`，先裁剪 ROI。
2. 计算缩放比例 `scale = min(input_size / h, input_size / w)`。
3. 对 OpenVINO IR：
   - 左上角对齐贴到黑底方图中。
4. 对 ONNX/TensorRT：
   - 使用值为 `114` 的灰底做 letterbox padding。
   - 记录 `pad_x` 和 `pad_y` 用于反算回原图坐标。
5. 最终统一做 `blobFromImage(..., 1/255, swapRB=true)`。

当前默认配置：

- `input_size = 640`
- `use_roi = false`

### 5.3 ONNX / TensorRT 输出解析

在当前 RM4Point 检测模型路径下，输出包含：

- `bbox center x/y`
- `bbox width/height`
- 四个角点
- 类别信息

当 `output.cols >= 14` 且类别数为 36 时，按 4 种颜色 × 9 种号码解析：

- 颜色：`blue/red/extinguish/purple`
- 号码：`sentry/one/two/three/four/five/outpost/base/not_armor`

对颜色和号码的解码规则：

- `color_id = class_id / 9`
- `num_id = class_id % 9`

之后立即做敌方颜色过滤：

- 若 `enemy_color = blue`，只保留 `color_id == 0`
- 若 `enemy_color = red`，只保留 `color_id == 1`

四角点会在 `reorder_rm4pt_corners()` 中重排，确保后续装甲板构造顺序一致。

### 5.4 OpenVINO IR 输出解析

IR 路径同样支持四角点输出，但字段排列不同，因此单独走 `parse_ir()`。

它的特点是：

- 先对置信度做 `sigmoid`
- 颜色分类与号码分类分开取最大值
- 再通过角点最小/最大坐标恢复包围框
- 之后统一做 NMS

### 5.5 NMS 和最终筛选

所有后端最终都会执行：

- `score_threshold`
- `nms_threshold`
- `min_confidence`

当前默认配置为：

```yaml
score_threshold: 0.25
nms_threshold: 0.45
min_confidence: 0.50
```

即：

- 低于 `score_threshold` 的候选先被丢掉。
- 通过 NMS 去重。
- 最终保留结果还要满足 `min_confidence`。

### 5.6 从 Detection2D 到 Armor

`AutoAimBridge::adapt_detections()` 负责把检测器结果转成 `auto_aim::Armor`。

核心逻辑：

- `num_id` 先映射成 `ArmorName`
- 再根据 `num_id` 和 `name` 判断 `ArmorType`
- 再给出优先级 `ArmorPriority`

优先级当前实现中：

- `one ~ five`：第一优先级
- `sentry / outpost`：第二优先级
- `base`：低优先级

角点来源有两种：

1. 检测器真实四角点。
2. `bbox_to_quad()` 生成的近似矩形角点。

若使用 bbox fallback，会把：

- `armor.pnp_used_bbox_fallback = true`

写入调试数据。

## 6. 位姿解算方法详解

### 6.1 装甲板三维模板

当前项目使用固定物理尺寸：

- 灯条长度：`56 mm`
- 大装甲板宽：`230 mm`
- 小装甲板宽：`135 mm`

对应三维模板在 `Solver` 中分别为：

- `BIG_ARMOR_POINTS`
- `SMALL_ARMOR_POINTS`

### 6.2 PnP 求解流程

`Solver::solve_pose()` 的流程是：

1. 先调用 `cv::solvePnPGeneric(..., SOLVEPNP_IPPE)` 求多个候选解。
2. 优先保留 `z > 0` 的正深度解。
3. 按重投影误差选最优解。
4. 若 generic 失败，再退回单次 `cv::solvePnP(..., SOLVEPNP_IPPE)`。
5. 在最佳解基础上再跑一次 `SOLVEPNP_ITERATIVE` 做 refinement。
6. 若 refinement 误差更低且深度为正，则替换原解。

这是一个“平面目标专用初始化 + 迭代优化精修”的两段式流程。

### 6.3 PnP 有效性判据

每个装甲板都会记录：

- `pnp_reprojection_error`
- `pnp_valid`

若重投影误差大于 `pnp.max_pnp_error`，则直接视为无效。

当前默认配置：

```yaml
pnp:
  max_pnp_error: 5.0
```

而开火门控会再使用更严格的阈值：

```yaml
fire:
  max_pnp_error: 1.0
```

也就是说：

- 跟踪阶段容忍更大的 PnP 误差，以维持轨迹连续性。
- 开火阶段只接受更高质量的观测。

### 6.4 坐标系变换

求解出的 `tvec` 先在相机系中表示装甲板位置，然后经过：

```text
camera -> gimbal -> world
```

完成三维坐标变换。

关键外参包括：

- `R_camera2gimbal`
- `t_camera2gimbal`
- `R_gimbal2imubody`
- 以及运行时从电控反馈得到的 `R_gimbal2world`

最终 `Armor` 中会保存：

- `xyz_in_gimbal`
- `xyz_in_world`
- `ypr_in_gimbal`
- `ypr_in_world`
- `ypd_in_world`

### 6.5 yaw 优化

对非平衡目标，`Solver::optimize_yaw()` 会做一个额外搜索：

- 以当前云台 yaw 为中心
- 在 `140 deg` 范围内逐度搜索
- 通过重投影误差挑选更合理的装甲板 yaw

其目的不是重新解 `xyz`，而是修正“平面 PnP 在法向方向上容易出现的姿态歧义”。

当前代码中特别规定：

- 平衡目标不做这一步。

原因是平衡目标的几何假设与普通立式装甲板不同。

## 7. 跟踪与预测方法详解

### 7.1 不同目标的初始化模型

`Tracker::set_target()` 会先对候选装甲板尝试 PnP，成功后按目标类型选择不同初始化参数：

普通四块板目标：

- `armor_num = 4`
- `radius = 0.2`

平衡目标：

- `armor_num = 2`
- `radius = 0.2`

前哨站：

- `armor_num = 3`
- `radius = 0.2765`

基地：

- `armor_num = 3`
- `radius = 0.3205`

协方差初值 `P0_dig` 也会按目标类型区分。

### 7.2 状态转移模型

预测模型采用常速度结构：

```text
xc(k+1) = xc + vx * dt
vx(k+1) = vx
yc(k+1) = yc + vy * dt
vy(k+1) = vy
zc(k+1) = zc + vz * dt
vz(k+1) = vz
a(k+1)  = a + w * dt
w(k+1)  = w
r, l, h 保持不变
```

其中角度 `a` 每次都会经过 `limit_rad()` 归一化到 `(-pi, pi]`。

### 7.3 过程噪声

`Target::predict()` 使用 Piecewise White Noise Model 构造 `Q`。

普通目标：

- 平移加速度方差 `v1 = 100`
- 角加速度方差 `v2 = 400`

前哨站：

- 平移加速度方差 `v1 = 10`
- 角加速度方差 `v2 = 0.1`

这反映了当前代码的建模假设：

- 普通车的平移和角速度变化更剧烈。
- 前哨站更接近“角速度稳定、结构固定”的目标。

### 7.4 单块装甲板的观测函数

对给定板位 `id`，目标会先根据状态恢复该板的三维位置：

```text
angle = a + id * 2pi / armor_num
```

若是四块板模型中的 `id = 1` 或 `id = 3`，则使用：

- 半径 `r + l`
- 高度 `zc + h`

否则使用：

- 半径 `r`
- 高度 `zc`

装甲板坐标恢复为：

```text
armor_x = xc - r_i * cos(angle)
armor_y = yc - r_i * sin(angle)
armor_z = zc 或 zc + h
```

之后再映射成观测量：

```text
h(x, id) = [yaw(armor_xyz), pitch(armor_xyz), distance(armor_xyz), angle]^T
```

### 7.5 观测噪声设计

`Target::update_ypda()` 中观测噪声 `R` 不是常数，而是跟观测条件相关：

```text
R = diag(
  4e-3,
  4e-3,
  log(|delta_angle| + 1) + 1,
  log(|distance| + 1) / 200 + 9e-2
)
```

这里的直觉是：

- 姿态角接近边缘视角时，某些量更不稳定。
- 距离越远，测量误差通常越大。

虽然公式比较经验化，但它体现了当前实现不是“固定噪声 EKF”，而是“按观测几何条件做动态调权”。

### 7.6 板位匹配

`Target::preview_match()` 会对预测出来的各块装甲板做排序与匹配。

做法：

1. 先取当前模型恢复出的所有板位。
2. 按距离从近到远排序。
3. 只看前三个候选。
4. 计算每个候选的：
   - 角度误差
   - 距离误差
5. 选最优 `best_id`

这是一个轻量级的板位关联策略，目的不是做全局最优多目标匹配，而是在单目标条件下稳定确定“当前看到的是哪一块板”。

### 7.7 跟踪器状态机

`Tracker` 状态机为：

- `lost`
- `detecting`
- `tracking`
- `temp_lost`

其作用分别是：

- `lost`：没有目标，不输出轨迹。
- `detecting`：刚发现候选，等待连续观测确认。
- `tracking`：稳定跟踪中。
- `temp_lost`：短时无观测，允许靠预测续命。

关键参数：

- `min_detect_count = 2`
- `max_temp_lost_count = 8`
- `outpost_max_temp_lost_count = 12`

### 7.8 keep_last_id 机制

在 `Tracker::update_target()` 中，当出现多个候选装甲板都可以解释当前观测时，并不总是选全局最优。

若上一帧板位对应候选同时满足：

- 面积足够大：`area_ratio >= tracker_keep_last_id_area_ratio`
- 角度评分没有明显更差
- 距离误差没有明显更差

则继续保持上一板位。

默认参数：

- `tracker_keep_last_id_area_ratio = 0.90`
- `tracker_keep_last_score_margin_rad = 0.18`
- `tracker_keep_last_distance_margin_m = 0.15`

该机制本质上是在“最优性”和“连续性”之间偏向连续性。

### 7.9 发散与坏收敛保护

系统提供两类保护：

1. 状态物理可行性保护：
   - 若 `r` 或 `r + l` 超出 `[0.05, 0.5] m`，认为目标发散。
2. NIS 失败窗口保护：
   - `ExtendedKalmanFilter` 会维护 `recent_nis_failures`
   - 若最近窗口中失败比例过高，则判为坏收敛并回到 `lost`

这两类保护分别针对：

- 几何模型崩坏
- 长时间观测与预测严重不一致

## 8. 瞄准、反陀螺与弹道预测

### 8.1 时间补偿

`Aimer::aim()` 在计算瞄点前，先估计未来时刻：

- 若 `to_now = true`，使用“图像时间戳到当前时间”的真实延迟，再叠加发弹延迟。
- 否则使用一个固定近似值。

发弹延迟取值依赖目标角速度：

- `angular_speed > decision_speed` 时用 `high_speed_delay_time`
- 否则用 `low_speed_delay_time`

当前默认值：

- `decision_speed = 2.0`
- `high_speed_delay_time = 0.10 s`
- `low_speed_delay_time = 0.05 s`

### 8.2 子弹速度与弹道模型

`Aimer` 中如果当前反馈子弹速度小于 `14`，直接回退为 `23 m/s`。

这代表代码默认认为：

- 过低的测速值通常是不可信的缺省值或异常值。

弹道解算由 `tools::Trajectory` 完成，支持两种模式：

1. 理想抛体，无空气阻力。
2. 线性空气阻力模型。

当前默认配置关闭空气阻力补偿：

```yaml
auto_aim:
  ballistics:
    enable_air_resistance_compensation: false
```

若启用，则使用：

- `resistance_k`
- `gravity_mps2`

### 8.3 飞行时间迭代

单次命中预测不是一步完成，而是迭代进行：

1. 先基于当前目标位置估算一次弹道和飞行时间。
2. 用该飞行时间把目标再向未来预测一次。
3. 用新位置重新解弹道。
4. 迭代最多 10 次，直到飞行时间收敛。

这样做的原因是：

- 子弹飞行时间本身依赖目标距离和高度。
- 目标未来位置又依赖这段飞行时间。

这是一个显式的“目标运动预测-弹道耦合闭环”。

### 8.4 普通模式下的选板

未进入反陀螺模式时：

- 只保留 `|delta_angle| <= 60 deg` 的装甲板。
- 按 `|delta_angle|` 从小到大排序。

若有多个板都接近中心，则启用 `lock_id_`：

- 一旦锁定某块板，只要它还在候选集合里，就优先保持它。

这个 `lock_id_` 的作用是防止两个角度都接近的装甲板在相邻帧之间来回切换。

### 8.5 反陀螺模式下的选板

进入反陀螺模式后，排序逻辑变为：

- 先按 `coming_angle / leaving_angle` 做方向性筛选。
- 再按 `|delta_angle|` 从小到大排序。

其含义是：

- 不是谁最正就先打谁。
- 而是谁更可能在未来一小段时间内持续停留在可打区域，就优先打谁。

这正是当前仓库反陀螺策略与普通视觉跟踪最大的差别。

## 9. `AutoAimBridge` 的应对策略

`Aimer` 只负责“给出理论可打点集合”，真正决定本帧是否使用、使用哪一块板、是否允许切换、是否允许复用的是 `AutoAimBridge`。

### 9.1 为什么需要这一层

如果直接使用 `Aimer` 的第一个候选点，会有几个问题：

- 预测结果可能和当前观测偏差过大。
- 板位可能在相邻帧频繁切换。
- 短时观测波动可能让瞄点跳变。
- 丢失当前观测时需要合理复用上一帧命令。

因此 `AutoAimBridge` 相当于“命令级安全层和稳定层”。

### 9.2 preview 机制

`preview` 是比最终 aim 更早的一层预测：

- 使用 `preview_dt_ms` 把目标先额外向前预测一小段时间。
- 得到所有板位的重投影多边形。
- 选择一个 preview 目标，作为后续 aim 选择的重要参考。

当前配置中：

- `preview_dt_ms = 120.0`

preview 的作用主要有两个：

1. 提前感知即将进入可打区域的板。
2. 为切板和防跳变提供额外证据。

### 9.3 aim 候选评分

每个 aim 候选都会计算综合分数，主要包含：

- 与 fallback 中心的偏差
- 与上一帧 aim 中心的偏差
- 候选在 `Aimer` 中的排序位置

然后再加入奖励/惩罚项：

- `aim_stickiness_bonus_px`
- `aim_tracker_bonus_px`
- `aim_preview_consensus_bonus_px`
- `aim_pending_switch_penalty_px`

具体含义：

- 与上一帧控制同板时，加粘滞奖励。
- 与 tracker 当前确认板一致时，加一致性奖励。
- 与 preview 结果一致时，再加奖励。
- 当 tracker 已经切换但当前候选不是 tracker 板时，加惩罚。

这是一种非常工程化的“多源一致性打分”。

### 9.4 detection delta gate

`AutoAimBridge::adaptive_detection_gate_px()` 会按目标尺寸计算允许的预测-观测偏差：

```text
gate_px = base_px * reference_scale_px / nominal_scale_px
```

然后再夹紧到：

- `min_prediction_detection_delta_px`
- `max_prediction_detection_cap_px`

若当前预测候选中心与当前观测回退中心偏差大于这个门限，则直接拒绝，理由为：

- `detection_delta_gate`

这一步本质上是在防止“预测正确但观测明显不支持”时错误出枪。

### 9.5 jump gate

如果当前候选不是上一帧控制板，且它相对上一帧瞄点的中心跳变过大，则会触发：

- `jump_gate`

这一层专门防止：

- 反陀螺时相邻板之间的突然跳转
- 识别误抖导致的错误切板

### 9.6 pending switch confirm

即便候选新板通过了前面的评分，也不一定立刻允许切换。

当前实现中还会记录：

- `pending_aim_switch_armor_id`
- `pending_aim_switch_count`

默认要求连续确认 `kAimSwitchConfirmFrames = 3` 帧，或者满足以下任一条件才真正切换：

- preview 也支持新板
- tracker 已经上游切换到了新板

因此 aim 层切板比 tracker 层更保守。

### 9.7 命令复用

如果本帧没有找到可靠的新 aim 候选，但上一帧命令仍然足够新：

- `aim_reuse_timeout_s = 0.18`

则允许：

- `aim_source = reuse_last`

继续沿用上一帧 yaw/pitch 和图像中心。

preview 也类似：

- `preview_source = reuse_last`

这在遮挡、闪烁和短时误检场景中很重要。

## 10. 开火门控策略

当前仓库把“能不能打”与“往哪打”严格分开。

`AutoAimBridge` 负责“往哪打”，`FireController` 负责“能不能打”。

### 10.1 当前默认配置

`configs/default.yaml` 中：

```yaml
fire:
  enabled: false
```

也就是说默认配置下不会真的触发开火，但完整门控逻辑已经实现，可以用于比赛配置或离线验证。

### 10.2 开火前必须满足的条件

`FireController::decide()` 中主要检查：

- 功能是否启用。
- 是否处于 hold。
- 是否有目标。
- tracker 是否处于 `tracking`。
- `aim_source` 是否为 `current`。
- 当前 aim 是否有效。
- aim 选择板是否与 tracker 确认板一致。
- 是否存在当前观测的 PnP。
- PnP 是否有效且误差不超过 `fire.max_pnp_error`。
- 反馈是否新鲜。
- 本帧命令相对上帧命令的步进是否过大。
- 下位机反馈的云台误差是否在容差内。
- 连续稳定帧数是否达到 `stable_frames`。

只有全部通过，才输出：

- `FireState::shoot_now`
- `fire = true`

### 10.3 设计意图

这些门控分别对应不同风险：

- `aim_tracker_mismatch`：跟踪与控制目标不一致，说明切板尚未稳定。
- `pnp_bad`：位姿质量不够，可能打偏。
- `feedback_stale`：云台闭环状态不可信。
- `cmd_jump`：控制量突变，说明当前瞄点不稳定。
- `gimbal_error`：云台还没跟上，不应开火。
- `stable_frames`：虽然单帧看起来满足条件，但稳定时间还不够。

因此当前项目的开火策略非常保守，目标是“宁可晚一点打，也不在状态不稳定时开火”。

## 11. 当前默认关键参数

以下参数来自 `configs/default.yaml`，是理解当前系统行为最关键的一组默认值。

### 11.1 检测

```yaml
detector:
  backend: "tensorrt"
  input_size: 640
  score_threshold: 0.25
  nms_threshold: 0.45
  min_confidence: 0.50
  use_roi: false
  enemy_color: "blue"
```

### 11.2 PnP

```yaml
pnp:
  use_detector_corners: true
  bbox_shrink: 0.85
  max_pnp_error: 5.0
```

### 11.3 跟踪与反陀螺

```yaml
auto_aim:
  min_detect_count: 2
  max_temp_lost_count: 8
  outpost_max_temp_lost_count: 12
  comming_angle_deg: 60.0
  leaving_angle_deg: 30.0
  decision_speed: 2.0
  spin_enter_speed: 2.0
  spin_exit_speed: 1.5
  tracker_keep_last_id_area_ratio: 0.90
  tracker_keep_last_score_margin_rad: 0.18
  tracker_keep_last_distance_margin_m: 0.15
  target_switch_hold_margin_rad: 0.18
  target_switch_confirm_frames: 2
  max_prediction_detection_delta_px: 140.0
  min_prediction_detection_delta_px: 120.0
  max_prediction_detection_cap_px: 220.0
  prediction_detection_nominal_scale_px: 56.0
  max_prediction_jump_delta_px: 120.0
  preview_max_jump_delta_px: 220.0
  aim_stickiness_bonus_px: 50.0
  aim_reuse_timeout_s: 0.18
  preview_reuse_timeout_s: 0.45
  preview_dt_ms: 120.0
  preview_observed_gate_px: 180.0
  preview_smooth_guard_px: 80.0
  preview_smooth_alpha: 0.35
```

注意：

- 配置项名 `comming_angle_deg` 的拼写来自当前代码与配置，文档保持原样，不做更名。

### 11.4 开火

```yaml
fire:
  enabled: false
  stable_frames: 3
  yaw_tolerance_deg: 1.0
  pitch_tolerance_deg: 1.0
  max_command_step_yaw_deg: 1.5
  max_command_step_pitch_deg: 1.0
  max_pnp_error: 1.0
```

## 12. 调试与排障建议

当前项目的一个重要工程特性是：关键决策几乎都被写进了 `FrameTrace`。

重点关注以下字段：

- `tracker_state`
- `tracker_confirmed_armor_id`
- `tracker_keep_last_id`
- `spin_mode`
- `target_angular_speed_rad_s`
- `aim_source`
- `aim_block_reason`
- `aim_selected_armor_id`
- `aim_command_armor_id`
- `preview_source`
- `preview_selected_armor_id`
- `pnp_source`
- `pnp_reprojection_error`
- `pnp_valid`
- `pnp_used_bbox_fallback`
- `fire_state`
- `fire_block_reason`

典型排障方式：

- 若 `spin_mode = 0` 但目标明显在陀螺，优先看 `target_angular_speed_rad_s` 是否低于进入阈值。
- 若 `aim_block_reason = detection_delta_gate`，说明预测位置与当前观测中心偏差太大，应检查检测质量、外参、时序对齐和目标尺寸门限。
- 若 `aim_block_reason = jump_gate`，说明当前切板证据不足，系统在主动抑制抖动。
- 若 `pnp_valid = 0` 或 `pnp_reprojection_error` 偏大，应优先检查角点质量、相机内参、外参与 `bbox_shrink`。
- 若 `pnp_used_bbox_fallback = 1` 频繁出现，说明检测角点链路没有稳定工作，PnP 质量通常会下降。
- 若 `fire_block_reason = gimbal_error`，说明视觉瞄点已稳定，但云台尚未跟到。

## 13. 当前实现的优势与边界

### 13.1 优势

- 检测、预测、选板、开火分层清晰，便于调试。
- 目标状态模型能统一覆盖普通步兵、平衡目标、前哨站、基地。
- 反陀螺逻辑不是简单阈值切换，而是结合进入/离开窗口、preview 和命令层防抖共同决定。
- TensorRT 失效时能自动回退，运行鲁棒性较强。
- trace 字段完整，便于离线复盘。

### 13.2 当前边界

- 当前是单目标主链路，没有做多目标全局最优分配。
- 板位匹配仍是工程启发式，而不是联合概率数据关联。
- 反陀螺策略主要针对单车旋转目标，不覆盖更复杂的多人遮挡博弈。
- 默认配置关闭真实开火，只提供开火门控能力。
- 空气阻力补偿默认关闭，当前主链仍以理想弹道为主。

## 14. 结论

当前项目的自瞄实现不是单一算法，而是由以下几层共同构成：

- 检测层负责给出尽可能可靠的装甲板框和四角点。
- 解算层负责把图像观测转成世界系目标状态。
- EKF 层负责把离散、噪声较大的观测整合成连续运动模型。
- Aimer 层负责做延时补偿、飞行时间迭代和反陀螺板位排序。
- AutoAimBridge 层负责做工程上最关键的稳定性控制：preview、选板、防跳变、命令复用。
- FireController 层负责把“能看到”进一步收紧到“能稳定命中”。

因此，当前仓库面对普通移动目标、小陀螺目标、前哨站高速旋转目标时，采用的并不是单点式的“检测后直接打”，而是一套“观测-建模-预测-筛选-门控”的完整技术链路。反陀螺能力也不是单独的一个开关，而是贯穿目标建模、候选排序、preview 支持、切板确认和最终开火条件的整体策略。
