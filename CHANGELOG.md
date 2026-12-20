# Changelog

本文件记录项目的规范化版本发布说明。

写法参考 `Keep a Changelog`，版本号采用 `Semantic Versioning`。

说明：

- Git tag 使用标准版本号，例如 `v1.1.0`
- 历史压缩包仍保留原始文件名，例如 `auto_aim_c++_v4.0.zip`
- 历史压缩包名和标准版本号的映射见 [version_history.md](version_history.md)

## [Unreleased]

### Added

- 离线回放：`run_offline_video.sh` + `configs/offline_test_videos.yaml` + `tools/v3_pose_sim.py`——用录像离线跑整条 v3-lite 流水线（无相机、无 C 板）。v3 链路要求真实 tty 且姿态流+时钟同步齐备（否则跟踪全程 `v3_pose_pending`、无预测框），模拟器在自建 PTY 上应答 SYNC_REQUEST 并 200Hz 下发静止姿态 POSE；帧编码与 `comm_latency_lab` 探针逐字节对齐
- 离线回放：`camera.file_realtime_pace`(缺省 true)——文件回放按媒体时间实时配速，处理跟不上媒体节奏时重锚时间线（欠账 >20ms 即回收）；时间原点从 capture 打开推迟到首帧读取。此前离线帧一出生就带 ~0.9s 引擎加载龄且随处理漂移增大，全部超出 200ms 新鲜度门槛被丢弃（60 帧验证：修复前 0 帧可瞄，修复后 95/107 帧 tracking、延迟中位 30ms）

- 可观测性：FrameTrace 新增 `obs_world_x/y/z`(每次 EKF 更新消费的装甲板原始未滤波世界坐标)与 `ekf_z`/`ekf_vz` 列——把观测层污染与滤波/选择层问题分开定位(2026-10-28 台架:基线数据显示 PnP 距离/高度观测噪声 ±0.3m,基线滤波器原样放行,vz 学出 ±4.7m/s 假垂直速度经提前时域放大成 pitch 参考 ±5~10° 摆动)

### Changed
- 跟踪：瞄准层 z 锚定(`aim_z_anchor_`)——瞄准消费面(armor_xyza_list)的 z 与滤波 z 解耦,锚点每帧最多移动 1.5cm。运动模糊/斜视角下 PnP 的 z 多模态翻转(±0.9m)会以 0.3~0.5m/帧爬行穿透一切 EKF 防护(z 门只挡跳变挡不住爬行),锚定后 z 疯摆 ±0.5m 时瞄准 z 波动 ±0.8cm(5m 处 pitch 0.09°),真高变化 0.5m 约 0.35s 跟平

- 跟踪：z 一致性门——成熟滤波器对 |obs_z-z|>0.6m 的观测整帧拒收(RPS26 生产实践同族);无种子重锁 P0_z 0.09→0.01(与种子路径一致,首帧增益 0.47→0.09)。23:00 台架:云台摆动→斜视角/模糊→PnP z 多模态 ±0.9m 翻转→ekf_z 每帧跳 0.3~0.5m、vz 撞满钳幅、pitch 参考 ±9°(slew 限幅满负荷仍压不住幅度)——毒源直接拒收

- 串口：瞄准参考 slew 限幅(`serial.aim_slew_pitch_dps/yaw_dps`,台架 30/90,0=禁用)——z 噪声→pitch 指令低频摆→云台摆→运动模糊→检测闪断→TRACK_GRACE 冻结/恢复跳变的自持循环,从指令出口限速压制(specific_fire 生产实践 max_pitch_rate 同款);yaw 差按最短弧处理避免 ±π 缝隙拖行,仅 control_enable 时生效

- 跟踪：z 接力窗口 0.5→60s(等效长期保留上次收敛高度)——归中/扫描后重锁普遍超窗,种子过期后 z 从单帧 PnP(±0.1m 噪声)收敛,q_z=0.001 下要数秒,红框竖直爬行(22:02/22:16 台架:|dy| p90 28→40px);高度是缓变量,上次收敛值永远优于单帧噪声,epoch 变化自然换世界系
- 跟踪：ekf_process_noise_z 0.005→0.001(RPS 生产值)——静态跟踪段 ekf_z std 4.8cm 经距离折算成 pitch 指令 ±0.55° 低频摆动,云台 1:1 忠实执行成上下抖(22:02 台架:cmd std 0.46° vs 云台 std 0.49°);q_z 收紧后 z 对 ±0.1m 观测噪声的穿透减半

- 串口：COMMAND 的 reference_time 从帧时刻改为发送时刻——帧时间戳回拨 ~250ms 后,沿帧时刻的参考时间比电控收到时刻老一个回拨量,电控 ±50ms 参考时间窗判 REFERENCE_TIME_FAULT,target_active 恒 0,云台永远进不了 TRACK 卡在 SCAN 扫描(21:40 台架:mode 全程 SCAN/MANUAL_IDLE,TRACK 零次)

- 跟踪：z 接力先验 P_z 2.5e-3→0.01——防毒版收敛过慢,红框竖直爬行(21:40 台架:aim-bbox |dy| med 14px p90 36px,水平 |dx| 1px);0.01 首帧增益 ~0.1,毒 1.35m 首帧偏 13cm,百毫秒级收敛


- 视觉时基：新增 `camera.frame_exposure_lag_ms`(台架 100)——`DahengCamera::read` 的帧时间戳是主机收帧时刻而非曝光时刻,配帧姿态系统性超前图像 ω·lag:云台转动时静止目标的世界方位观测被拖向转动方向,目标"越追越跑"(03:48 台架:云台 150dps 追击,bearing 14°→40° 一路上涨,目标被甩出画面;回归斜率 0.10°/dps → lag≈100ms)。这解释并包含此前全部"假速度/过冲/pitch 波动"症状——云台静止时一切正常(±0.01°),一动就失真
- 视觉时基：`frame_exposure_lag_ms` 100→250——21:11 台架首轮干净标定(11088 样本,brg std 1.1°):回拨 100ms 后残留斜率 0.148°/dps,总滞后≈250ms(凌晨 03:48 的 100ms 估计出自 R²=0.28 的污染样本,作废);两道年龄预算同步:帧管线 200→400ms、跟踪会话 250→450ms
- 帧管线：源帧陈旧上限 50→200ms(`kMaximumSourceAge`)——时间戳回拨 100ms 后新帧到达时"看起来"已有 100ms 岁,50ms 上限把全部帧当过期丢弃(03:58 标定台架:9449 帧全 lost 而 2787 帧带检测,观测全空)
- 帧管线：配帧姿态的接收时效窗从 50ms(state_timeout)放宽到 state_timeout+200ms——查询时刻回拨 100ms 后,插值取的 after 样本 received_at 距 now ≈ 回拨量,50ms 窗让配帧永远失败(20:58 台架:串口/检测全正常,POSE_GRACE 11741 帧,预测框消失);最新 STATE 的新鲜度判定不变
- 跟踪会话：配帧结果的年龄窗 50→250ms(`kMatchedAgeBudget`,V3TrackingSession::current 对帧时间戳与姿态接收时刻)——同一回拨连锁:配帧成功的帧到达时天然已带回拨年龄,50ms 窗永远拒绝(21:02 台架:同步/STATE/检测/发送全部正常仍 POSE_GRACE 全程);电控活性的 state_timeout 判定不变
- 跟踪：EKF 角过程噪声随转速缩放——`v2_eff = v2·clamp(|ω|/2 rad/s, 0.05, 1)`。CYR 模型本意 a 的变化率=ω;常数大 Q(v2=16)下单板观测(a 本不可观)让 a/ω 随机游走出假转速 0.25~0.58 rad/s,板位预测(中心±r)漂移、关联槽位翻转(confirmed_armor_id 切换 202 次/63s),瞄准点跳 2r=90px——03:37 居中台架:检测框稳定 ±1px 而 aim_center 偏 90px 持续数百 ms,yaw 参考随之 4.7↔8.7° 摆
- 跟踪：重锁 ω 先验收紧 P0_ω 9→0.25(普通/平衡兵种)——03:43 台架 18 次 |ω|>1 rad/s 爆发全部起于重锁后 6~15 帧:σ=3 rad/s 的先验让首个噪声朝向观测把 ω 冲高,高 ω 区角噪声缩放失效进入自持,板位漂移→跳变→丢锁;收紧后 ω 从重锁的 0 缓慢学出,真小陀螺重锁需几百 ms 学回转速
- 跟踪：装甲板切换确认帧数 2→4(`target_switch_confirm_frames`)——槽位切换需要连续 4 帧证据,配合角噪声缩放压制单板场景的关联抖动
- 恢复：TRACK/POSE grace 保持机制(runtime 路由、publisher `hold_last_aim()`/grace 窗口、配置 `serial.aim_grace_timeout_ms: 200`)——曾短暂移除以暴露电控丢失行为;电控侧已按协议把 target_valid=0 的响应从 MANUAL_IDLE 归中改为 HOLD 后,闪断期 target_valid 方波仍会带动云台停走切换,恢复 200ms 宽限让闪断期参考稳定在上一份瞄准角
- 观测：距离噪声改用 RPS26 形式 `R_dist = k·d²·(偏角²+1)`(配置 `auto_aim.observation_distance_noise_k`,缺省 0.0125)——旧 log 公式在 4m 处 σ≈0.31m 过于信任 PnP
- 跟踪：EKF vz 物理钳幅 ±0.5 m/s,台架配置 `ekf_process_noise_z: 0.4→0.05`——目标高度变化慢,重滤波(对照 RPS 生产配置 q_z=0.001;02:17 台架数据后收紧到 0.005:自动挡下 PnP 模糊噪声 ±0.4m 有时间相关性,q_z=0.05 时 ekf_z 仍逐帧跟随酿成 pitch 自持拍动)
- 观测：方位/距离观测噪声按 PnP 重投影误差自适应(配置 `auto_aim.observation_pnp_noise_k`,缺省 2px,factor=1+(err/k)²,上限100)——静止干净帧紧信检测(实测 ±0.01m),模糊帧自动降权(同场方位噪声 p95 13°)
- 跟踪：tracker 重建 z 接力——新滤波器高度继承上一滤波器 0.5s 内收敛值(`seed_height`),普通/平衡兵种 z 初始方差 1→0.09;不再吞首帧原始 PnP z,重建瞬间 z 不再整米级跳变(02:25 台架:检测崩溃期跟踪器反复重建,ekf_z 波动 0.72 反超 obs 0.57)
- 跟踪：EKF vx/vy 物理钳幅 ±4 m/s——速度估计是提前量放大器,观测噪声学出的假速度从根上限住(2026-10-28 02:01 台架:单静止目标瞄准角 12↔23° 每秒多次跳变)
- 跟踪：z 接力生效时同步收紧 z/vz 先验(`seed_height` 同时置 P_z=0.0025、P_vz=0.25)——03:00 台架 trace 显示 95s 内重锁 291 次(tracking 中位仅 99ms),40% 重锁首帧带 ±1~3m 毒 z;z 经 pitch+distance 间接观测(等效 σ≈0.3m),旧 P0_z=0.09 首帧增益 0.3-0.5 立刻洗掉接力值、P0_vz=4 让两帧差分把 vz 冲满 ±0.5 钳幅,毒 z 1.35m 折算 pitch 参考 16° 跳变→云台甩 300-500dps→模糊→再丢的自持循环;收紧后首帧增益 0.028,同毒观测首帧偏移仅 4cm


待发布内容（对应 main 分支当前状态，计划版本号 `v1.2.0`，打 tag 时机由发布决策确定）。来源：三校开源对比（RPS / 奇点QD / 深大RP-26）后的升级计划，见 [docs/plans/upgrade-ballistic-tracking.md](docs/plans/upgrade-ballistic-tracking.md)。

### Added

- 输出：每帧检测结果 UDP JSON 广播（自定义图传 UI 客户端用），配置 `udp_broadcast.enabled/ip/port/max_targets`，`live_mer139_v3` / `sentry_mer139` 默认开启；协议见 [docs/udp_detection_protocol.md](docs/udp_detection_protocol.md)，接收示例 `tools/receive_demo.py`
- 弹道：新增 RK4 数值积分模型（线性阻力，`[p=dz/dx, u=vx]` 状态），配置 `auto_aim.ballistics.model: ideal|linear_drag|rk4`（缺省沿用旧布尔键 `enable_air_resistance_compensation`，行为不变）
- 弹道：三弹种 k 值配置入口（`bullet_type` + `resistance_k_small/large/glowing_large`）；当前数值源自 RPS 二次阻力模型，线性阻力模型下仅作占位，量纲警示与标定方法见 [docs/ballistic_model_comparison.md](docs/ballistic_model_comparison.md)
- 跟踪：EKF 新增 `compute_mahalanobis`（LDLT 求解）与创新量/S 查询接口
- 跟踪：装甲板-槽位马氏距离关联（卡方 gate 默认 13.277，4 自由度 99%），配置 `auto_aim.tracker.association_mode: score|mahalanobis`，默认 `score` 保持现行为；超 gate 走既有 temp_lost，不再无脑取最小
- 跟踪：mahalanobis 模式下同帧多装甲板序贯更新（同槽位仅取 d² 最小的一块）
- 可观测性：FrameTrace 新增 `assoc_d2` / `assoc_gate_pass` / `n_updated_armors` / `nis` 列；`compare_trace_metrics.py` 新增切板次数与 NIS p50/p95
- 工具：`tools/benchmark_ballistic.py` 弹道三模型 A/B 基准（事件注入覆盖、不改现有配置文件）；`docs/ballistic_model_comparison.md` 对比文档骨架
- 输出：短暂姿态异常宽限（默认 40 ms，配置 `serial.aim_grace_timeout_ms`）：帧姿态短暂不可用而 POSE 流仍新鲜时，继续下发上一份有效瞄准角（`TARGET_VALID=1`），期间 `FIRE=0`；宽限过期、POSE 流失效、epoch/时钟代数变化仍立即回退或硬清（新增 PTY 驱动的 `tests/test_v3_command_publisher.cpp`，ctest 目标 25→26）
- 跟踪：tracker `temp_lost` 期间继续下发 EKF 预测瞄准（`aim_source="predicted"`，与 RPS26/同济 TEMP_LOST 行为对齐），消除短暂丢检出时瞄准指令在目标角与当前姿态间的方波；预测瞄准期间 `FIRE` 强制 0（快照级 `fire_inhibited` 门，发布器发送位与锁存双压），窗口由既有 `max_temp_lost_count`（默认 8 帧）限定，tracker 真 `lost` 行为不变
- 测试：`test_ekf_nis`、`test_trajectory`、`test_ballistic_config`、`test_armor_association`、`test_sequential_update`（ctest 5→10）

### Fixed

- EKF：NIS/NEES 卡方阈值由错误的 0.711 修正为 4 自由度 95% 分位 9.488，NIS 改用先验 innovation（修复前几乎所有正常帧被计为 fail，tracker 的 40% 失败率重置失真）
- 弹道：弹种 k 表在 linear_drag 路径同样生效（原先仅 RK4 路径读取，存在静默忽略配置的隐患），守卫来源统一
- 输出：修复 `V3CommandPublisher` 事务身份恒为空的问题——`wire_identity` 未填 `pose_epoch` 而线协议编码拒绝 epoch 0，导致每次 `update()` 都重置火控就绪（快速刷新路径为死代码，实机 FIRE 只能在帧更新间隙脉冲置位）；身份现含占位 epoch + 真实 epoch 字节，epoch 变化时身份仍可区分

## [v1.1.0]

当前版本，标准化后的首个 `1.x` 小版本发布。

### Summary

这一版的重点不是重做主链路，而是在 `1.0.0` 基础上继续收敛真机启动体验，并把仓库的版本管理方式整理成标准发布线。

### Changed

- 调整了运行时启动链路和 `MER-131` live 配置，使当前默认真机路径更清晰
- 改进了 Daheng 相机初始化相关逻辑和 live 调试脚本行为
- 细化了 `auto_aim bridge` 的接入与运行时组织方式
- 统一了仓库内的版本标识、版本映射和发布流程说明

### Fixed

- 补齐了本地构建目录、依赖包目录和生成资产的忽略规则，避免无关文件误入版本库
- 修正了 README 中历史文档的错误引用路径

### Notes

- 源码基线：当前仓库快照
- 旧的自定义编号可视为“原始 `v4.1.0` 阶段”，现统一规范为 `v1.1.0`

## [v1.0.0]

首个稳定里程碑版本，对应完整可封版的工程化交付阶段。

### Summary

这一版标志着项目从“可运行”进入“可封版、可交付、可长期维护”的稳定线。

### Added

- 新增 `session recorder`，用于记录真机运行会话
- 新增 `tools/analyze_live_session.py`，用于分析 live 会话数据
- 新增 `tools/run_live_debug.py`，用于整理真机联调流程

### Changed

- 调整了运行时框架、trace 组织方式和启动脚本细节
- 强化了串口链路处理与运行时调度配合
- 补齐了稳定版发布所需的工程化结构

### Notes

- 对应原始压缩包：`auto_aim_c++_v4.0.zip`
- 这是标准版本线中的首个 `1.0.0`，不再沿用原始的 `v4.0` 标签命名

## [v0.3.0]

预发布阶段的真机启动版。

### Summary

这一版的核心目标是打通真实相机、TensorRT 检查和统一启动入口，是从离线验证走向真机部署的关键过渡版本。

### Added

- 新增 `live_mer131.yaml` 和 `live_mer139.yaml` 真机配置
- 新增 `cmake/FindGalaxySDK.cmake`，用于接入 Daheng 相机依赖
- 新增 `docs/live_setup.md`，整理真机启动环境说明
- 新增 `src/trt_probe.cpp` 和 `run_sf2.sh`，补齐 TensorRT 检查与统一启动入口
- 新增阶段性版本说明文档

### Changed

- 改进了 Daheng 相机接入逻辑
- 强化了串口初始化与运行时连接方式
- 调整了 YOLO / TensorRT 推理链路和构建说明
- 收敛了 README 和项目入口的使用方式

### Notes

- 对应原始压缩包：`auto_aim_c++_v3.0.zip`
- 这是标准版本线中的 `0.3.0`，表示功能较完整，但仍处于正式稳定版之前

## [v0.2.0]

预发布阶段的集成增强版。

### Summary

这一版的重点是把早期原型扩展成一个更完整的集成工程，开始形成配置矩阵、协议文档和更可分析的调试链路。

### Added

- 新增 `MER-131 / MER-139 / infantry / sentry` 等多套配置模板
- 新增 `fire_controller`，补齐开火控制相关模块
- 新增电控反馈协议文档和外参测量模板
- 新增更完整的本地测试视频集与相机参数资产

### Changed

- 改进了运行时主循环、`frame trace` 和主入口组织方式
- 增强了串口 I/O、自动瞄准桥接、`solver / aimer / tracker` 的集成逻辑
- 调整了 headless / windowed 回归配置，使离线验证更稳定
- 优化了检测器与 PnP 链路之间的数据衔接

### Notes

- 对应原始压缩包：`auto_aim_c++_v2.0.zip`
- 这是标准版本线中的 `0.2.0`，表示仍处于快速迭代期

## [v0.1.0]

首个可运行原型版本。

### Summary

这一版建立了项目的最小可运行闭环，是后续所有版本的基础。

### Added

- 搭建了 `specific_fire_2` 的独立 C++ 工程骨架
- 接入 RM4Point 检测链路，并支持 ONNX / TensorRT 两种后端
- 接通 `Solver + Tracker + Aimer` 的 `auto_aim` 主链路
- 提供离线验证配置、模型导出脚本、后端测速脚本和基础样例视频

### Notes

- 对应原始压缩包：`auto_aim_c++_v1.0.zip`
- 这是标准版本线中的 `0.1.0`，表示原型阶段，不承诺稳定接口
