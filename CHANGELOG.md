# Changelog

本文件记录项目的规范化版本发布说明。

写法参考 `Keep a Changelog`，版本号采用 `Semantic Versioning`。

说明：

- Git tag 使用标准版本号，例如 `v1.1.0`
- 历史压缩包仍保留原始文件名，例如 `auto_aim_c++_v4.0.zip`
- 历史压缩包名和标准版本号的映射见 [version_history.md](version_history.md)

## [Unreleased]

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
