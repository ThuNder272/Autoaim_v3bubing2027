# AutoAim
*测试好的功能是用于联盟赛完整形态考核所用程序* 3m小陀螺18/18
面向 RoboMaster 自瞄场景的 C++ 视觉与控制程序。

当前发布版本：`v1.1.0`

V3 绝对惯性角协议的构建、验收、调参顺序与显式回退见
[V3 操作与验收指南](docs/v3-operation-and-tuning.md)。
`configs/live_mer139_v3.yaml` 的控制、开火和两级前馈门控保持关闭；
UART 十分钟实测、物理姿态标定、角度环调参和前馈实测仍待完成。
软件测试通过不代表实机验收通过。V3 不会静默回退到 V1。

标准版本线：`v0.1.0 -> v0.2.0 -> v0.3.0 -> v1.0.0 -> v1.1.0`

历史压缩包仍保留原始文件名：`v1.0 / v2.0 / v3.0 / v4.0`

当前主链路：

`大恒相机/视频文件 -> RM4Point 检测 -> PnP 解算 -> Solver / Tracker / Aimer -> 串口下发`

## 项目简介

这个仓库是 `specific_fire_2` 的独立 C++ 实现，目标是把检测、解算、跟踪、瞄准和通信整合成一条可直接部署的运行链路。

当前版本已经具备这些能力：

- 支持 Daheng 大恒工业相机输入
- 支持本地视频离线回归
- 支持 ONNX 与 TensorRT `.engine` 两种检测后端
- 支持 RM4Point 四角点检测结果参与 PnP
- 支持 `auto_aim` 主链路：`Solver + Tracker + Aimer`
- 支持串口发送与串口自动选口
- 支持 TensorRT 预检查，失败时自动回退 ONNX，避免主进程直接崩溃

版本策略见：[version_history.md](version_history.md)  
发布说明见：[CHANGELOG.md](CHANGELOG.md)
GitHub 工作流见：[docs/github_workflow.md](docs/github_workflow.md)

## 当前已验证

基于这份仓库当前状态，已经实际验证过的内容包括：

- `robomasterc` 环境下可以正常编译 `build/sf2_main`
- `LD_LIBRARY_PATH="$PWD/.local_tensorrt/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" ./build/sf2_trt_probe ./assets/rm4pt_best.engine` 可以用于独立检查 `.engine`
- 离线配置 `configs/test6_engine_headless.yaml` 可以完整跑通主链路
- 当前这台机器接入 `MER-131` 时，`configs/live_mer131.yaml` 可以拉起 Daheng 相机并加载 TensorRT engine
- live 配置已经支持串口自动选口，不再强依赖固定的 `/dev/ttyUSB0`

## 当前推荐用法

以后统一用这条命令启动：

```bash
./run_sf2.sh [config]
```

不传 `config` 时，默认使用：

```bash
configs/live_mer131.yaml
```

常用示例：

```bash
./run_sf2.sh
./run_sf2.sh configs/new_infantry_mer131.yaml
./run_sf2.sh configs/live_mer139.yaml
./run_sf2.sh configs/test6_engine_headless.yaml
```

这个启动脚本会自动：

- 激活 `robomasterc`
- 切换到项目根目录
- 优先把仓库内的 `.local_tensorrt/lib` 注入 `LD_LIBRARY_PATH`
- 运行 `./build/sf2_main`

## 环境依赖

推荐运行环境：

- Linux
- CMake >= 3.16
- C++20
- OpenCV
- yaml-cpp
- Eigen3

可选但常用的运行依赖：

- TensorRT
  用于加载 `assets/rm4pt_best.engine`
- GalaxySDK
  用于原生接入 Daheng 相机

在这台工作机上，当前推荐使用本地 conda 工具链：

```bash
source /workspace/anaconda3/etc/profile.d/conda.sh
conda activate robomasterc
```

## 快速开始

### 1. 编译

```bash
source /workspace/anaconda3/etc/profile.d/conda.sh
conda activate robomasterc

cmake -S . -B build \
  -DCMAKE_C_COMPILER=/workspace/anaconda3/envs/robomasterc/bin/x86_64-conda-linux-gnu-cc \
  -DCMAKE_CXX_COMPILER=/workspace/anaconda3/envs/robomasterc/bin/x86_64-conda-linux-gnu-c++ \
  -DEIGEN3_INCLUDE_DIR=/workspace/anaconda3/pkgs/eigen-3.4.0-h171cf75_1/include/eigen3

cmake --build build -j4
```

### 2. 运行

```bash
./run_sf2.sh
```

如果你要显式指定配置：

```bash
./run_sf2.sh configs/live_mer131.yaml
```

## 配置文件说明

下面这些配置是当前仓库里最常见、最值得保留的几类。

| 配置文件 | 用途 | 当前建议 |
| --- | --- | --- |
| `configs/live_mer131.yaml` | MER-131 真机启动模板 | 当前这台机器优先用它启动 |
| `configs/new_infantry_mer131.yaml` | 新步兵 MER-131 标定配置 | 如果当前设备就是新步兵，正式运行优先用它 |
| `configs/live_mer139.yaml` | MER-139 真机启动模板 | 适合 MER-139，相机型号不对时不要用 |
| `configs/old_infantry_mer139.yaml` | 老步兵 MER-139 标定配置 | 老步兵硬件仍在用时才推荐 |
| `configs/sentry_mer139.yaml` | 哨兵 MER-139 标定配置 | 只适合哨兵安装位姿 |
| `configs/test6_engine_headless.yaml` | 离线无窗口回归测试 | 用于快速验证 `.engine`、检测和主链路 |
| `configs/test6_engine_window.yaml` | 离线有窗口调试 | 用于看检测、跟踪和画面效果 |
| `configs/default.yaml` | 主程序默认入口配置 | 兼容入口，内容接近 `default_mer139.yaml` |
| `configs/default_mer131.yaml` | MER-131 基线模板 | 可用，但更像模板，不是最终比赛配置 |
| `configs/default_mer139.yaml` | MER-139 基线模板 | 可用，但更像模板，不是最终比赛配置 |

可以这样理解：

- `live_*.yaml`：为了“先把真机跑起来”而准备的启动配置
- `new_infantry / old_infantry / sentry`：带机体外参的正式配置
- `test6_*`：离线验证配置
- `default*`：模板或兼容入口

## 常用命令

### 真机启动

```bash
./run_sf2.sh
./run_sf2.sh configs/live_mer131.yaml
./run_sf2.sh configs/live_mer139.yaml
```

### 正式配置启动

```bash
./run_sf2.sh configs/new_infantry_mer131.yaml
./run_sf2.sh configs/old_infantry_mer139.yaml
./run_sf2.sh configs/sentry_mer139.yaml
```

### 离线验证

```bash
./run_sf2.sh configs/test6_engine_headless.yaml
./run_sf2.sh configs/test6_engine_window.yaml
```

### 检查 TensorRT engine 是否可用

```bash
LD_LIBRARY_PATH="$PWD/.local_tensorrt/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  ./build/sf2_trt_probe ./assets/rm4pt_best.engine
```

### 导出 ONNX

```bash
python tools/export_rm4pt_onnx.py
```

### 导出 TensorRT engine

```bash
python tools/export_rm4pt_engine.py \
  --onnx assets/rm4pt_best.onnx \
  --output assets/rm4pt_best.engine \
  --imgsz 640
```

### 中间过程延迟可视化

用于排查哨兵自瞄跟随延迟、一顿一顿的问题。画面右上角会显示两个滚动曲线面板：

- **蓝色**：视觉发送的目标 yaw/pitch（TARGET）
- **绿色**：电机真实反馈 yaw/pitch（REAL）
- **latency=XX.Xms**：单程通信延迟（需电控固件回传视觉时间戳后才显示数字）

说明：

- 图画的是 **云台瞄准角**，不是底盘左右平移；目标相对枪口几乎不动时，曲线会像一条横线
- 本机离线模式绿线是模拟反馈；NX / 真机接串口后才有真实绿线和 `latency`

#### 本机电脑启动

先编译（若还没有 `build/sf2_main`）：

```bash
cd /path/to/AutoAim_work_v2
cmake -S . -B build \
  -DCMAKE_C_COMPILER=/usr/bin/gcc \
  -DCMAKE_CXX_COMPILER=/usr/bin/g++
cmake --build build -j4
```

本机用本地视频 + 模拟反馈启动（不需要大恒相机 / 电控）：

```bash
cd /path/to/AutoAim_work_v2
./run_sf2.sh configs/test6_engine_window.yaml
```

本机说明：

- 蓝线会正常画（视觉发送的目标值）
- 绿线来自 `simulate_feedback: true`，**不是**真电机反馈
- `latency=` 一般是 `n/a`
- 用来确认窗口和曲线叠加是否正常

#### Jetson NX / 车上真机启动

在 NX 上同样先保证已编译出 `build/sf2_main`，然后：

```bash
cd /path/to/AutoAim_work_v2

# 哨兵 MER-139（推荐，开窗口看延迟曲线）
./run_sf2.sh configs/sentry_mer139.yaml

# 步兵 MER-131
./run_sf2.sh configs/live_mer131.yaml

# 步兵 MER-139
./run_sf2.sh configs/live_mer139.yaml
```

NX 注意：

- 串口常见为 `/dev/ttyTHS1` 或 `auto`（看对应 yaml 的 `serial.port`）
- 需接大恒相机 + 电控；配置里应是 `simulate_feedback: false`
- 有显示器 / 远程桌面时才能看到窗口；无屏可只开 CSV（见下方配置）
- 电控改完时间戳回传后，画面才会显示 `latency=XXms`

#### 配置项

默认已在多数 `configs/*.yaml` 中开启。如需关闭或调整，编辑配置文件中的 `latency_viz` 段：

```yaml
latency_viz:
  enabled: true          # false 关闭曲线叠加
  window_seconds: 5.0      # 滚动时间窗口（秒）
  csv_enabled: false       # true 开启 CSV 记录
  csv_path: ../build/latency_viz.csv
```

开启 CSV 后可用 VOFA+ 或 Excel 离线分析 `target_yaw_deg / real_yaw_deg / yaw_err_deg` 等列。

> **电控配合**：视觉 TX 包已在 bytes[11..14] 嵌入发送时间戳（uint32 ms）。电控需在 IMU 反馈包（0xAC）的 bytes[2..5] 原样回传该时间戳，画面上 `latency=n/a` 才会变成实际毫秒数。

### 对比 ONNX 和 TensorRT 后端速度

```bash
python tools/benchmark_detector_backends.py \
  --video samples/test6.mp4 \
  --onnx assets/rm4pt_best.onnx \
  --engine assets/rm4pt_best.engine \
  --imgsz 640 \
  --frames 120
```

### 录制 live 调试会话并分析串口回传

先录制一段带 `uart_rx.csv` 的 live session：

```bash
python tools/run_live_debug.py configs/live_mer131.yaml --show-window
```

然后分析电控回传链路：

```bash
python tools/analyze_uart_rx.py build/live_sessions/<session>
```

这个脚本会单独检查：

- 8 字节旧反馈包是否稳定、频率是否够
- 16 字节 IMU 姿态包是否稳定、`board_time_ms` 是否单调
- 8/16 字节按最近时刻配对后，`yaw/pitch` 是否大致一致
- 差异更像“时间错位”、固定偏置，还是坐标轴/符号错误

### 空气阻力补偿开关

当前弹道层支持一个可选的线性空气阻力补偿开关，默认关闭，保持原先无阻力模型：

```yaml
auto_aim:
  ballistics:
    enable_air_resistance_compensation: false
    resistance_k: 0.022928514188
    gravity_mps2: 9.7833
```

- `enable_air_resistance_compensation=false`：沿用原来的无阻力抛体模型
- `enable_air_resistance_compensation=true`：启用线性空气阻力补偿
- `resistance_k`：线性空气阻力参数，建议先用默认值，再按实测命中点微调
- `gravity_mps2`：重力加速度，默认保持和当前项目旧模型一致

此外还新增了更细粒度的弹道模型与关联配置（默认行为不变）：

- `auto_aim.ballistics.model`：`ideal | linear_drag | rk4`，显式选择弹道模型（优先级高于上面的布尔开关）；`bullet_type`（弹种）配合 `resistance_k_small / resistance_k_large / resistance_k_glowing_large` 按弹种取 k 值——当前为占位值，量纲警示见 [docs/ballistic_model_comparison.md](docs/ballistic_model_comparison.md)
- `auto_aim.tracker.association_mode`：`score | mahalanobis` 装甲板关联模式，默认 `score`；`assoc_gate_chi2`：马氏关联的卡方 gate 阈值，默认 `13.277`

## 代码学习指南

如果你要系统学习本仓库每一部分在做什么，推荐从这里开始：

- **交互式网页（本地）：** [docs/code-learning-guide.html](docs/code-learning-guide.html)
  - 在项目根目录运行 `python3 -m http.server 8080`，浏览器访问：
    - 逐文件详解：`http://localhost:8080/docs/code-learning-guide.html`
    - 学习路线图：`http://localhost:8080/docs/learning_roadmap.html`
  - 也可直接用浏览器打开上述 `.html` 文件（不要用浏览器打开 `.md`，会乱码）
- **Markdown 源文件（IDE 中阅读）：** [docs/learning_roadmap.md](docs/learning_roadmap.md)

建议阅读顺序：`main.cpp` → `runtime.cpp` → `daheng_camera` → `yolo_detector` → `detection_adapter` → `solver` → `target/tracker` → `aimer` → `auto_aim_bridge` → `uart_link` → `fire_controller`

## 目录结构

- `src/`
  程序入口
- `app/`
  运行时调度、主循环、trace
- `io/`
  相机和串口
- `vision/`
  ONNX / TensorRT 检测器
- `tracking/`
  `auto_aim` 桥接与开火控制
- `tasks/auto_aim/`
  解算、跟踪、瞄准核心逻辑
- `configs/`
  运行配置
- `assets/`
  模型、engine、相机参数
- `samples/`
  离线测试视频

## 常见问题

### 1. `.engine` 不能运行

先检查 GPU 和 TensorRT：

```bash
nvidia-smi
LD_LIBRARY_PATH="$PWD/.local_tensorrt/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
  ./build/sf2_trt_probe ./assets/rm4pt_best.engine
```

如果 probe 失败，主程序现在会自动回退到 `model_path`，不会因为 TensorRT 直接把整个进程带崩。

### 2. Daheng 相机打不开
(robomasterc) ubuntu22@ubuntu:~/Astra/AutoAim_work_v2$ cd ~/Astra/AutoAim_work_v2
rm -rf build
cmake -S . -B build \
  -DCMAKE_CXX_COMPILER=/home/ubuntu22/miniconda3/envs/robomasterc/bin/c++ \
  -DCMAKE_C_COMPILER=/home/ubuntu22/miniconda3/envs/robomasterc/bin/cc \
  -DCMAKE_PREFIX_PATH="/usr;/usr/lib/x86_64-linux-gnu/cmake" \
  -DCUDA_RUNTIME_LIBRARY="" \
  -DCMAKE_EXE_LINKER_FLAGS="-Wl,--as-needed" \
  && cmake --build build -j4
-- The CXX compiler identification is GNU 14.3.0
-- Detecting CXX compiler ABI info
-- Detecting CXX compiler ABI info - done
-- Check for working CXX compiler: /home/ubuntu22/miniconda3/envs/robomasterc/bin/c++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
-- Found OpenCV: /usr (found version "4.5.4") found components: core imgproc highgui videoio calib3d dnn
CMake Warning at CMakeLists.txt:132 (message):
  Galaxy SDK headers not found.  Daheng camera support will use OpenCV
  fallback.


CMake Warning at CMakeLists.txt:135 (message):
  TensorRT headers/libs not found.  Detector engine support will be disabled.


-- The C compiler identification is GNU 14.3.0
-- Detecting C compiler ABI info
-- Detecting C compiler ABI info - done
-- Check for working C compiler: /home/ubuntu22/miniconda3/envs/robomasterc/bin/cc - skipped
-- Detecting C compile features
-- Detecting C compile features - done
-- Configuring done (2.7s)
-- Generating done (0.1s)
-- Build files have been written to: /home/ubuntu22/Astra/AutoAim_work_v2/build
[  2%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/armor_packet.cpp.o
[  5%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/serial.cc.o
[  8%] Building CXX object tools/CMakeFiles/sf2_tools.dir/math_tools.cpp.o
[ 11%] Building CXX object vision/CMakeFiles/sf2_vision.dir/yolo_detector.cpp.o
/home/ubuntu22/Astra/AutoAim_work_v2/vision/yolo_detector.cpp:3:10: fatal error: yaml-cpp/yaml.h: No such file or directory
    3 | #include <yaml-cpp/yaml.h>
      |          ^~~~~~~~~~~~~~~~~
compilation terminated.
gmake[2]: *** [vision/CMakeFiles/sf2_vision.dir/build.make:79：vision/CMakeFiles/sf2_vision.dir/yolo_detector.cpp.o] 错误 1
gmake[1]: *** [CMakeFiles/Makefile2:418：vision/CMakeFiles/sf2_vision.dir/all] 错误 2
gmake[1]: *** 正在等待未完成的任务....
[ 13%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/unix.cc.o
[ 16%] Linking CXX static library libsf2_protocol.a
[ 16%] Built target sf2_protocol
[ 19%] Building CXX object tools/CMakeFiles/sf2_tools.dir/trajectory.cpp.o
/home/ubuntu22/Astra/AutoAim_work_v2/third_party/serial/src/impl/unix.cc: In member function 'void serial::Serial::SerialImpl::reconfigurePort()':
/home/ubuntu22/Astra/AutoAim_work_v2/third_party/serial/src/impl/unix.cc:527:28: warning: arithmetic between floating-point type 'double' and enumeration type 'serial::stopbits_t' is deprecated [-Wdeprecated-enum-float-conversion]
  527 |     byte_time_ns_ += ((1.5 - stopbits_one_point_five) * bit_time_ns);
      |                        ~~~~^~~~~~~~~~~~~~~~~~~~~~~~~
[ 22%] Building CXX object tools/CMakeFiles/sf2_tools.dir/extended_kalman_filter.cpp.o
[ 25%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/list_ports/list_ports_linux.cc.o
[ 27%] Linking CXX static library libserial.a
[ 27%] Built target serial
[ 30%] Linking CXX static library libsf2_tools.a
[ 30%] Built target sf2_tools
gmake: *** [Makefile:91：all] 错误 2
(robomasterc) ubuntu22@ubuntu:~/Astra/AutoAim_work_v2$ cd ~/Astra/AutoAim_work_v2
rm -rf build
cmake -S . -B build \
  -DCMAKE_CXX_COMPILER=/usr/bin/c++ \
  -DCMAKE_C_COMPILER=/usr/bin/cc \
  -DCUDA_RUNTIME_LIBRARY="" \
  -DCMAKE_EXE_LINKER_FLAGS="-Wl,--as-needed" \
  && cmake --build build -j4
-- The CXX compiler identification is GNU 12.3.0
-- Detecting CXX compiler ABI info
-- Detecting CXX compiler ABI info - done
-- Check for working CXX compiler: /usr/bin/c++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
-- Found OpenCV: /usr (found version "4.5.4") found components: core imgproc highgui videoio calib3d dnn
CMake Warning at CMakeLists.txt:132 (message):
  Galaxy SDK headers not found.  Daheng camera support will use OpenCV
  fallback.


CMake Warning at CMakeLists.txt:135 (message):
  TensorRT headers/libs not found.  Detector engine support will be disabled.


-- The C compiler identification is GNU 12.3.0
-- Detecting C compiler ABI info
-- Detecting C compiler ABI info - done
-- Check for working C compiler: /usr/bin/cc - skipped
-- Detecting C compile features
-- Detecting C compile features - done
-- Configuring done (2.3s)
-- Generating done (0.1s)
-- Build files have been written to: /home/ubuntu22/Astra/AutoAim_work_v2/build
[  2%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/serial.cc.o
[ 11%] Building CXX object vision/CMakeFiles/sf2_vision.dir/yolo_detector.cpp.o
[ 11%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/armor_packet.cpp.o
[ 11%] Building CXX object tools/CMakeFiles/sf2_tools.dir/math_tools.cpp.o
[ 13%] Linking CXX static library libsf2_protocol.a
[ 13%] Built target sf2_protocol
[ 16%] Building CXX object tools/CMakeFiles/sf2_tools.dir/trajectory.cpp.o
[ 19%] Building CXX object tools/CMakeFiles/sf2_tools.dir/extended_kalman_filter.cpp.o
[ 22%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/unix.cc.o
/home/ubuntu22/Astra/AutoAim_work_v2/third_party/serial/src/impl/unix.cc: In member function ‘void serial::Serial::SerialImpl::reconfigurePort()’:
/home/ubuntu22/Astra/AutoAim_work_v2/third_party/serial/src/impl/unix.cc:527:28: warning: arithmetic between floating-point type ‘double’ and enumeration type ‘serial::stopbits_t’ is deprecated [-Wdeprecated-enum-float-conversion]
  527 |     byte_time_ns_ += ((1.5 - stopbits_one_point_five) * bit_time_ns);
      |                        ~~~~^~~~~~~~~~~~~~~~~~~~~~~~~
[ 25%] Building CXX object vision/CMakeFiles/sf2_vision.dir/tensorrt_runner.cpp.o
[ 27%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/list_ports/list_ports_linux.cc.o
[ 30%] Linking CXX static library libserial.a
[ 30%] Built target serial
[ 33%] Linking CXX static library libsf2_vision.a
[ 33%] Built target sf2_vision
[ 36%] Linking CXX static library libsf2_tools.a
[ 36%] Built target sf2_tools
[ 38%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/armor.cpp.o
[ 47%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/solver.cpp.o
[ 47%] Building CXX object io/CMakeFiles/sf2_io.dir/uart_link.cpp.o
[ 47%] Building CXX object io/CMakeFiles/sf2_io.dir/daheng_camera.cpp.o
[ 50%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/target.cpp.o
[ 52%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/tracker.cpp.o
[ 55%] Linking CXX static library libsf2_io.a
[ 55%] Built target sf2_io
[ 58%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/aimer.cpp.o
[ 61%] Linking CXX static library libsf2_auto_aim.a
[ 61%] Built target sf2_auto_aim
[ 66%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/bridge_config.cpp.o
[ 66%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/fire_controller.cpp.o
[ 69%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/auto_aim_bridge.cpp.o
[ 72%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/detection_adapter.cpp.o
[ 75%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/polygon_utils.cpp.o
[ 77%] Linking CXX static library libsf2_tracking.a
[ 77%] Built target sf2_tracking
[ 80%] Building CXX object app/CMakeFiles/sf2_app.dir/runtime.cpp.o
[ 83%] Building CXX object app/CMakeFiles/sf2_app.dir/session_recorder.cpp.o
[ 86%] Building CXX object app/CMakeFiles/sf2_app.dir/display.cpp.o
[ 88%] Building CXX object app/CMakeFiles/sf2_app.dir/frame_trace.cpp.o
[ 91%] Building CXX object app/CMakeFiles/sf2_app.dir/profiler.cpp.o
[ 94%] Linking CXX static library libsf2_app.a
[ 94%] Built target sf2_app
[ 97%] Building CXX object src/CMakeFiles/sf2_main.dir/main.cpp.o
[100%] Linking CXX executable ../sf2_main
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgtk-3.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgdk-3.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libcairo.so.2, needed by /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgdk_pixbuf-2.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgobject-2.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libglib-2.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libdc1394.so.25, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgstbase-1.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgstreamer-1.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgstapp-1.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgstriff-1.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgstpbutils-1.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgstvideo-1.0.so.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libavcodec.so.58, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libavformat.so.58, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libavutil.so.56, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libswscale.so.5, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgphoto2.so.6, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgphoto2_port.so.12, needed by /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libprotobuf.so.23, needed by /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libz.so.1, needed by /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libtbb.so.2, needed by /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libjpeg.so.8, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libwebp.so.7, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libpng16.so.16, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgdcmMSFF.so.3.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libtiff.so.5, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libopenjp2.so.7, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libIlmImf-2_5.so.25, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgdal.so.30, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: warning: libgdcmDSED.so.3.0, needed by /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d, not found (try using -rpath or -rpath-link)
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_structure_get_fraction'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::ArrayInputStream::ArrayInputStream(void const*, int, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::TextFormat::Parser::Parser()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_read_header'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_init_packet@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `typeinfo for google::protobuf::internal::MapFieldBase'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_filter@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_get_riff_video_tags@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_src_set_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_get_IHDR@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_create_read_struct@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::CodedInputStream::Refresh()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_send_packet@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_receive_packet@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_time_val_add'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_get_mov_video_tags@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFReadRGBAStrip@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFSetErrorHandler@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_link_many'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFReadEncodedStrip@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_queue_draw'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<double>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned long>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::GenericSwap(google::protobuf::Message*, google::protobuf::Message*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::ComputeUnknownFieldsSize(google::protobuf::internal::InternalMetadata const&, unsigned long, google::protobuf::internal::CachedSize*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::OnShutdownRun(void (*)(void const*), void const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::MapFieldBase::SpaceUsedExcludingSelfNoLock() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_buffer_map'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::FieldDescriptor::TypeOnceInit(google::protobuf::FieldDescriptor const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_find_decoder@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Arena::OnArenaAllocation(std::type_info const*, unsigned long) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::interface7::internal::task_arena_base::internal_max_concurrency(tbb::interface7::task_arena const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_find_decoder_by_name@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_deinit'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::ImageReader::~ImageReader()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_id'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_frame_alloc@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_std_error@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_add_filter'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_return_if_fail_warning'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::AssignDescriptors(google::protobuf::internal::DescriptorTable const*, bool)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_link'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `vtable for google::protobuf::io::IstreamInputStream'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_get_name@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::internal::get_initial_auto_partitioner_divisor()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_camera_enumerate'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_set_max_buffers'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_type_register_static_simple'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned long> const& google::protobuf::Reflection::GetRepeatedFieldInternal<unsigned long>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_capture_stop'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_query_duration'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::EpsCopyInputStream::DoneFallback(char const*, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwframe_transfer_data@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_filter_add_pattern'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_malloc@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<int>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_get_image_size_from_video_mode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avio_open@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_timeout_add'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPEncodeBGRA'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_alloc_context@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::CheckTypeAndMergeFrom(google::protobuf::MessageLite const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_sub_q@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_pixbuf_new_from_data'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::WireFormatLite::UInt32Size(google::protobuf::RepeatedField<unsigned int> const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_window_get_height'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_network_init@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_write_image@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPEncodeLosslessBGRA'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_object_get_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_pad_get_current_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_packet_free@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_whitebalance_get_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::VerifyUTF8(google::protobuf::StringPiece, char const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<float>::Add(float const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_message_parse_state_changed'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFReadRGBATile@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<float> const& google::protobuf::Reflection::GetRepeatedFieldInternal<float>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_set_user_data_length'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_pad_link'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_flush_buffers@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::fixed_address_empty_string[abi:cxx11]'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_parent_window'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_object_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_find_encoder@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALRasterBand::RasterIO(GDALRWFlag, int, int, int, int, void*, int, int, GDALDataType, long long, long long, GDALRasterIOExtraArg*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<bool> const& google::protobuf::Reflection::GetRepeatedFieldInternal<bool>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `gzeof'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::MapFieldBase::~MapFieldBase()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_file_delete'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_get_state'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::OutputFile::OutputFile(char const*, Imf_2_5::Header const&, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPDecodeBGRAInto'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_style_attach'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_resize'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `GST_CAT_DEFAULT'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `sws_getContext@LIBSWSCALE_5'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_set_state'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_cond_broadcast'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::ReadSizeFallback(char const*, unsigned int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_get_supported_framerates'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_child'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned int> const& google::protobuf::Reflection::GetRepeatedFieldInternal<unsigned int>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_is_eos'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALDataset::GetRasterYSize()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_read_header@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::Bitmap::GetPhotometricInterpretation() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::MapFieldBase::SetMapDirty()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_receive_frame@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_type_check_instance_cast'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_usleep'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_compression_strategy@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_get_config'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_buffer_unmap'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_write_frame@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFClientOpen@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::OutputFile::~OutputFile()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_window'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_save_markers@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_get_current_time'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bus_have_pending'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_type_class_peek'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_close_input@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned int>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::GetTypeName[abi:cxx11]() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_factory_find'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_set_defaults@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<double>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_gray_to_rgb@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_get_mode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Header::channels()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_start_compress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALAllRegister'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_capture_preview'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_set_geometry_hints'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<long> const& google::protobuf::Reflection::GetRepeatedFieldInternal<long>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::FrameBuffer::end()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFSetField@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::interface7::internal::task_arena_base::internal_initialize()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFScanlineSize@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::DestroyString(void const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_type_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_main_loop_quit'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_style'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_base_sink_set_sync'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_seek_frame@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `sws_freeContext@LIBSWSCALE_5'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `typeinfo for tbb::task'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_info'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_dict_set@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_count_children'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::internal::allocate_continuation_proxy::allocate(unsigned long) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::DestroyMessage(void const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetDouble(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_thread_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::UnknownFieldParse(unsigned int, std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> >*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_queue_resize'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_set_mode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::ArenaImpl::AllocateAlignedAndAddCleanup(unsigned long, void (*)(void*))'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `_gst_message_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_create_write_struct@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::InitializationErrorString[abi:cxx11]() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::hasChromaticities(Imf_2_5::Header const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_descriptor_get_by_name@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALDataset::GetRasterCount()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::task_group_context::is_group_execution_cancelled() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_set_quality@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<float>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::MessageLite::ParseFromCodedStream(google::protobuf::io::CodedInputStream*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_error@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_sample_get_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::DiscardUnknownFields()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_range_set_range'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `sws_scale@LIBSWSCALE_5'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_encode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_list_get_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::Add()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_query_position'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_set_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::TextFormat::Parser::Parse(google::protobuf::io::ZeroCopyInputStream*, google::protobuf::Message*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::ImageReader::GetImage()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_abilities_list_load'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_stdio_dest@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_filename_to_uri'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_get_io_ptr@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_src_set_size'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::WireFormat::InternalSerializeUnknownFieldsToArray(google::protobuf::UnknownFieldSet const&, unsigned char*, google::protobuf::io::EpsCopyOutputStream*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_packet_unref@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_set_window'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_finish_compress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_set_user_data'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetRepeatedEnum(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*, int) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_structure_get_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFSetWarningHandler@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFWriteDirectory@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_debug_log'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::UnknownFieldParse(unsigned long, google::protobuf::UnknownFieldSet*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_dict_parse_string@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALOpen'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_CreateDecompress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_context_set_message_func'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_frame_get_buffer@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned long>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::UnknownFieldSet::AddVarint(int, unsigned long)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_camera_free'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_finish_decompress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_freep@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_window_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_set_allocation'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_list_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_find_stream_info@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::RepeatedPtrField(google::protobuf::Arena*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_context_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_video_info_from_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_make_from_uri'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::StringPiece::LogFatalSizeTooBig(unsigned long, char const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_strdup'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_set_transmission'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedEnumParser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_uri_is_valid'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_abilities_list_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_exit'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_label'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_range_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::TextFormat::PrintToString(google::protobuf::Message const&, std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> >*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_value_get_object'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFWriteScanline@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_scale_set_digits'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_pad_peer_query_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<bool>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::MessageLite::ParseFromIstream(std::istream*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::internal::allocate_child_proxy::allocate(unsigned long) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_set_filter'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_CreateCompress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_interlace_handling@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFRGBAImageOK@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_set_iso_speed'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_choice'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_read_frame@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::FieldSize(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `_gst_debug_min'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_container_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::ArenaImpl::AddCleanup(void*, void (*)(void*))'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_free_context@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::MessageLite::SerializeWithCachedSizesToArray(unsigned char*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_move'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Channel::Channel(Imf_2_5::PixelType, int, int, bool)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_capture'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_default_get_format@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwframe_ctx_init@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::ChannelList::insert(char const*, Imf_2_5::Channel const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::FrameBuffer::begin()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_write_info@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_set_seek_function'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_register_all@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_camera_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_palette_to_rgb@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::FieldDescriptor::kCppTypeToName'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_sample_get_buffer'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALColorTable::GetColorEntry(int) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_image_destroy'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_destroy_read_struct@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::EpsCopyOutputStream::WriteRawFallback(void const*, int, unsigned char*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::RepeatedPtrFieldBase::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_main_loop_run'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_start_compress'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_free@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_read_update_info@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwframe_get_buffer@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned int>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_range'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_guess_sample_aspect_ratio@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_thread_self'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_allocated_width'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_context_set_status_func'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_set_skip_function'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALDataset::GetRasterXSize()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_set_default_encoder_parameters'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_main_loop_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_create_compress'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_mini_object_is_writable'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_new_stream@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::interface7::internal::task_arena_base::internal_current_slot()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::WireFormatLite::VerifyUtf8String(char const*, int, google::protobuf::internal::WireFormatLite::Operation, char const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwframe_constraints_free@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_capture_get_fileno'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_version'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_structure_get_int'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_events_pending'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<float>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwdevice_ctx_create_derived@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_label_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_src_set_stream_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_iterator_free'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_cond_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFReadDirectory@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_resync_to_restart@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_translate_coordinates'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_port_info_list_free@LIBGPHOTO2_5_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `vtable for google::protobuf::internal::MapFieldBase'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_debayer_frames'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFIsTiled@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_frame_unref@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::WireFormatLite::UInt64Size(google::protobuf::RepeatedField<unsigned long> const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALGetDataTypeName'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALRasterBand::GetYSize()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::~RepeatedPtrField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_iterator_next'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_set_title'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::PixelFormat::GetScalarType() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_default_create'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<long>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_bgr@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_autodetect'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_buffer_unref@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_container_add'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::LogMessage::operator<<(std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_write_trailer@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_pipeline_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::InputFile::readPixels(int, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_encoding_video_profile_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_structure_remove_field'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::ReadTagFallback(char const*, unsigned int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_packet_rescale_ts@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Chromaticities::Chromaticities(Imath_2_5::Vec2<float> const&, Imath_2_5::Vec2<float> const&, Imath_2_5::Vec2<float> const&, Imath_2_5::Vec2<float> const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_create_default_file_stream'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_bsf_get_by_name@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_allocation'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_box_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_filter_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_free'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::ReflectionOps::Merge(google::protobuf::Message const&, google::protobuf::Message*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_signal_connect_data'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_vbox_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::TextFormat::Parser::~Parser()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedInt64Parser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::FieldDescriptor::kTypeToName'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_set_error_handler'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::Bitmap::GetBufferLength() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_file_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_get_size'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_send_frame@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::RepeatedPtrField(google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > > const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_get_hw_config@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALColorTable::GetPaletteInterpretation() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_file_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_buffer_ref@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_debug_bin_to_dot_file'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::IstreamInputStream::IstreamInputStream(std::istream*, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_dict_get@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_get_bus'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_new_simple'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_destroy'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::Reader::SetFileName(char const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::Clear()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_box_pack_start'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_set_current_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_set_changed'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_base_sink_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<int> const& google::protobuf::Reflection::GetRepeatedFieldInternal<int>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_accelerator_get_default_mod_mask'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_visual'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::EpsCopyOutputStream::WriteStringOutline(unsigned int, std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > const&, unsigned char*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_destroy_codec'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_bsf_free@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_get_all'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::CopyingInputStreamAdaptor::~CopyingInputStreamAdaptor()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_window_get_width'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_abilities_list_free'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_add_events'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_set_operation_mode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_set_emit_signals'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_iterator_resync'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_box_pack_end'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetUInt32(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_range_set_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_init_check'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bin_iterate_recurse'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::Bitmap::GetDimensions() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_codec_is_decoder@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_open_input@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_set_default_decoder_parameters'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_IHDR@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_deinterlace_stereo_frames'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_lockmgr_register@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::begin() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_message_parse_stream_status'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_mutex_lock'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::CodedInputStream::SetTotalBytesLimit(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_packet_alloc@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_get_readonly'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::interface7::internal::task_arena_base::internal_execute(tbb::interface7::internal::delegate_base&) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedInt32Parser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `gzrewind'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwframe_ctx_create_derived@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_list_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::interface7::internal::task_arena_base::internal_terminate()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_main_iteration_do'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_parse_launch'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_capture_dequeue'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_thread_yield'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::task::note_affinity(unsigned short)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::ImageReader::ImageReader()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_set_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_free'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_get_color_coding_from_video_mode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_destroy_write_struct@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `typeinfo for google::protobuf::Message'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_capture_is_frame_corrupt'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_expand_gray_1_2_4_to_8@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bin_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_read_scanlines@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::HasField(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_scale_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_window_move_resize'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_context_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_object_set'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_get_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::InitSCCImpl(google::protobuf::internal::SCCInfoBase*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::VerifyVersion(int, int, char const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_get_eXIf_1@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_mutex_unlock'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::EpsCopyInputStream::ReadStringFallback(char const*, int, std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> >*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPEncodeBGR'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::task_group_context::~task_group_context()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_bsf_send_packet@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::InputFile::setFrameBuffer(Imf_2_5::FrameBuffer const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetUnknownFields(google::protobuf::Message const&) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_object_get'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALClose'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_get_filename'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_fixate'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_bsf_alloc@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetEnum(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_dialog_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_mutex_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_count_choices'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_quality_scaling@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_range_get_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::Mutable(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_buffer_new_allocate'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_mini_object_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Header::dataWindow() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_setup_encoder'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_abilities_list_lookup_model'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_message_parse_error'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_rgb_to_gray@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::RepeatedPtrFieldBase::CloseGap(int, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedUInt64Parser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Header::compression()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_set_mode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::OutputFile::setFrameBuffer(Imf_2_5::FrameBuffer const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_calc_output_dimensions@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_get_valid@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_longjmp_fn@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_create_info_struct@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::InputFile::header() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_port_info_list_new@LIBGPHOTO2_5_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_convert_frames'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::MutableRawRepeatedString(google::protobuf::Message*, google::protobuf::FieldDescriptor const*, bool) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::WireFormatLite::Int32Size(google::protobuf::RepeatedField<int> const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_type_check_instance_is_a'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_log_set_level@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_from_string'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::globalThreadCount()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPFree'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_widget_set_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_set_absolute_control'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_image_create'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetInt32(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_set_read_function'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::UnknownFieldSet::MergeFrom(google::protobuf::UnknownFieldSet const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_file_get'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Slice::Slice(Imf_2_5::PixelType, char*, unsigned long, unsigned long, int, int, double, bool, bool)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_image_get_buffer_size@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::MapFieldBase::SyncRepeatedFieldWithMapNoLock() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFReadEncodedTile@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::MapFieldBase::SyncMapWithRepeatedField() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_open2@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_codec_is_encoder@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_whitebalance_set_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFClose@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<bool>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `_gst_fraction_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_start_decompress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_object_ref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_guess_format@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::ChannelList::findChannel(char const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::FrameBuffer::insert(char const*, Imf_2_5::Slice const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_feature_set_power'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Header::~Header()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::LogFinisher::operator=(google::protobuf::internal::LogMessage&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_image_fill_arrays@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_clear_error'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::SetCachedSize(int) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `_gst_caps_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_can_intersect'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_set_port_info'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_camera_free_list'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_port_info_list_lookup_path@LIBGPHOTO2_5_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_riff_create_video_caps'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::EpsCopyOutputStream::WriteStringMaybeAliasedOutline(unsigned int, std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > const&, unsigned char*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_tRNS_to_alpha@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_main_iteration'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_set_resizable'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Arena::AllocateAlignedNoHook(unsigned long)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_dialog_run'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::UnknownFieldSet::ClearFallback()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::CodedInputStream::~CodedInputStream()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `gzopen'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_destroy_compress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::task_group_context::init()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bus_pop'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_dialog_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::size() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPEncodeLosslessBGR'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_realized'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_end_compress'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_toplevel'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bin_add_many'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::MergeFrom(google::protobuf::Message const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_port_info_list_load@LIBGPHOTO2_5_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedUInt32Parser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_bsf_receive_packet@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `sws_getCachedContext@LIBSWSCALE_5'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_codec_get_tag@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_capture_enqueue'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_show'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwdevice_get_hwframe_constraints@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_object_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_get_structure'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedDoubleParser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_src_end_of_stream'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::SpaceUsedLong() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_seek_simple'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwdevice_ctx_create@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_strip_16@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_codec_iterate@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::IstreamInputStream::CopyingIstreamInputStream::~CopyingIstreamInputStream()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Header::channels() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_mini_object_make_writable'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_result_as_string'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedFloatParser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_log_set_callback@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_opt_set@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::VarintParseSlow32(char const*, unsigned int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_stream_destroy'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_unfullscreen'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::Bitmap::GetNumberOfDimensions() const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::EpsCopyOutputStream::EnsureSpaceFallback(unsigned char*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_codec_get_id@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetFloat(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_context_set_error_func'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avformat_write_header@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::internal::allocate_root_with_context_proxy::free(tbb::task&) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::LogMessage::LogMessage(google::protobuf::LogLevel, char const*, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_create_decompress'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_parameters_copy@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetString[abi:cxx11](google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPDecodeBGRInto'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::ShutdownProtobufLibrary()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_filter_set_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::RepeatedPtrFieldBase::InternalExtend(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_simple_progression@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFWriteEncodedStrip@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_window_set_user_data'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_pix_fmt_to_codec_tag@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_scale_set_draw_value'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_set_framerate'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::NameOfEnum[abi:cxx11](google::protobuf::EnumDescriptor const*, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `cairo_paint'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bus_timed_pop_filtered'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::LogMessage::operator<<(char const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_src_push_buffer'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwframe_ctx_alloc@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_capture_setup'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_write_fn@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::OutputFile::writePixels(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_get_title'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_abilities_list_get_abilities'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::PackedBoolParser(void*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetMessage(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*, google::protobuf::MessageFactory*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_mallocz@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_destroy_decompress@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_set_abilities'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_init_check'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::MergeFrom(google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > > const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_set_config'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::FieldDescriptor::kTypeToCppTypeMap'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_file_get_data_and_size'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::Header::Header(int, int, float, Imath_2_5::Vec2<float> const&, float, Imf_2_5::LineOrder, Imf_2_5::Compression)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `gzclose'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_stdio_src@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_file_chooser_set_do_overwrite_confirmation'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `gzgets'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Message::CopyFrom(google::protobuf::Message const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_write_end@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_decode'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_factory_make'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALDataset::GetRasterBand(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_packing@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<int>::Add(int const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_element_get_static_pad'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<double> const& google::protobuf::Reflection::GetRepeatedFieldInternal<double>(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_read_info@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_get_control_registers'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_read_image@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::AddDescriptors(google::protobuf::internal::DescriptorTable const*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::InputFile::InputFile(char const*, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_find_input_format@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_cond_timed_wait'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetBool(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFGetField@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::LogMessage::~LogMessage()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_dict_free@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_object_ref_sink'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_default_qtables@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_hbox_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::ImageReader::Read()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `TIFFOpen@LIBTIFF_4.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_set_style'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `dc1394_video_get_supported_modes'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<int>::~RepeatedField()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `tbb::internal::allocate_root_with_context_proxy::allocate(unsigned long) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_encoding_container_profile_new'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `gdcm::Bitmap::GetBuffer(char*) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bin_iterate_elements'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_structure_get_string'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_allocated_height'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_value_unset'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_read_end@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_port_info_list_get_info@LIBGPHOTO2_5_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_is_missing_plugin_message'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_get_hw_frames_parameters@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_list_count'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_setup_decoder'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwdevice_get_type_name@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::Reflection::GetRepeatedMessage(google::protobuf::Message const&, google::protobuf::FieldDescriptor const*, int) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_get_events'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `jpeg_write_scanlines@LIBJPEG_8.0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_fullscreen'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<unsigned int>::Add(unsigned int const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_type_check_class_cast'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `WebPGetFeaturesInternal'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::DeleteSubrange(int, int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedField<long>::Reserve(int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_encoding_container_profile_add_profile'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_core.so.4.5.4d: undefined reference to `gzputs'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `g_main_loop_unref'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::io::CodedInputStream::default_recursion_limit_'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_bin_iterate_sources'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `opj_set_warning_handler'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `Imf_2_5::chromaticities(Imf_2_5::Header const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_read_fn@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_hscale_new_with_range'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avio_close@LIBAVFORMAT_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_get_tRNS@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_list_get_name'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_compression_level@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALRasterBand::GetRasterDataType()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gdk_cairo_set_source_pixbuf'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_swap@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::InlineGreedyStringParser(std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> >*, char const*, google::protobuf::internal::ParseContext*)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_get_max_buffers'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_init_io@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `png_set_strip_alpha@PNG16_0'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_widget_set_realized'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::VarintParseSlow64(char const*, unsigned int)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_style_set_background'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_cond_wait'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_src_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `gtk_window_get_type'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gp_camera_init'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_frame_free@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_imgcodecs.so.4.5.4d: undefined reference to `GDALRasterBand::GetXSize()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_app_sink_pull_sample'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_bsf_init@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_highgui.so.4.5.4d: undefined reference to `g_source_remove'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_uri_get_protocol'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::Get(int) const'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_close@LIBAVCODEC_58'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `av_hwdevice_find_type_by_name@LIBAVUTIL_56'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::internal::WireFormatLite::Int64Size(google::protobuf::RepeatedField<long> const&)'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_iterator_foreach'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `gst_caps_set_simple'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_dnn.so.4.5.4d: undefined reference to `google::protobuf::RepeatedPtrField<std::__cxx11::basic_string<char, std::char_traits<char>, std::allocator<char> > >::RemoveLast()'
/home/ubuntu22/miniconda3/envs/robomasterc/bin/ld: /usr/lib/x86_64-linux-gnu/libopencv_videoio.so.4.5.4d: undefined reference to `avcodec_get_context_defaults3@LIBAVCODEC_58'
collect2: error: ld returned 1 exit status
gmake[2]: *** [src/CMakeFiles/sf2_main.dir/build.make:119：sf2_main] 错误 1
gmake[1]: *** [CMakeFiles/Makefile2:566：src/CMakeFiles/sf2_main.dir/all] 错误 2
gmake: *** [Makefile:91：all] 错误 2
优先检查这几件事：

- `GalaxySDK` 是否已正确安装
- 相机型号和配置文件是否匹配
- `/etc/Galaxy/cfg/log4cplus.properties`
- `/var/log/Galaxy/SDK.log` 是否可写

如果你接的是 `MER-131`，就不要用 `live_mer139.yaml`。

### 3. 串口打不开

当前 live 配置已经支持自动选口，但前提是设备真的已经枚举出来。

可以先检查：

```bash
ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
```

如果一个都没有，说明板子还没接上或者没被系统识别。

### 4. 程序打开了错误的摄像头

优先使用 `live_mer131.yaml` 或 `live_mer139.yaml`。这两份配置会强制 Daheng，不会悄悄退回到普通 USB 摄像头。

### 5. 权限不够

视频设备通常需要 `video` 组权限，串口通常需要 `dialout` 组权限。

```bash
sudo usermod -aG video $USER
sudo usermod -aG dialout $USER
```

重新登录后再试。

## 补充说明

- 主程序入口默认仍然是 `configs/default.yaml`
- 日常使用不建议直接依赖这个默认值，建议显式通过 `./run_sf2.sh [config]` 启动
- 如果你只是想确认主链路是否通，优先跑 `configs/test6_engine_headless.yaml`
- 如果你要在真机上快速起机，优先跑 `configs/live_mer131.yaml` 或 `configs/live_mer139.yaml`

## 许可证

本仓库根目录已提供 [LICENSE](LICENSE)，当前采用 `MIT License`。

注意：

- 该许可证适用于仓库中的项目自有内容
- `third_party/serial` 等第三方代码仍保留其各自原有许可证声明，不能被根目录 `LICENSE` 覆盖
