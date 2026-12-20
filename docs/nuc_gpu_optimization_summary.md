# Autoaim_workv3 在无独显平台（Intel 核显 NUC）上的推理加速与低延迟流水线优化总结

> 本文档面向论文撰写与跨上下文交接，系统梳理了 `Autoaim_workv3` 从 **CPU 基准 8.5 fps（高延迟）** 优化至 **核显离线整链 99.3 fps / 真机带 X11 预览 66 fps** 的五层优化策略、工程实现与实测对比数据。

---

## 1. 问题背景与平台约束

- **系统链路**：大恒工业相机（`MER-139-210U3C`，640×640 `BayerRG8`，4 ms 曝光）→ 视觉检测（4 角点 + 颜色/编号分类）→ PnP 位姿解算 → CYR EKF 跟踪与弹道预测（`aim_world`）→ `gimbal_v3_lite` 串口下发。
- **硬件与部署约束**：
  - 原始工程在开发机（NVIDIA GPU）采用 TensorRT 后端，并在 `V3-lite` 协议下强制要求 TensorRT。
  - 实车计算单元为无独立显卡的 **Intel Iris Xe 核显 NUC**（PCI `a7a0`，宿主机 Ubuntu 22.04，glibc 2.35）。直接运行 OpenCV DNN CPU 推理时，单帧前向耗时达 **106.4 ms**，整链帧率仅 **8.5 fps**，无法满足高动态自瞄需求。
  - 由于 Intel Iris Xe 所需新版 `compute-runtime` 驱动依赖 `glibc >= 2.38`，宿主机无法直接升级运行；工程上采用 **Ubuntu 24.04 容器（`glibc 2.39`）+ `/dev/dri` 核显直通 + 大恒 `GalaxySDK` 宿主机挂载** 的部署方案。

---

## 2. 五层优化策略与实现细节

### 策略一：异构推理后端迁移（CPU → OpenVINO Runtime GPU + FP16 + 编译缓存）
- **实现位置**：`CMakeLists.txt`、`vision/CMakeLists.txt`、`vision/yolo_detector.hpp`、`vision/yolo_detector.cpp`（`OvRunner`、`try_load_openvino_runtime()`）。
- **核心做法**：
  1. 引入 `SF2_USE_OV_RUNTIME` 编译开关，将 `SF2_USE_OV_RUNTIME=1` 以 `PUBLIC` 方式传播给上游目标（避免 `sf2_vision` 与 `sf2_app` 之间因 `YoloDetector` 成员变量条件编译导致 ABI/ODR 内存布局错位）。
  2. 通过 `ov::Core` 读取模型、显式 `reshape` 为固定输入 `[1, 3, 640, 640]`，编译至 `GPU` 设备。
  3. 开启 `ov::cache_dir` 持久化核显编译内核缓存，减少冷启动耗时；配置 `ov::hint::inference_precision(ov::element::f16)`（实测确认 Iris Xe 核显下 OpenVINO GPU 默认即启用 FP16）。
- **实测收益**（同一 35 MB 模型 `rm4pt_best.onnx`，`test1.avi`）：
  - 单帧前向耗时由 OpenCV DNN CPU 的 **106.4 ms** 降至 **19.18 ms**（p50）；
  - 整链帧率由 **8.5 fps** 提升至 **44.7–46.0 fps**。

---

### 策略二：模型轻量化替代（35 MB ONNX → 2.8 MB OpenVINO IR）
- **问题分析**：经过与多校开源方案（同济 `tongji_25_infantry`、奇点 `QD_Vision2026`、`auto_aim_rps26`）对比，原 `rm4pt_best.onnx`（35 MB）参数量针对桌面/Jetson TensorRT 设计，成为 Iris Xe 核显的算力天花板。
- **核心做法**：
  1. 解除 `try_load_openvino_runtime()` 对 `.xml/.bin` OpenVINO IR 模型的屏蔽，使 `OvRunner` 统一支持 `.onnx` 与 `.xml`。
  2. 统一 `prepare_input()` 中的填充策略（`model_is_ir_` 时采用左上角零填充，ONNX 采用居中灰边 `114` 填充）以及 `parse_output()` 的 `parsed_as_ir` 解析分支，启用仓库内 2.8 MB 轻量 4 点检测模型 `assets/yolov5.xml`。
- **实测收益**（同视频 `test1.avi`，红方，`--enemy-color=red`）：
  - 单帧前向耗时 `detector_forward_ms`（p50）由 **19.18 ms** 降至 **8.83 ms**（**2.17× 加速**）；
  - 整链帧率由 **~45 fps** 提升至 **81.9 fps**（`loop_ms` 中位 **11.52 ms**）；
  - 检测检出率 **354/356 帧（99.4%）**，稳定跟踪 **335/356 帧（94.1%）**，未因模型轻量化造成明显精度退化。

---

### 策略三：计算图内预处理卸载（`ov::preprocess::PrePostProcessor`）
- **实现位置**：`vision/yolo_detector.cpp`（`OvRunner` 构造函数与 `prepare_input()`）。
- **核心做法**：
  - 传统流程在 CPU 上调用 `cv::dnn::blobFromImage` 完成 `uint8 → float32`、`BGR → RGB`、`/255.0` 归一化与 `NHWC → NCHW` 重排，带来额外逐像素浮点运算与内存拷贝。
  - 利用 OpenVINO `PrePostProcessor` 将上述变换直接编译进模型计算图输入端：CPU 侧仅需 `cv::resize` 生成连续 `CV_8UC3`（`NHWC BGR`）图像，直接零拷贝封装为 `ov::Tensor(ov::element::u8, {1, H, W, 3}, data)` 送入 GPU 融合执行。
- **实测收益**：预处理平均耗时 `detector_pre_ms` 由 **1.02 ms** 降至 **0.25 ms**（约 **4× 加速**）。

---

### 策略四：2 槽异步双缓冲流水线（`THROUGHPUT` + `start_async()`）
- **实现位置**：`vision/yolo_detector.hpp` / `vision/yolo_detector.cpp`（`AsyncTicket`、`submit_async()`、`wait_async()`）、`app/runtime.cpp`（`PendingAsyncFrame`）。
- **核心做法**：
  1. 以 `ov::hint::PerformanceMode::THROUGHPUT` 编译模型，在 `OvRunner` 中维护固定 **2 个推理请求槽位**（`kAsyncSlots = 2`，各自持有独立的 `ov::InferRequest` 与 `cv::Mat input_u8` 生命周期缓冲）。
  2. 在 `Runtime::run()` 主循环中采用双缓冲重叠调度：拿到第 $N+1$ 帧图像后立即调用 `submit_async()` 发起核显异步推理（`start_async()` 立即返回），随即调用 `wait_async()` 获取第 $N$ 帧结果并执行后处理、EKF 跟踪、串口参考发布与广播。
  3. **深度控制权衡**：不同于深队列异步（如 16 槽可能引入多帧排队延迟），严格限制在 **2 槽双缓冲**，在隐藏 CPU 取图/预处理/后处理/显示耗时的同时，避免引入额外的队列积压延迟。
- **实测收益**（同视频 `test1.avi` + `yolov5.xml`）：
  - 整圈循环平均耗时 `loop_ms` 由 **12.22 ms** 降至 **10.07 ms**（p50 **10.05 ms**）；
  - 整链帧率提升至 **99.3 fps**（检出 **306/308 = 99.4%**，跟踪 **295/308 = 95.8%**），端到端 `pipeline_latency_ms` 均值 **11.72 ms**。

---

### 策略五：采集端零积压与显示端降频解耦（消除真机延迟与渲染阻塞）
1. **大恒相机 SDK 队列排空（消除滞后延迟）**
   - **实现位置**：`io/daheng_camera.cpp`（`DahengCamera::read()`）。
   - **原因与做法**：`MER-139-210U3C` 在未限频模式下最高约 210 fps 向 SDK FIFO 队列推送图像，当消费端低于相机帧率时，单次 `GXDQBuf(..., 1000)` 总是取出队头最老的历史帧，导致视觉画面滞后数百毫秒。改进后在阻塞取到一帧后，立即循环调用非阻塞 `GXDQBuf(impl_->device, &newer, 0)` 排空队列中所有更早的缓冲帧并通过 `GXQBuf` 归还，仅保留最新有效帧，从源头消除采样积压延迟。
2. **调试窗口抽帧渲染（消除 X11 阻塞）**
   - **实现位置**：`app/runtime.hpp`、`app/runtime.cpp`（`runtime.display_stride`）。
   - **原因与做法**：Docker 环境下通过 X11 执行 `cv::imshow` + `cv::waitKey(1)` 每帧耗费约 7–8 ms（2 倍缩放时更甚）。新增 `display_stride` 配置（调试设为 `3`、`window_scale: 1.0`），确保图像采集、目标检测、EKF 跟踪与串口控制仍以全帧率运行，仅每隔 $N$ 帧执行一次叠加绘制与 X11 刷新；真机实测带窗口预览帧率从初始 ~33 fps 提升至 **66 fps**（正式上车设为 `show_window: false` 即可消除全部显示开销）。

---

## 3. 各阶段实测性能汇总表

| 优化阶段 | 推理后端与模型 | 预处理 `pre_ms` | 推理 `forward_ms` | 整圈 `loop_ms` | 实测帧率 | 说明 |
|---|---|---|---|---|---|---|
| 基线（CPU） | OpenCV DNN CPU + `rm4pt_best.onnx` (35 MB) | - | 106.40 ms (mean) | 117.20 ms (mean) | **8.5 fps** | 离线 `test1.avi` 无窗口 |
| 阶段 1（核显迁移） | OpenVINO GPU FP16 + `rm4pt_best.onnx` (35 MB) | ~1.2 ms | 19.18 ms (p50) | 21.75 ms (mean) | **44.7–46.0 fps** | 核显提速 ~5.5× |
| 阶段 2（轻量模型） | OpenVINO GPU FP16 + `yolov5.xml` (2.8 MB) | 1.02 ms (mean) | 8.83 ms (p50) | 12.22 ms (mean) | **81.9 fps** | 检出率 99.4% |
| 阶段 3+4（图内预处理 + 异步双缓冲） | OpenVINO GPU `PrePostProcessor` + 2-slot `THROUGHPUT` + `yolov5.xml` | **0.25 ms (mean)** | 10.10 ms (mean) | **10.07 ms (mean)** | **99.3 fps** | 检出率 99.4%，`pipeline_latency_ms` 11.72 ms |
| 真机实车（带窗口调试） | 同上 + 大恒队列排空 + `display_stride=3` | - | - | - | **66 fps** | 含 X11 实时画框预览（原开窗 33 fps） |
