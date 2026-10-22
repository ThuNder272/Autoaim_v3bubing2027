# 移交：Autoaim_workv3 / V3-lite 实机跟踪

把下面整段交给下一个智能体。仓库是 `/home/ubuntu22/Astra/Autoaim_workv3`。不要用 `specfic_fire1` 的飞书路线图。

## 2026-10-14 更新：目标侧 temp_lost 预测瞄准已实现；NX 地址已变

- 首次带姿态宽限的实机 trace（2026-10-14 20:59）确认 `POSE_GRACE` 生效、16°→14° 回拉消失；剩余 pitch 问题是目标侧：丢检出期间 aim 被 `no_observation` 等门砍掉，指令在目标角与当前姿态间打方波（`target_valid` 翻转 804 次，pitch 指令阶跃 p95 20°）。
- 已实现（测试先行，CTest 26/26）：`auto_aim_bridge.cpp` 在 tracker `temp_lost` 且无新观测时继续下发 EKF 预测瞄准（`aim_source="predicted"`）；`V3CommandSnapshot::fire_inhibited` 让发布器在预测瞄准期间双压 FIRE（发送位+锁存）；窗口由 `max_temp_lost_count`（默认 8 帧）限定，tracker 真 `lost` 行为不变。`no_observation` 不再是 block reason；`detection_delta_gate` 单帧门抖本轮未动。
- 下次实机 trace 验证点：`aim_source` 出现 `predicted` 聚集、`target_valid` 翻转数（原 804）、pitch 指令 >4° 阶跃数（原 231）、切入 TRACK 时 pitch 误差 >5° 次数（原 16）。电控遥测帧全程缺失（`v3_telemetry_valid` 全 0），需要电控侧开启才能看输出/饱和。
- **NX 当前地址 `10.153.243.190`**（用户说明非长期地址；`10.153.114.44` 已无路由）。最新 `build/sf2_main`：2026-10-14 21:33:27，BuildID `e017c61e…`，探针在位，未启动。
- **回退版 autoaim_v3.00 已就位**（用于 A/B 排除代码变量）：本地 `/home/ubuntu22/Astra/autoaim_v3.00` 与 NX `/home/nvidia/autoaim_v3.00` 均为回退掉 10-14 temp_lost 预测瞄准后的源码（保留 10-13 姿态宽限，即 20:59 正常通信的 e89288 等价源码；四个源文件哈希逐一核对）。NX 侧 `build/sf2_main`（23:57:33）+ `sf2_trt_probe` 已编好，未启动。**坑（两个都要带）：全新配置构建目录必须 (a) 设 `GALAXYSDK_ROOT=/home/nvidia/daheng_sdk/runtime_unpack`，否则相机打不开即退；(b) 显式 `-DTENSORRT_INCLUDE_DIR=/usr/include/aarch64-linux-gnu`，否则 find 会优先选 `.local_tensorrt/include` 的企业版头文件、与系统 libnvinfer 8.6 ABI 不匹配，探针在 `createExecutionContext` 处 SIGSEGV。两者在主目录老 build/ 缓存里都恰好是对的，所以只在全新构建目录暴露。trace 落在 `/home/nvidia/autoaim_v3.00/build/live_mer139_v3_lite_trace.csv`。
- **串口换口后又换回**：排障期间曾把 `serial.port` 改为 `/dev/ttyTHS2`（SHA `b7b88789…`），用户把线挪回 ttyTHS1 后配置已改回 `/dev/ttyTHS1`，SHA 恢复原值 `c1d858804fbaa32870be62f46fd702f7259a84d4a302e40ceec211e13b98714a`，协议/波特率/帧格式全程未动。回到 ttyTHS1 意味着重启后仍需 `sudo chmod a+rw /dev/ttyTHS1`。截至 23:30 两个口物理层均无字节（电控未发数或线缆问题），待机器人侧修复；带数热身跑通后按上文四个指标验证 temp-lost 预测瞄准。

## 2026-10-13 晚间更新：40 ms 宽限已批准并实现

用户已批准该方案，且已按「先补测试再改」完成，勿重做。要点：

- `V3CommandPublisher::hold_last_aim()`：帧姿态短暂不可用而 POSE 流仍新鲜（`usable_state` 为真）时改调它，保留上一份有效瞄准角继续下发（`TARGET_VALID=1`），期间 `FIRE=0`；宽限锚定在上一份有效瞄准的年龄（默认 `serial.aim_grace_timeout_ms: 40`，live yaml 未改、其 SHA 仍有效），重复请求不能延长，过期后首个发布周期惰性硬清并回退现状（回填当前姿态、`TARGET_VALID=0`）。POSE 流失效、epoch/时钟代数变化仍立即 `clear()`。
- 顺带修复 `wire_identity` 漏填 `pose_epoch` 导致身份恒空、每次 `update()` 重置火控就绪的隐性 bug。
- 新增 `tests/test_v3_command_publisher.cpp`（PTY 驱动，5 例，含变异验证）；本地 CTest 26/26。
- NX 已增量重编 `build/sf2_main`：ARM aarch64，2026-10-13 22:49:48，BuildID `e89288090c75f4f3cff70d75c1e50ebb3ab0b7b2`；`sf2_trt_probe` 未动仍在；程序未启动。下文「若用户批准再改」一节的内容已完成。

## 现在停在哪

用户要去掉「一不对齐就撤销目标」，让跟踪平滑。40 ms 宽限方案已经讲过，用户没有批准，代码没改。

上一步只做了对照，结论如下，不要再重查两个参考仓库：

- RPS26：漏检先进 `TEMP_LOST`，按秒累计，前哨站约 0.3 s 才 `LOST`。这段时间 `tracking=true`，下发的是滤波器预测角，不是云台当前角。
- 同济：漏检进 `temp_lost`，普通目标约 15 帧、前哨站约 75 帧才 `lost`。没丢失就继续 `predict` 后下发，`control` 保持真。真丢失才 `control=false`，角度填 0，不是云台当前角。帧间隔超过 0.1 s 会直接丢失。
- 我们的跟踪器已有 `max_temp_lost_count: 8`。16° 跳到 14° 不是这个计数器。姿态对不上时运行时立刻 `clear()` 瞄准快照，发布器把 yaw/pitch 填成云台当前姿态，同时 `TARGET_VALID` 1→0。电控若仍跟随角度字段，就会从目标角被拉回当前姿态。

值得抄的只有一件事：短暂异常期间继续发上一份有效瞄准角，不要改成云台当前角。不要把窗口拉到 150–300 ms，也不要在姿态已经不可用时长期维持 `TARGET_VALID=1`。

未批准、未实现的方案：姿态短暂不可用时保留最近一份有效瞄准，最多 40 ms；这段时间 `FIRE=0`。跟踪器真正丢失、姿态失效、epoch 变化、间隔过长，仍然清有效位。用户明确说可以做之前，不要写这段代码。

## 不要做

- 不要恢复完整 V3，不要改电控固件，不要自动启动机器人，不要开火。
- 不要永久禁止 `TARGET_VALID=0`。
- 协议只能是 `absolute_inertial_v3_lite_v1`。`SCAN=4` 必须和 FAULT、HOLD 分开。模式 5 及以上仍非法。
- 线协议 pitch 是上正下负。内部 `pitch_down_rad` 向下为正，编码时取负：`angle_to_centidegrees(-command.pitch_down_rad, ...)`。不要再翻一次。
- 下发 yaw 只由 `runtime.invert_yaw` 决定。实机配置已经改成 `false`，这是用户确认的方向。不要再改 pose yaw，不要动 pitch 符号。
- 不要用 `run_sf2.sh`。
- 同步 NX 时保留 `assets/`、引擎和 ARM `build/`。若必须 `cmake --build build --clean-first`，之后单独编 `sf2_trt_probe`，否则启动会报 TensorRT probe binary not found。`sf2_main` 不带上这个探针。
- rsync 若只更 `.cpp`、头文件时间戳更旧，增量编译会混 ABI。上次症状是合法 POSE 全被记成 `invalid_pose`。干净重建，或让头文件时间戳新于依赖它的对象文件。

## 实机

- NX：`nvidia@10.153.114.44`，树 `/home/nvidia/Autoaim_workv3`。SSH 需要 `StrictHostKeyChecking=accept-new`。网络会超时，失败就重试。
- 启动：

```bash
cd /home/nvidia/Autoaim_workv3
sudo chmod a+rw /dev/ttyTHS1
export LD_LIBRARY_PATH=/home/nvidia/daheng_sdk/runtime_unpack/Galaxy_camera/lib/armv8${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority \
./build/sf2_main configs/live_mer139_v3_lite.yaml
```

- 配置：敌方蓝，`serial.control_enable: true`，`fire.enabled: false`，`runtime.invert_yaw: false`，`invert_pitch: false`，引擎 `assets/rm4pt_best_nx_local.engine`。
- 配置 SHA-256：`c1d858804fbaa32870be62f46fd702f7259a84d4a302e40ceec211e13b98714a`，本机和 NX 一致。改配置不用重编译。
- 协议文档：`docs/视觉电控_V3-lite通讯协议_v1.md`。SHA-256 `7018e1eb083e7d35cda3b473f457d3ee30981d6ac8b4519acc53ba9f8586cd0d`。不要发送 `/home/ubuntu22/Astra/视觉电控_V3-lite通讯协议_v1.md`，那份仍写向下为正。
- 最近干净二进制：ARM aarch64，2026-10-13 21:16:53，BuildID `fe066cfa40735347d1e0b698911d6bf61321c9a3`。之后只改了 yaml，没有再链接 `sf2_main`。
- 引擎 SHA-256 `ad80df0549817270a11026aba8cdaa6df7ed6c08c38a8603dcdd26abf8dfe9c6`，20346900 字节，输入 `[1,3,640,640]`，输出 `[1,25200,49]`，探针结果 `ok`。
- 线：115200 8N1，SOF `A5 5A`，小端，CRC-16/CCITT-FALSE 覆盖 `frame[2:size-2]`。COMMAND `0x01`/18B，SYNC_REQUEST `0x02`/10B，POSE `0x81`/24B，SYNC_RESPONSE `0x83`/18B。模式 0 MANUAL_IDLE、1 HOLD、2 TRACK、3 FAULT、4 SCAN。`ZERO_READY=0x02` 是电控到视觉的 POSE 状态，不是 COMMAND 字段。命令新鲜 50 ms，断连 150 ms，丢失后扫描 500 ms。

## 16°→14° 的代码位置

- `app/runtime.cpp`：姿态不可用时 `v3_publisher_->clear()`。
- `app/v3_command_publisher.cpp`：没有有效目标快照时，若姿态仍新鲜，用当前云台 yaw/pitch 填参考角，并 `target_valid=false`。
- `app/v3_tracking_session.cpp`：`v3_pose_pending` / `v3_pose_unavailable`。快照超时默认 100 ms，状态超时 50 ms，发布周期 10 ms。
- `io/gimbal_v3_lite_link.cpp`：epoch 和 `sample_time_ec_us` 都相同的 POSE 当重复帧丢掉。
- 最近轨迹：`/home/nvidia/Autoaim_workv3/build/live_mer139_v3_lite_trace.csv`，2026-10-13 21:52:40。`v3_link_state_frames_total=5134`，`v3_link_duplicate_state_frames_total=6234`，CRC 0。11163 条命令里 valid=1 有 7629，valid=0 有 3534，`TARGET_VALID` 翻转 220 次。例子：seq 5101 yaw 16.514° valid=1，seq 5102 yaw 14.003° valid=0，原因 `v3_pose_pending`。

画面抖不是卡方门。跟踪器默认 `association_mode=score`，`assoc_gate_chi2=13.277` 只在 `mahalanobis` 模式使用。实机轨迹 `assoc_d2` 和 `assoc_gate_pass` 全是 0。抖动来自 PnP/瞄准框跳动，再加上有效位闪烁。

## 已完成、不要重做

- SCAN=4 可编解码，开火仍只允许 TRACK。本地当时 CTest 25/25。
- pitch 线协议上正下负。旧 NX 二进制没有取负，那是「目标在上、云台往下」的原因。源码和 ARM 二进制已同步并干净重建。
- 旧轨迹里 `ZERO_READY` 实际是 1。电控界面显示 0 是电控侧解析问题。
- 没有预测框、yaw/pitch 为 0：先是 ABI 混用，后是干净重建删掉 `sf2_trt_probe`。两处都已修好。
- 用户确认「目标在左、云台向右」后，只把实机 yaml 的 `invert_yaw` 改成 `false`，并同步到 NX。

## 若用户批准再改

先补测试，再改 `clear()` 与保持角替换。宽限内保持上一份有效瞄准角，`FIRE=0`。真丢失、坏姿态、epoch 变化、超时仍清有效位。改完跑相关 CTest。同步源码到 NX 后编译 `sf2_main`；若用了 `--clean-first`，再编 `sf2_trt_probe`。不要启动程序。更新 `progress.md` 并同步到 NX。

重复 POSE 时间戳、马氏距离 A/B、PnP 野值，都还没做，也不是当前任务。当前只处理撤销目标造成的角度回跳。
