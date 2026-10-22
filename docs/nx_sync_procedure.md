# NX 恢复后的代码同步手册

背景：2026-10-22 时 NX 故障，临时改为电脑（RTX 5060 Laptop）+ CH340 串口线直连 C 板测试。
本文记录两套版本的对应关系，以及 NX 修好回来后把电脑上改好的代码同步回
`/home/nvidia/Autoaim_workv3` 的标准步骤。

## 版本对应关系

| 版本 | 位置 | 标识 |
| --- | --- | --- |
| NX 上运行的版本 | NX `/home/nvidia/Autoaim_workv3` | git tag `nx-synced-20261014`（commit `5da31ce`），即 2026-10-14 21:33 在 NX 上重建 `build/sf2_main`（BuildID `e017c61e…`）时的源码 |
| 电脑测试版 | 电脑 `/home/ubuntu22/Astra/Autoaim_workv3` | 分支 `feature/absolute-inertial-v3` 最新提交（`5da31ce` 之后的所有提交） |

物理备份（2026-10-22，存于 `/home/ubuntu22/Astra/Autoaim_workv3_backups/`）：

- `Autoaim_workv3_git_bundle_20261022.bundle` — 全部 git 历史，可完整恢复仓库
- `Autoaim_workv3_nx_synced_20261014.tar.gz` — NX 版源码快照（git archive，不含引擎/模型）
- `Autoaim_workv3_pc_full_20261022.tar.gz` — 电脑测试版全量（含 assets 引擎/ONNX、`.local_tensorrt`，不含构建目录）

## 已知差异点（同步前必读）

1. **TensorRT 引擎不跨平台**：电脑用 `assets/rm4pt_best.engine`（x86 + RTX 5060），
   NX 用 NX 上构建的 `assets/rm4pt_best_nx_local.engine`。rsync 时不要覆盖 NX 的
   引擎文件；若丢失，在 NX 上按 `sentry139usage.md` 用 trtexec 从
   `assets/rm4pt_best.onnx` 重建。
2. **串口设备不同**：电脑测试配置 `configs/pc_live_mer139_v3_lite.yaml` 用
   `/dev/ttyUSB0`；NX 配置 `configs/live_mer139_v3_lite.yaml` 以实际接线为准
   （2026-10-14 深夜排障时 NX 上改成了 `/dev/ttyTHS2`，SHA `b7b8878…`；电脑仓库里
   这份文件是更早的 `/dev/ttyTHS1` 版本，SHA `c1d858…`——同步时先看 NX 上这份
   文件现在的内容，别用电脑版直接覆盖掉接线修正）。
3. **大恒 SDK 路径不同**：NX 用 `/home/nvidia/daheng_sdk/.../armv8` 的
   `LD_LIBRARY_PATH`；电脑的系统里已装 `/lib/libgxiapi.so`，无需设置。
4. 2026-10-14 排障结论：NX 两个 UART（ttyTHS1/2）双向都收不到字节，故障怀疑在
   电控发送侧或线缆。电脑直连 C 板的测试正是为了验证这一点；若电脑上
   `/dev/ttyUSB0` 也收不到 V3 状态，优先查 C 板固件是否为 V3-lite 协议
   （`docs/视觉电控_V3-lite通讯协议_v1.md`）及其供电。

## 电脑测试期间的规定

- 电脑上的一切修改都提交到 `feature/absolute-inertial-v3`（或从它切出的新分支），
  不要留未提交改动，NX 回来时按分支同步，不靠记忆改文件。
- 电脑专用配置只往 `configs/pc_live_mer139_v3_lite.yaml` 里改；
  `configs/live_mer139_v3_lite.yaml` 保持 NX 语义。
- 每次同步前先跑 `ctest --test-dir build-lite`（应 26/26）。

## NX 回来后的同步步骤

### 1. 先抢救 NX 现状（不要直接覆盖）

```bash
# 在 NX 上：备份整个运行目录，重点保住引擎和本地配置
ssh nvidia@<NX_IP> 'tar czf /tmp/nx_current_$(date +%Y%m%d).tar.gz \
  -C /home/nvidia Autoaim_workv3 --exclude "Autoaim_workv3/build*"'
scp nvidia@<NX_IP>:/tmp/nx_current_*.tar.gz /home/ubuntu22/Astra/Autoaim_workv3_backups/
# 对比 NX 上的 configs/live_mer139_v3_lite.yaml 与仓库版，确认串口端口（ttyTHS1/2）
```

### 2. 从电脑同步代码到 NX

```bash
# 电脑端：同步源码与配置，排除平台相关内容（NX IP 以实际为准，2026-10-14 时为 10.153.243.190）
rsync -av --delete \
  --exclude '.git/' \
  --exclude 'build*/' \
  --exclude '.local_tensorrt/' \
  --exclude 'assets/*.engine' \
  --exclude '__pycache__/' \
  /home/ubuntu22/Astra/Autoaim_workv3/ \
  nvidia@<NX_IP>:/home/nvidia/Autoaim_workv3/
```

说明：`assets/*.onnx` 会同步（平台无关）；NX 的引擎文件被排除不会被动；
`.local_tensorrt` 是电脑上的 x86 TensorRT，不能上 NX。

### 3. NX 端重建与验证

```bash
ssh nvidia@<NX_IP>
cd /home/nvidia/Autoaim_workv3

# 串口权限（仅 Permission denied 时需要；ttyTHS2 若为 root:dialout 则可跳过）
sudo chmod a+rw /dev/ttyTHS1   # 以实际端口为准

# 引擎（若 assets/rm4pt_best_nx_local.engine 缺失或 TensorRT 版本不匹配）
/usr/src/tensorrt/bin/trtexec \
  --onnx=assets/rm4pt_best.onnx \
  --saveEngine=assets/rm4pt_best_nx_local.engine.build \
  --workspace=2048 --fp16 --builderOptimizationLevel=0 --skipInference
./build/sf2_trt_probe assets/rm4pt_best_nx_local.engine.build
mv assets/rm4pt_best_nx_local.engine.build assets/rm4pt_best_nx_local.engine

# 重新编译
cmake --build build -j$(nproc)

# 启动前自检
./build/sf2_trt_probe assets/rm4pt_best_nx_local.engine
./build/sf2_detector_bench configs/live_mer139_v3_lite.yaml 50
export LD_LIBRARY_PATH=/home/nvidia/daheng_sdk/runtime_unpack/Galaxy_camera/lib/armv8${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}

# 确认配置：端口按实际接线，fire.enabled: false，control_enable 先保持现状
grep -E 'port:|control_enable:' configs/live_mer139_v3_lite.yaml
grep -A2 '^fire:' configs/live_mer139_v3_lite.yaml

# 启动
DISPLAY=:0 XAUTHORITY=/home/nvidia/.Xauthority \
  ./build/sf2_main configs/live_mer139_v3_lite.yaml
```

首次上电云台会动（`control_enable: true`），先架空再上电；物理安全条件见
`docs/tuning/v3-shadow-checklist.md`。
