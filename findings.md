# Findings & Decisions

## Requirements

- Build a completely separate project at `/home/ubuntu22/Astra/Autoaim_workv3`.
- Follow the approved visual-to-EC v3 protocol before implementing business logic.
- Use local inertial `aim_world` absolute yaw/pitch instead of final-stage pixel-relative commands.
- Preserve the old project and retain an explicit legacy fallback during migration.
- Implement and validate RPS-style absolute-angle following before enabling Tongji-style velocity and acceleration feedforward.
- Diagnose execution insufficiency and pitch drift using reference/actual/error/output telemetry rather than inferred HTML plots.

## Research Findings

- The current vision project already has timestamped pose history, quaternion interpolation, camera-to-gimbal/world transforms, and an aimer, but the final bridge replaces the world result with detection-first pixel-relative commands.
- The current target filter was changed to gimbal-frame state and applies gimbal self-motion; long-term v3 tracking must be in `aim_world`.
- Tongji tracks in a world/inertial frame and transmits absolute yaw/pitch plus angular velocity and acceleration.
- RPS uses a local inertial `odom_aim` frame and transmits absolute yaw/pitch without derivative feedforward.
- The EC source has quaternion-producing IMU code, but the current PC telemetry path sends invalid/zero quaternion fields and reports motor-derived yaw/pitch.
- Current EC behavior includes coarse yaw processing and command/output semantics that can explain partial execution; v3 requires explicit reference, actual, error, and output telemetry.
- v2 is a CMake 3.16/C++20 project with focused static libraries (`sf2_protocol`, `sf2_auto_aim`, `sf2_io`, `sf2_tracking`, `sf2_app`) and opt-in GoogleTest through `SF2_BUILD_TESTS`.
- Existing v2 tests already cover UART encode/decode, stream parsing, PTY transport, command policy, diagnostics, pose lifecycle, gimbal-frame EKF, pixel-center behavior, and firing. The v3 plan can replace or extend these boundaries instead of inventing a second test framework.
- The final relative-command bypass is specifically in `tracking/auto_aim_bridge.cpp`, where `pixel_to_look_rad()` feeds `look_to_relative_command_deg()`.
- `tasks/auto_aim/solver.cpp` already computes both `xyz_in_gimbal` and `xyz_in_world`; `tasks/auto_aim/target.cpp` currently initializes and gates using `xyz_in_gimbal`.
- The EC project is an STM32F407/FreeRTOS Makefile project. Its main relevant boundaries are `Library/Src/UART_miniPC.c`, `App/Src/Gimbal.c`, `App/Src/Data.c`, `App/Src/INS.c`, and the matching headers.
- v2 `io::Command` only carries control/shoot/yaw/pitch and cannot represent epoch, reference time, derivatives, or protocol validity; v3 needs a new domain command type rather than extending the legacy packet ad hoc.
- `UartLink` already owns a background reader, stream parser, statistics, pose histories, SLERP interpolation, serial dumps, and a PTY test boundary. Those transport mechanics are reusable, but frame types, clock mapping, and pose sample timestamps must be replaced for v3.
- The current UART sender applies configurable yaw/pitch sign inversion and emits a 16-byte legacy armor packet. v3 must centralize the approved signs in protocol conversion and prevent a second hidden inversion layer.
- `AutoAimBridge` contains extensive pulse/dead-zone modulation and detection-first pixel servo state that compensates for the old actuator contract. These fields should remain only inside an explicit legacy strategy and must not affect `absolute_inertial_v3` output.
- `AimPoint` currently exposes yaw/pitch and ballistic data but no angular derivatives. A focused absolute reference generator should consume predicted world-space aim points and produce the v3 angle/rate/acceleration trajectory.
- In `Target`, initialization, observation noise, association, and update measurements are consistently gimbal-frame today. Converting only initialization would be incorrect; every `xyz/ypd/ypr` observation path must use one selected frame consistently.
- The EC legacy receiver has a 24-byte DMA buffer and scans for a packed 16-byte `0x43` structure with no CRC. A 48-byte v3 reference frame requires a larger DMA ring/accumulator and a byte-stream state machine; direct packed-struct `memcpy` must be kept only for explicit v1 mode.
- The EC currently concatenates feedback and latency frames for one DMA transmit. A v3 60-byte 100 Hz state frame occupies about 5.2 ms at 115200 8N1, so it fits, but transmit scheduling must reserve the 100 Hz state slot and only add 20 Hz telemetry when DMA is available.
- The existing latency frame deliberately sends zero quaternion fields with invalid flags, confirming that v2 pose fallback is not receiving usable EC attitude today.
- The EC has two possible attitude sources: a DM IMU parser capable of quaternion register `0x04`, and an onboard BMI088/IST8310 AHRS exposing `get_INS_quat_point()`, `get_INS_angle_point()`, and gyro data. The source rigidly attached to the gun must be bench-verified before v3 actuation.
- The onboard INS updates `INS_quat` and Euler angles from a nominal 1 ms AHRS step. Its mounting spin matrices already provide a location for sensor-to-board calibration, but a separate board-to-gun fixed rotation may still be required.
- The current `STEP_GIMBAL_AUTO_LOCK` treats visual commands as relative increments: pitch target is `motor_position + aim_pitch_deg`; yaw is rounded to an integer degree before a speed PID. This directly creates small-command quantization/dead-zone behavior and is incompatible with the v3 absolute-angle contract.
- Pitch auto-lock always commands DM MIT torque `+0.5` even when the visual pitch increment is zero. This can produce visible pitch lift despite a zero visual pitch field and must not exist as an unexplained constant in v3.
- The current auto-lock task includes unconditional delays of roughly 10 ms + 2 ms + 1 ms + 4 ms, making its effective control period around 17 ms rather than deterministic 100 Hz or faster. v3 needs a periodic controller driven by measured `dt`, while IMU requests and telemetry run independently.
- The yaw inner loop already has a usable motor-speed/current boundary (`DJ_124_ctrl_vel`), and pitch already exposes DM position/velocity/torque fields. The v3 controller can be inserted above those motor-specific outputs while preserving low-level CAN packing.
- Existing PID code omits explicit `dt` in integral/derivative calculations and lacks a reset/anti-windup interface for mode changes. A v3 controller module should own explicit timing, saturation, integrator reset, and telemetry rather than reusing `PID_Calc_INS` blindly.
- Current EC feedback in `Data_Task` is motor-derived: yaw encoder offset and DM pitch motor position. These remain useful as mechanical diagnostics/limits but cannot populate v3 inertial `yaw_actual` and `pitch_actual`.
- Both source trees are heavily dirty. The v3 bootstrap must snapshot the current working-tree files (the versions actually tested on the robot), not use `git archive HEAD`, and must record both source commit IDs plus status/diff manifests for provenance.
- The visual project is about 120 MB of runtime assets and test videos in addition to source. A truly separate runnable v3 should copy these assets once, while excluding generated build directories, CSV traces, session recordings, `.git`, and prior planning state.
- The firmware Makefile currently reaches outside its repository into `../chain_debug_nx`. The new firmware must either vendor the small required debug sources or remove that dependency after v3 telemetry is operational; it must not depend on the old session tree by relative path.
- Production visual configuration still requests 210 Hz relative commands, enables pulse/dead-zone workarounds, has multiple sign inversion switches, and prefers non-quaternion pose. v3 needs a clean profile with 100 Hz absolute-inertial protocol, valid quaternion required, and all pixel-pulse parameters isolated to legacy mode.
- The firmware auto-lock period and Data telemetry period are both delay-driven. v3 will separate a deterministic high-rate controller from 100 Hz state transmission and 20 Hz detailed telemetry.
- The ARM GCC cross-compiler is installed, so the implementation plan can require both host-side pure-C tests and a real STM32 firmware build at each firmware checkpoint.
- `chain_debug_nx` already demonstrates a practical host-test pattern for shared C protocol/parser sources, PTY integration, STM32 syntax checks, open-loop generation, and session logging. v3 should reuse this testing style, but vendor only reusable source/test ideas—not the 81 MB session/build archive.
- The new project can eliminate the firmware's `../chain_debug_nx` dependency by implementing v3 telemetry directly and, during migration, copying only any still-required `chain_debug.c/.h` and codec sources into `firmware/gimbal_ec_v3/Debug/`.
- Source provenance at plan time: visual HEAD `85afbd4d397b4d78f1e97202273f9b43fafa08af`; EC HEAD `e71705ad96a6d01f4e6ecea0f8cd6cfa9c721ea6`. Both must be treated as dirty working-tree snapshots, not clean commit exports.

## Target Project Structure

The v3 root keeps the existing visual CMake layout for low-risk reuse and adds these focused units:

```text
Autoaim_workv3/
├── shared/gimbal_protocol/
│   ├── gimbal_v3_wire.h/.c          # exact fields, LE codec, CRC, frame parser
│   └── golden_vectors.md            # cross-language byte fixtures
├── protocol/
│   └── gimbal_v3.hpp/.cpp           # C++ domain/wire conversion only
├── io/
│   ├── clock_sync_estimator.hpp/.cpp
│   └── gimbal_v3_link.hpp/.cpp      # serial thread, state history, PTY boundary
├── tracking/
│   └── absolute_aim_reference.hpp/.cpp
├── firmware/gimbal_ec_v3/           # snapshot of the current STM32 project
│   ├── App/Inc,V3... / App/Src/V3...# aim_world, mailbox, control, scheduling
│   └── tests/host/                   # HAL-free C tests for protocol/control
├── tests/                            # visual protocol, frame, trajectory, PTY tests
├── configs/live_mer139_v3.yaml       # absolute-v3 production profile
└── tools/v3_replay.py                # cross-side trace/replay checks
```

## Locked Interfaces

- Shared C wire layer:
  - `size_t gimbal_v3_encode_reference(uint8_t *out, size_t cap, const gimbal_v3_header_t *, const gimbal_v3_reference_t *)`
  - Corresponding encoders/decoders for state, telemetry, sync request, and sync response.
  - `bool gimbal_v3_parser_feed_byte(gimbal_v3_parser_t *, uint8_t, gimbal_v3_frame_t *)` with no allocation.
- Vision clock mapping:
  - `ClockSyncEstimator::add_exchange(t1_vision_us, t2_ec_us, t3_ec_us, t4_vision_us)`
  - `ClockSyncEstimator::vision_to_ec(vision_time_us)` returns `std::optional<uint32_t>`.
- Vision transport:
  - `GimbalV3Link::send(const GimbalReference &)`
  - `GimbalV3Link::pose_at(steady_clock::time_point)`
  - `GimbalV3Link::latest_state()` and `latest_telemetry()`.
- Tracking output:
  - One `protocol::GimbalReference` type stores validity, fire request, epoch, reference time, absolute yaw/pitch, rates, and accelerations in SI units from tracking through `GimbalV3Link`; there is no duplicate command DTO.
  - `TrackResult` keeps `legacy_command` and `std::optional<protocol::GimbalReference> absolute_reference` as distinct fields; configuration selects exactly one.
- EC attitude:
  - `v3_aim_world_update(sensor_quaternion, sensor_gyro, sample_time_us)` publishes a coherent gun-frame quaternion, yaw, pitch, and rates.
  - Re-zero increments `pose_epoch` and invalidates commands from older epochs.
- EC controller:
  - `v3_aim_control_step(reference, attitude, now_us, dt_s, limits, gains)` returns yaw rate/current request, pitch velocity/torque request, status flags, and telemetry.
  - Control runs at 500 Hz; UART command/state at 100 Hz; detailed telemetry at 20 Hz.

## Migration Configuration

- `serial.protocol: legacy_relative_v1 | absolute_inertial_v3`
- `auto_aim.tracking_frame: gimbal | aim_world`
- `absolute_inertial_v3` is valid only with `aim_world`.
- `legacy_relative_v1` is valid only with the legacy command strategy.
- Invalid pairings fail at startup with a clear configuration error; there is no automatic fallback.

## Technical Decisions

| Decision | Rationale |
|---|---|
| `aim_world`: x forward, y left, z up; yaw left-positive; pitch down-positive | Matches the approved protocol and current hardware-facing convention |
| Use fixed-point integers and explicit serialization | Removes packed-structure and raw-float ambiguity |
| EC owns `pose_epoch` and inertial zero | The attitude source must define the authoritative frame |
| Vision tracks and predicts in `aim_world` | Prevents camera/gimbal self-motion from entering target motion |
| EC uses attitude outer loop and rate/current inner loop | Separates absolute pointing from motor actuation and supports feedforward |
| Lost target latches current inertial attitude | Prevents stale trajectory continuation and zero-angle snapback |

## Issues Encountered

| Issue | Resolution |
|---|---|
| The exact gun-rigid quaternion source is not yet confirmed | Plan a bench validation task and fixed mounting transform before motor actuation |
| Both baselines contain uncommitted robot-tested changes | Snapshot the working trees and record provenance before any v3 edits |

## Resources

- `/home/ubuntu22/Astra/Autoaim_workv3/docs/superpowers/specs/2026-09-20-gimbal-v3-protocol-design.md`
- `/home/ubuntu22/Astra/AutoAim_work_v2`
- `/home/ubuntu22/Astra/2026-2027_RM/shaobing_gimbalchangeul2_copy`
- `/home/ubuntu22/Astra/reference/tongji_25_infantry`
- `/home/ubuntu22/Astra/reference/2026/auto_aim_rps26-master`

## Visual/Browser Findings

## 2026-09-27 NX Deployment Audit

- Local `configs/live_mer139.yaml` selects relative yaw position control; `configs/live_mer139_v3.yaml` selects `absolute_inertial_v3` and `aim_world` with `v3_control_enable: false` and `fire.enabled: false`.
- NX reachable at `10.153.167.151`, user `nvidia`; old `10.153.147.10` is unreachable.
- NX currently has `/home/nvidia/AutoAim_work_v2`, whose live MER-139 config selects relative yaw. The V3 config is absent there, and no `sf2_main` process was observed.
- NX v2 binary is ARM aarch64. The NX v2 working tree is dirty and must be left intact.
- NX also already has `/home/nvidia/Autoaim_workv3` at commit `68b9fba`, with an ARM `build/sf2_main` built on 2026-09-27. Key runtime/publisher/wire/config SHA-256 hashes match the local V3 tree. Its config keeps V3 control and fire disabled.
- The NX-local TensorRT engine existed only in the v2 asset directory; a symlink was created in the separate v3 directory, and `sf2_trt_probe` reported `ok` on one CUDA device.
- The 2026-09-27 V3 trace has 830 sent reference records over 8.09 s, all `CONTROL_ENABLE=0`, `FIRE_REQUEST=0`, `TARGET_VALID=0`, and yaw/pitch references zero. It records zero V3 state and telemetry frames, invalid clock sync, and no clean-shutdown marker. Shadow analyzer returns `pass: false`.
- Performance in that trace: median FPS 5.31; detector total 182.01 ms, preprocess 3.41 ms, forward 178.36 ms, postprocess 0.21 ms, tracking 0.04 ms. The missing V3 engine caused OpenCV CPU fallback. User requires V3 independence from V2; no V2 engine should be used.
- A separate agent launched `/usr/src/tensorrt/bin/trtexec --onnx=assets/rm4pt_best.onnx --saveEngine=assets/rm4pt_best_nx_local.engine.build --workspace=2048 --fp16` in the V3 directory. The user stopped that agent; the builder process remained active and CPU busy, with ONNX parsing complete.
- NX V3 CMake cache resolves TensorRT 8.6 and CUDA to ARM system paths (`/usr/include/aarch64-linux-gnu`, `/usr/lib/aarch64-linux-gnu`, `/usr/local/cuda/lib64`), so no x86 TensorRT bundle is linked in the NX build.
- TensorRT 8.6 `trtexec` has a default builder optimization level of 3. The V3 ONNX parse finished quickly; long CPU-bound engine tactic search continued for at least 12 minutes without new log lines.
- V3 detector now fails closed if its TensorRT backend/engine is unavailable or inference throws. The old behavior was reproduced in a failing test: it fell back to OpenCV and attempted to read the ONNX model. The fixed test passes.
- The default TensorRT optimization level 3 builder was interrupted after 25 minutes without an output. Optimization level 0 completed in 82.22 s and produced a 20,346,900-byte V3-local FP16 engine, SHA-256 `ad80df0549817270a11026aba8cdaa6df7ed6c08c38a8603dcdd26abf8dfe9c6`.
- NX `sf2_trt_probe` passed with one `1x3x640x640` input and one `1x25200x49` output. `sf2_detector_bench` logged `backend=tensorrt` and measured 73.759 FPS on a synthetic frame (50 iterations), forward 10.2402 ms.
- MER-139 camera plus TensorRT detection measured 70.1529 FPS over 100 frames, camera read 0.71106 ms, preprocess 3.04242 ms, forward 10.2867 ms, postprocess 0.206517 ms. This excludes tracking, display, and UART.
- NX engine `readlink -f` resolves inside `/home/nvidia/Autoaim_workv3/assets` and `stat` reports a regular file. `ldd build/sf2_main` shows no V2 path or missing library. Config remains `absolute_inertial_v3`, `aim_world`, control/fire disabled.
- A 300-frame full V3 runtime test used the real MER-139 camera and a PTY-only EC simulator (never opened `/dev/ttyTHS1`). Main exited 0 and wrote a complete trace; 475 simulator V3 state frames were received. After frame 50, effective camera timestamp rate was 68.54 FPS. The second and third 100-frame profiler windows reported 14.5832 and 14.5877 ms main-loop time, with ~13.54 ms detector time, ~0.038 ms tracking, and ~0.055 ms UART work. Display was disabled.
- The 444-row simulated full-loop trace has `max_control_enable=0`, `max_fire_request=0`, `final_state_frames=475`, and terminal `v3_trace_complete=1`.

- No browser or image evidence was used in this planning session.

## 2026-09-28 NX Low-FPS Diagnosis and Approved Direction

- Current SSH target from user: `nvidia@10.153.75.154`; old `.167.151` returned `No route to host`. NX lacks `rg`, so use available read-only fallback searches.
- Latest ended trace: 8,715 unique images over 387.407 s, mean FPS 22.452, detector 14.630 ms (forward 11.290), tracking 2.977, draw 2.356, loop 44.068 ms. Missing-pose frames have average 34.484 ms unaccounted remainder including the 30 ms wait and uninstrumented camera/GUI work, not a direct wait measurement.
- 2,286 images pose-blocked. Last 1,000 all detected two targets; 257 pose-blocked, 563 valid aim. Control-enable flags all zero. No live main process found when inspected.
- Accepted state median spacing 20.239 ms, max 161.504 ms; epoch changed 63 times (10 to 73). CRC/quaternion-invalid counters zero; decode-invalid reached 1,419. Flashed firmware root cause remains unconfirmed.
- Runtime synthetic epoch 0 on unavailable pose causes bridge tracker/aimer reset; recovery to real epoch resets again. Short same-epoch outages must not be treated as world changes.
- User clarified the symptom is identification during vertical swing and does not have flashed EC source. Yellow detection, red aim and control permission are separate stages.
- User approved cached nonblocking matching retaining safety checks, then requested NX synchronization. New written spec records local TDD, exact-file backups, ARM compilation, and no automatic real-robot restart/actuation.
- No visual implementation or remote mutation performed in this follow-up yet.
