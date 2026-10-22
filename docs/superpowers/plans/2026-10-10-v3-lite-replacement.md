# V3-lite v1 Communication Replacement Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the vision application's old V3 wire protocol with the 18/24/10/18-byte V3-lite v1 protocol while preserving AimWorld tracking, quaternion pose interpolation, EKF prediction, ballistics, and default fire inhibition.

**Architecture:** A small C wire codec owns fixed-frame parsing and CRC. A C++ protocol layer converts wire values to typed radians/quaternions. One serial link owns stream I/O, clock synchronization, pose history, ACK-aligned command sequencing, and freshness. The existing tracking pipeline consumes timestamped quaternion poses through protocol-independent AimWorld interfaces; the runtime has only one serial protocol and cannot transmit old V3 frames.

**Tech Stack:** C17 wire codec, C++20, Eigen, yaml-cpp, GoogleTest, PTY integration tests, CMake.

**Spec:** `/home/ubuntu22/Astra/视觉电控_V3-lite通讯协议_v1.md`

## Global Constraints

- Work only in `/home/ubuntu22/Astra/Autoaim_workv3`; do not modify the EC firmware tree.
- Preserve all unrelated uncommitted workspace changes.
- Remove the vision-side old V3 wire codec, link, publisher, config values, and old-protocol tests after V3-lite replacements pass.
- Keep `auto_aim.tracking_frame: aim_world`.
- Keep `fire.enabled: false`.
- Do not alter detector, PnP, camera calibration, EKF tuning, ballistics, motor PID, or mechanical limits.
- Use protocol name `absolute_inertial_v3_lite_v1`.
- Do not start the robot during implementation or verification.
- Do not synchronize to NX until local build and tests pass.
- Because the shared working tree is already heavily modified, do not create commits unless the user explicitly requests them; use focused diffs as review checkpoints.

---

### Task 1: Fixed V3-lite Wire Codec and Stream Parser

**Files:**
- Create: `shared/gimbal_protocol/gimbal_v3_lite_wire.h`
- Create: `shared/gimbal_protocol/gimbal_v3_lite_wire.c`
- Create: `tests/test_gimbal_v3_lite_wire.cpp`
- Create: `tests/test_gimbal_v3_lite_stream_parser.cpp`
- Modify: `CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Produces C structs for `0x01`, `0x81`, `0x02`, and `0x83`.
- Produces fixed constants `18`, `24`, `10`, and `18`.
- Produces `gimbal_v3_lite_crc16_ccitt_false`.
- Produces encode/decode functions and a byte-stream parser returning one complete validated frame.

- [ ] **Step 1: Write failing golden-vector tests**

  Assert exact bytes and CRC values from the spec:

  ```cpp
  EXPECT_EQ(encoded_command, bytes({
    0xA5,0x5A,0x01,0x0B,0x34,0x12,0x07,0x00,
    0x04,0x03,0x02,0x01,0xE8,0x03,0x0C,0xFE,0x9F,0x4E}));
  EXPECT_EQ(encoded_pose, bytes({
    0xA5,0x5A,0x81,0x02,0x0F,0x07,0x34,0x12,
    0x44,0x33,0x22,0x11,0x00,0x40,0x00,0x00,
    0x00,0x00,0x00,0x00,0x08,0x00,0x49,0x81}));
  ```

- [ ] **Step 2: Run tests and verify RED**

  Run:

  ```bash
  cmake -S . -B build-lite -DSF2_BUILD_TESTS=ON
  cmake --build build-lite -j2 --target test_gimbal_v3_lite_wire
  ```

  Expected: target/source missing.

- [ ] **Step 3: Implement the minimal fixed-frame codec**

  Define packed-independent field structs, explicit little-endian reads/writes, strict reserved-bit checks, legal control modes, CRC coverage from byte2 through the byte before CRC, and no struct `memcpy` serialization.

- [ ] **Step 4: Add failing parser fragmentation/resynchronization tests**

  Cover one-byte feeds, split frames, concatenated frames, noise, payload-embedded `A5 5A`, bad CRC followed by a valid frame, and unknown message types.

- [ ] **Step 5: Implement the stream parser and verify GREEN**

  Run:

  ```bash
  cmake --build build-lite -j2 --target test_gimbal_v3_lite_wire test_gimbal_v3_lite_stream_parser
  ./build-lite/tests/test_gimbal_v3_lite_wire
  ./build-lite/tests/test_gimbal_v3_lite_stream_parser
  ```

- [ ] **Step 6: Review checkpoint**

  Confirm no old `gimbal_v3_wire` source was modified yet and inspect only Task 1 paths with `git diff --`.

### Task 2: Typed Protocol Conversion and Quaternion Validation

**Files:**
- Create: `protocol/gimbal_v3_lite.hpp`
- Create: `protocol/gimbal_v3_lite.cpp`
- Create: `tests/test_gimbal_v3_lite_cpp.cpp`
- Modify: `protocol/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Produces `protocol::AbsoluteAimCommand`.
- Produces `protocol::GimbalPoseState`.
- Produces `protocol::SyncRequest` and `protocol::SyncResponse`.
- Produces typed encode/decode functions using radians and `Eigen::Quaterniond`.

- [ ] **Step 1: Write failing typed conversion tests**

  Cover:

  ```cpp
  command.yaw_rad = 10.0 * std::numbers::pi / 180.0;
  command.pitch_down_rad = -5.0 * std::numbers::pi / 180.0;
  EXPECT_EQ(decoded.sequence, 0x1234);
  EXPECT_NEAR(decoded.attitude.norm(), 1.0, 1e-12);
  ```

  Also cover yaw normalization across ±180°, pitch range rejection, NaN/Inf rejection, Q14 norm `[0.98,1.02]`, and `q/-q` equivalence.

- [ ] **Step 2: Run tests and verify RED**

  Run:

  ```bash
  cmake --build build-lite -j2 --target test_gimbal_v3_lite_cpp
  ```

- [ ] **Step 3: Implement typed conversion**

  Keep wire units at centidegrees/Q14 and expose radians/quaternions to the rest of the program. Never create Euler pose data for the tracking pipeline.

- [ ] **Step 4: Verify GREEN**

  Run:

  ```bash
  ./build-lite/tests/test_gimbal_v3_lite_cpp
  ```

### Task 3: Serial Link, Time Sync, Pose History, and Restart Recovery

**Files:**
- Create: `io/gimbal_v3_lite_link.hpp`
- Create: `io/gimbal_v3_lite_link.cpp`
- Create: `tests/test_gimbal_v3_lite_link_pty.cpp`
- Modify: `io/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`
- Reuse: `io/clock_sync_estimator.hpp`
- Reuse: `io/clock_sync_estimator.cpp`

**Interfaces:**
- Produces `GimbalV3LiteStateSample` with pose, ACK sequence, mapped vision time, receive time, and epoch.
- Produces `GimbalV3LitePose pose_at(uint32_t image_vision_time_us)`.
- Produces `send_checked(AbsoluteAimCommand, uint32_t reference_vision_time_us)`.
- Produces freshness, sync validity, counters, and latest-sample accessors.

- [ ] **Step 1: Write failing PTY tests**

  Verify:

  - continuous 10Hz `0x02`;
  - `0x83` offset/RTT calculation and 3-sample acquisition;
  - 2-second sync expiry;
  - 100Hz command rate limit;
  - first command sequence equals `ack + 1`;
  - epoch change clears pose history;
  - 50ms pose freshness;
  - SLERP only between two same-epoch samples;
  - CRC-invalid pose cannot update history;
  - uint32 timestamp and uint16 sequence wrap;
  - no command before valid `IMU_VALID | ZERO_READY` pose.

- [ ] **Step 2: Run PTY tests and verify RED**

  Run:

  ```bash
  cmake --build build-lite -j2 --target test_gimbal_v3_lite_link_pty
  ```

- [ ] **Step 3: Implement reader/writer and pose history**

  The read thread feeds the C parser byte-by-byte. Map `sample_time_ec_us` into vision time only with valid sync. Store enough same-epoch samples for interpolation. On feedback loss, epoch change, or sync-generation change, clear mapped history.

- [ ] **Step 4: Implement command safety**

  Enforce:

  ```text
  no valid pose or no sync -> no TARGET_VALID/FIRE_REQUEST
  stale pose >50ms        -> do not send command
  failed write            -> do not advance sequence
  valid restart pose      -> align next sequence to ACK+1
  ```

- [ ] **Step 5: Verify GREEN**

  Run the full link and clock estimator suites.

### Task 4: Adapt AimWorld Tracking and Publisher Without Changing Algorithms

**Files:**
- Create: `app/v3_lite_command_publisher.hpp`
- Create: `app/v3_lite_command_publisher.cpp`
- Modify: `app/v3_frame_pipeline.hpp`
- Modify: `app/v3_frame_pipeline.cpp`
- Modify: `app/v3_tracking_session.hpp`
- Modify: `app/v3_tracking_session.cpp`
- Modify: `tracking/auto_aim_bridge.hpp`
- Modify: `tracking/auto_aim_bridge.cpp`
- Modify: `tracking/fire_controller.hpp`
- Modify: `tracking/fire_controller.cpp`
- Create: `tests/test_v3_lite_runtime_policy.cpp`
- Modify: `tests/test_v3_runtime_pipeline.cpp`

**Interfaces:**
- Publisher consumes existing absolute yaw/pitch trajectory output and emits only V3-lite angle commands.
- Tracking session consumes timestamped quaternion poses from the lite link.
- Fire controller counts distinct `sample_time_ec_us` values and requires mode `TRACK`.

- [ ] **Step 1: Write failing tracking-policy tests**

  Prove that detection/tracking proceeds with a valid timestamped quaternion; no target holds the latest current angles with `TARGET_VALID=0`; stale feedback clears target/fire; epoch changes reset tracker once; and angle-only micro-updates do not reset same-target fire stability.

- [ ] **Step 2: Run tests and verify RED**

  Run:

  ```bash
  cmake --build build-lite -j2 --target test_v3_lite_runtime_policy test_v3_runtime_pipeline
  ```

- [ ] **Step 3: Adapt the publisher**

  Map existing absolute references to centidegree yaw/pitch. Remove velocity/acceleration fields and old command-ACK identity checks, but retain ACK sequence, latest-pose error checks, mode checks, and distinct-pose stability.

- [ ] **Step 4: Preserve quaternion interpolation**

  Feed `set_gimbal_quaternion`/rotation directly from the interpolated lite pose. Do not subtract the first pose, reconstruct pose from command angles, force roll to zero, or apply the IMU mount transform twice.

- [ ] **Step 5: Verify GREEN**

  Run the new policy tests plus existing AimWorld EKF, gimbal-frame EKF, trajectory, absolute-reference, and ballistic tests.

### Task 5: Runtime and Configuration Cutover

**Files:**
- Modify: `tracking/bridge_config.hpp`
- Modify: `tracking/bridge_config.cpp`
- Modify: `app/runtime.hpp`
- Modify: `app/runtime.cpp`
- Modify: `vision/yolo_detector.cpp`
- Modify: `vision/yolo_detector.hpp`
- Modify: `app/CMakeLists.txt`
- Create: `configs/live_mer139_v3_lite.yaml`
- Modify: `configs/default.yaml`
- Modify: `configs/default_mer139.yaml`
- Modify: `tests/test_v3_config.cpp`
- Modify: `tests/test_v3_detector_backend.cpp`

**Interfaces:**
- The only accepted serial protocol is `absolute_inertial_v3_lite_v1`.
- Runtime owns one lite link and one lite publisher.

- [ ] **Step 1: Write failing config tests**

  Require:

  ```yaml
  serial:
    protocol: absolute_inertial_v3_lite_v1
    port: /dev/ttyTHS1
    baud: 115200
    state_timeout_ms: 50
    control_enable: true
  auto_aim:
    tracking_frame: aim_world
  fire:
    enabled: false
  ```

  Assert that `absolute_inertial_v3` is rejected.

- [ ] **Step 2: Implement the runtime cutover**

  Replace V3 link/publisher construction and diagnostics with lite equivalents. Keep detector, camera, tracker, display, trace, UDP broadcaster, calibration, and ballistics settings unchanged.

- [ ] **Step 3: Add the live config**

  Copy camera/model/PnP/ballistic values from `live_mer139_v3.yaml`, change only protocol-specific fields, keep fire disabled, and point trace output to `live_mer139_v3_lite_trace.csv`.

- [ ] **Step 4: Verify config and runtime tests**

  Build and run config, detector-backend, frame-pipeline, runtime-pipeline, and runtime-policy suites.

### Task 6: Delete the Old Vision-Side V3 Protocol

**Files:**
- Delete: `shared/gimbal_protocol/gimbal_v3_wire.h`
- Delete: `shared/gimbal_protocol/gimbal_v3_wire.c`
- Delete: `protocol/gimbal_v3.hpp`
- Delete: `protocol/gimbal_v3.cpp`
- Delete: `io/gimbal_v3_link.hpp`
- Delete: `io/gimbal_v3_link.cpp`
- Delete: `app/v3_command_publisher.hpp`
- Delete: `app/v3_command_publisher.cpp`
- Delete: `tests/test_gimbal_v3_wire.cpp`
- Delete: `tests/test_gimbal_v3_stream_parser.cpp`
- Delete: `tests/test_gimbal_v3_cpp.cpp`
- Delete: `tests/test_gimbal_v3_link_pty.cpp`
- Delete: `tests/test_v3_end_to_end_pty.cpp`
- Delete or retire from build: `tools/v3_ec_simulator.cpp`
- Modify: root, protocol, io, app, tools, and tests `CMakeLists.txt`

**Interfaces:**
- Leaves no compiled target or runtime path capable of emitting old 48/60/24/32-byte V3 frames.
- Does not modify or delete `firmware/gimbal_ec_v3/**`.

- [ ] **Step 1: Search for old protocol references**

  Search source/config/CMake, excluding build directories and historical docs, for:

  ```text
  absolute_inertial_v3
  gimbal_v3_wire
  GimbalV3Link
  GIMBAL_V3_
  0x82 telemetry dependencies
  ```

- [ ] **Step 2: Remove old build targets and files**

  Delete only vision-side old protocol sources/tests. Preserve historical design documents and the EC firmware snapshot.

- [ ] **Step 3: Prove old protocol is unreachable**

  Assert no active config accepts `absolute_inertial_v3`, no CMake target links `gimbal_v3_wire`, and the runtime includes only lite headers.

- [ ] **Step 4: Build all local targets**

  Run:

  ```bash
  cmake -S . -B build-lite -DSF2_BUILD_TESTS=ON
  cmake --build build-lite -j2
  ctest --test-dir build-lite --output-on-failure
  ```

### Task 7: Final Verification and NX Handoff

**Files:**
- Modify as needed: `app/frame_trace.hpp`
- Modify as needed: `app/frame_trace.cpp`
- Modify: `CHANGELOG.md`
- Do not modify: NX runtime files until local verification passes.

**Interfaces:**
- Produces a locally verified `sf2_main`.
- Produces an exact list of files to synchronize to NX.

- [ ] **Step 1: Verify trace evidence**

  Ensure trace records lite pose epoch, sample time, ACK sequence, command sequence, command age, control mode, status flags, sync validity, CRC errors, target/control/fire flags, absolute references, and actual pose.

- [ ] **Step 2: Run focused and full tests**

  Run golden codec, parser, PTY, sync, config, runtime pipeline, EKF, trajectory, and ballistics tests, then full `ctest`.

- [ ] **Step 3: Check lints and workspace diff**

  Confirm no new linter errors, `fire.enabled` remains false, camera/model/calibration values are unchanged, and no EC firmware file changed.

- [ ] **Step 4: Build NX only after local success**

  Synchronize the reviewed source/config set to `/home/nvidia/Autoaim_workv3`, then run:

  ```bash
  cd /home/nvidia/Autoaim_workv3
  cmake --build build -j4 --target sf2_main
  ```

  Do not start `sf2_main`. Report the binary timestamp and build result.
