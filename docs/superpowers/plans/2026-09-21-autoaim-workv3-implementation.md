# Autoaim Work v3 Absolute Inertial Aiming Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a separate, runnable visual-and-firmware v3 project that tracks targets in a local inertial frame and controls the gimbal with timestamped absolute yaw/pitch trajectories.

**Architecture:** The visual application estimates and predicts the target in `aim_world`, produces an absolute angular reference, and transmits it through one shared pure-C wire codec. The STM32 owns `aim_world`, returns time-aligned gun attitude, and runs an attitude outer loop plus motor-rate inner loops. Migration is gated: shadow protocol first, angle-only RPS-style control second, then Tongji-style rate and acceleration feedforward.

**Tech Stack:** C++20, C11, CMake 3.16+, GoogleTest, Eigen, OpenCV, yaml-cpp, POSIX serial/PTY, STM32F407, FreeRTOS, ARM GCC Makefile.

**Spec:** `docs/superpowers/specs/2026-09-20-gimbal-v3-protocol-design.md`

## Global Constraints

- Work only in `/home/ubuntu22/Astra/Autoaim_workv3`; never edit the v2 or existing EC source directories.
- `aim_world`: `+x` forward, `+y` left, `+z` up; yaw left-positive; pitch down-positive.
- The EC owns the local inertial zero and increments `pose_epoch` whenever that zero changes.
- Wire values use explicit little-endian fixed-point encoding; never transmit a packed C/C++ struct or raw float.
- `VISION_GIMBAL_REFERENCE` and `EC_GIMBAL_STATE` run at 100 Hz; detailed telemetry runs at 20 Hz.
- A zero reference angle means the `aim_world` zero direction; it never means “no correction”.
- Lost target latches the current inertial attitude and clears derivative feedforward and fire request.
- `absolute_inertial_v3` never silently falls back to the legacy relative protocol.
- Angle-only control must pass before velocity feedforward; velocity feedforward must pass before acceleration feedforward.
- No live motor actuation until the quaternion orientation, axes, signs, epoch, CRC, and watchdog bench gates pass.

## Target File Map

### Shared protocol

- Create `shared/gimbal_protocol/gimbal_v3_wire.h`: C11 constants, field structs, parser state, and public functions.
- Create `shared/gimbal_protocol/gimbal_v3_wire.c`: endian helpers, CRC16, five message codecs, and allocation-free stream parser.
- Create `shared/gimbal_protocol/golden_vectors.md`: byte-exact examples shared by visual and firmware reviews.

### Visual application

- Create `protocol/gimbal_v3.hpp/.cpp`: type-safe C++ conversion around the shared C wire layer.
- Create `io/clock_sync_estimator.hpp/.cpp`: four-timestamp clock-offset estimator.
- Create `io/gimbal_v3_link.hpp/.cpp`: serial RX/TX, sequence handling, state history, interpolation, sync scheduling, and diagnostics.
- Create `tracking/absolute_aim_reference.hpp/.cpp`: absolute angle-only and later derivative reference generation.
- Modify `tasks/auto_aim/target.*`, `tracker.*`, and `aimer.*`: consistent `aim_world` tracking and trajectory sampling.
- Modify `tracking/auto_aim_bridge.*`: explicit legacy and v3 outputs; v3 never uses pixel-relative servo output.
- Modify `app/runtime.*`, trace/debug types, and configuration: runtime selection, shadow mode, state-based fire gating, and v3 logs.
- Create `configs/live_mer139_v3.yaml`: clean v3 production profile.

### Firmware

- Create `firmware/gimbal_ec_v3` from the current dirty EC working tree, excluding its Git/build products.
- Create `App/Inc/V3AimWorld.h`, `App/Src/V3AimWorld.c`: sensor-to-gun calibration, inertial rebase, Euler/rate extraction, epoch.
- Create `App/Inc/V3CommandMailbox.h`, `App/Src/V3CommandMailbox.c`: atomic validated command publication.
- Create `App/Inc/V3AimControl.h`, `App/Src/V3AimControl.c`: timed cascaded controller, watchdog, limits, telemetry.
- Modify `Library/Src/UART_miniPC.c` and header: v3 byte-stream RX plus scheduled state/sync/telemetry TX.
- Modify `App/Src/Gimbal.c`, `Data.c`, `INS.c` and headers: deterministic controller, inertial state, and 100/20 Hz publication.
- Create `firmware/gimbal_ec_v3/tests/host`: HAL-free CMake tests for protocol, attitude, mailbox, and controller.

---

### Task 1: Snapshot Both Robot-Tested Working Trees

**Files:**
- Create: all visual baseline sources under the v3 root
- Create: `firmware/gimbal_ec_v3/**`
- Create: `firmware/chain_debug_nx/{protocol,stm32}/**`
- Create: `docs/provenance/BASELINES.md`
- Modify: `.gitignore`

**Interfaces:**
- Consumes: current v2 working tree and current EC working tree.
- Produces: a standalone, versioned baseline that later tasks may modify without touching either source tree.

- [ ] **Step 1: Snapshot the visual working tree without generated state**

Run:

```bash
rsync -a \
  --exclude='.git/' --exclude='.planning/' --exclude='build/' \
  --exclude='build_*/' --exclude='*.csv' --exclude='docs/superpowers/' \
  /home/ubuntu22/Astra/AutoAim_work_v2/ \
  /home/ubuntu22/Astra/Autoaim_workv3/
```

Expected: source, configuration, assets, tests, and test videos exist in v3; the approved v3 spec remains unchanged.

- [ ] **Step 2: Snapshot the EC working tree and only the required legacy debug source**

Run:

```bash
mkdir -p /home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3
mkdir -p /home/ubuntu22/Astra/Autoaim_workv3/firmware/chain_debug_nx
rsync -a --exclude='.git/' --exclude='build/' --exclude='.spec-workflow/' \
  /home/ubuntu22/Astra/2026-2027_RM/shaobing_gimbalchangeul2_copy/ \
  /home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/
rsync -a \
  /home/ubuntu22/Astra/2026-2027_RM/chain_debug_nx/protocol \
  /home/ubuntu22/Astra/2026-2027_RM/chain_debug_nx/stm32 \
  /home/ubuntu22/Astra/Autoaim_workv3/firmware/chain_debug_nx/
```

Expected: firmware can resolve its existing `../chain_debug_nx` include/source paths without copying historical sessions.

- [ ] **Step 3: Record immutable provenance**

Create `docs/provenance/BASELINES.md` with exactly:

```markdown
# Autoaim_workv3 source baselines

- Visual source: `/home/ubuntu22/Astra/AutoAim_work_v2`
- Visual HEAD: `85afbd4d397b4d78f1e97202273f9b43fafa08af`
- Visual snapshot: dirty working tree captured on 2026-09-21.
- EC source: `/home/ubuntu22/Astra/2026-2027_RM/shaobing_gimbalchangeul2_copy`
- EC HEAD: `e71705ad96a6d01f4e6ecea0f8cd6cfa9c721ea6`
- EC snapshot: dirty working tree captured on 2026-09-21.
- Generated build directories, logs, sessions, and source `.git` directories were excluded.
```

- [ ] **Step 4: Extend ignore rules and initialize the new repository**

Add these entries to `.gitignore`:

```gitignore
/build*/
/firmware/gimbal_ec_v3/build/
/sessions/
*.csv
*.bin
*.elf
*.hex
*.engine
*.onnx
```

Run:

```bash
git init
git add .
git commit -m "chore: snapshot v3 visual and firmware baselines"
```

Expected: `git status --short` is empty except ignored runtime assets that are deliberately not versioned.

- [ ] **Step 5: Build and test both untouched snapshots**

Run:

```bash
cmake -S . -B build-baseline -DSF2_BUILD_TESTS=ON
cmake --build build-baseline -j2
ctest --test-dir build-baseline --output-on-failure
make -C firmware/gimbal_ec_v3 -j2
```

Expected: visual tests pass and firmware produces `.elf`, `.hex`, and `.bin`. Any inherited failure is recorded before v3 changes; it is not hidden by changing the test.

---

### Task 2: Shared V3 Wire Types, CRC, and Golden Reference Frame

**Files:**
- Create: `shared/gimbal_protocol/gimbal_v3_wire.h`
- Create: `shared/gimbal_protocol/gimbal_v3_wire.c`
- Create: `shared/gimbal_protocol/golden_vectors.md`
- Create: `tests/test_gimbal_v3_wire.cpp`
- Modify: `CMakeLists.txt`
- Modify: `protocol/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Produces: `gimbal_v3_crc16_ccitt_false`, `gimbal_v3_encode_reference`, and decoders/encoders for all five protocol payloads.
- All later visual and firmware protocol code consumes this exact C ABI.

- [ ] **Step 1: Write the failing golden-vector test**

Create a test whose central assertion is:

```cpp
TEST(GimbalV3Wire, EncodesApprovedReferenceGoldenVector)
{
  gimbal_v3_reference_t ref{};
  ref.pose_epoch = 1;
  ref.flags = 0x003B;
  ref.reference_time_ec_us = 0x01020000;
  ref.yaw_ref_urad = 100000;
  ref.pitch_ref_urad = -50000;
  ref.yaw_vel_ref_urad_s = 200000;

  std::array<uint8_t, GIMBAL_V3_REFERENCE_FRAME_SIZE> out{};
  const auto size = gimbal_v3_encode_reference(
    out.data(), out.size(), 0x1234, 0x01000000, &ref);
  const std::array<uint8_t, 48> expected{
    0xA5,0x5A,0x03,0x01,0x20,0x00,0x34,0x12,0x00,0x00,0x00,0x01,
    0x01,0x00,0x3B,0x00,0x00,0x00,0x02,0x01,0xA0,0x86,0x01,0x00,
    0xB0,0x3C,0xFF,0xFF,0x40,0x0D,0x03,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x3D,0x7E,0x0D,0x0A};
  EXPECT_EQ(size, expected.size());
  EXPECT_EQ(out, expected);
}
```

- [ ] **Step 2: Run the test and confirm the shared API is missing**

Run:

```bash
cmake -S . -B build-v3 -DSF2_BUILD_TESTS=ON
cmake --build build-v3 --target test_gimbal_v3_wire -j2
```

Expected: compile failure because `gimbal_v3_wire.h` and its encoder do not exist.

- [ ] **Step 3: Define exact C wire-domain types without packing**

The header must contain fixed-width host-domain structs, including:

```c
#define GIMBAL_V3_VERSION 0x03u
#define GIMBAL_V3_MAX_PAYLOAD 128u
#define GIMBAL_V3_REFERENCE_PAYLOAD_SIZE 32u
#define GIMBAL_V3_REFERENCE_FRAME_SIZE 48u

typedef struct {
  uint16_t pose_epoch;
  uint16_t flags;
  uint32_t reference_time_ec_us;
  int32_t yaw_ref_urad;
  int32_t pitch_ref_urad;
  int32_t yaw_vel_ref_urad_s;
  int32_t pitch_vel_ref_urad_s;
  int32_t yaw_acc_ref_urad_s2;
  int32_t pitch_acc_ref_urad_s2;
} gimbal_v3_reference_t;
```

Define equivalent state, telemetry, sync-request, and sync-response structs matching the approved spec byte-for-byte.

Wrap declarations with `extern "C"` guards when compiled as C++ so the same header and object code link from GoogleTest, the visual C++ application, and STM32 C.

Enable C in the root project and expose one reusable target:

```cmake
project(autoaim_workv3 LANGUAGES C CXX)
add_library(gimbal_v3_wire STATIC shared/gimbal_protocol/gimbal_v3_wire.c)
target_include_directories(gimbal_v3_wire PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/shared/gimbal_protocol)
target_link_libraries(sf2_protocol PUBLIC gimbal_v3_wire)
```

- [ ] **Step 4: Implement explicit little-endian helpers and all codecs**

Use byte writes such as:

```c
static void write_u32_le(uint8_t *dst, uint32_t value)
{
  dst[0] = (uint8_t)value;
  dst[1] = (uint8_t)(value >> 8);
  dst[2] = (uint8_t)(value >> 16);
  dst[3] = (uint8_t)(value >> 24);
}
```

The generic frame builder computes CRC over `version` through the final payload byte and appends CRC little-endian plus `0D 0A`. Decoders reject wrong SOF, version, type, length, tail, CRC, reserved bits, and output capacity.

- [ ] **Step 5: Add size, round-trip, corruption, range, and wrap tests**

Tests must assert:

```cpp
EXPECT_EQ(GIMBAL_V3_STATE_FRAME_SIZE, 60u);
EXPECT_EQ(GIMBAL_V3_TELEMETRY_FRAME_SIZE, 60u);
EXPECT_EQ(GIMBAL_V3_SYNC_REQUEST_FRAME_SIZE, 24u);
EXPECT_EQ(GIMBAL_V3_SYNC_RESPONSE_FRAME_SIZE, 32u);
EXPECT_FALSE(gimbal_v3_decode_reference(corrupted.data(), corrupted.size(), &decoded));
```

Also round-trip signed minimum/maximum test values that are legal for each field.

- [ ] **Step 6: Build, test, document, and commit**

Run:

```bash
cmake --build build-v3 --target test_gimbal_v3_wire -j2
ctest --test-dir build-v3 -R gimbal_v3_wire --output-on-failure
```

Expected: all wire tests pass and the golden CRC is `0x7E3D`.

Commit:

```bash
git add CMakeLists.txt protocol/CMakeLists.txt tests/CMakeLists.txt shared/gimbal_protocol tests/test_gimbal_v3_wire.cpp
git commit -m "feat(protocol): add shared v3 wire codec"
```

---

### Task 3: Allocation-Free Stream Parser and Sequence Rules

**Files:**
- Modify: `shared/gimbal_protocol/gimbal_v3_wire.h`
- Modify: `shared/gimbal_protocol/gimbal_v3_wire.c`
- Create: `tests/test_gimbal_v3_stream_parser.cpp`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Produces: `gimbal_v3_parser_init`, `gimbal_v3_parser_feed_byte`, parser counters, and `gimbal_v3_sequence_is_newer`.
- Consumed by both the Linux serial thread and STM32 DMA receiver.

- [ ] **Step 1: Write failing fragmented/noisy-stream tests**

Cover one-byte feeds, random prefixes, two concatenated frames, false `A5` inside payload, bad length, bad CRC, and recovery to the next valid frame:

```cpp
for (const uint8_t byte : stream) {
  gimbal_v3_frame_t frame{};
  if (gimbal_v3_parser_feed_byte(&parser, byte, &frame)) {
    frames.push_back(frame);
  }
}
ASSERT_EQ(frames.size(), 2u);
EXPECT_EQ(frames[0].message_type, GIMBAL_V3_MSG_STATE);
EXPECT_EQ(frames[1].message_type, GIMBAL_V3_MSG_TELEMETRY);
```

- [ ] **Step 2: Run and confirm the parser API is missing**

Run `cmake --build build-v3 --target test_gimbal_v3_stream_parser -j2`.

Expected: compile failure for missing parser types/functions.

- [ ] **Step 3: Implement a bounded state machine**

Use a fixed `16 + GIMBAL_V3_MAX_PAYLOAD` byte buffer. Search `A5 5A`, read the length only after the 12-byte header is present, reject lengths above 128 immediately, then validate tail and CRC. After failure, retain a trailing `A5` as a possible next SOF; never recurse and never allocate.

- [ ] **Step 4: Implement modular sequence comparison**

The implementation must be equivalent to:

```c
bool gimbal_v3_sequence_is_newer(uint16_t candidate, uint16_t previous)
{
  const int16_t delta = (int16_t)(candidate - previous);
  return delta > 0;
}
```

Tests include `65535 -> 0` accepted, duplicate rejected, and `100 -> 99` rejected.

- [ ] **Step 5: Run tests and commit**

Run:

```bash
cmake --build build-v3 --target test_gimbal_v3_stream_parser -j2
ctest --test-dir build-v3 -R gimbal_v3_stream_parser --output-on-failure
```

Commit:

```bash
git add shared/gimbal_protocol tests/test_gimbal_v3_stream_parser.cpp tests/CMakeLists.txt
git commit -m "feat(protocol): add bounded v3 stream parser"
```

---

### Task 4: C++ Domain Wrapper and Four-Timestamp Clock Mapping

**Files:**
- Create: `protocol/gimbal_v3.hpp`
- Create: `protocol/gimbal_v3.cpp`
- Create: `io/clock_sync_estimator.hpp`
- Create: `io/clock_sync_estimator.cpp`
- Create: `tests/test_gimbal_v3_cpp.cpp`
- Create: `tests/test_clock_sync_estimator.cpp`
- Modify: `protocol/CMakeLists.txt`
- Modify: `io/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Produces: `GimbalReference`, `GimbalState`, `ControlTelemetry`, `SyncRequest`, `SyncResponse`, and `ClockSyncEstimator`.
- Consumed by `GimbalV3Link`, tracking, runtime, traces, and simulator.

- [ ] **Step 1: Write failing SI-unit and sign-conversion tests**

Use an idiomatic domain type:

```cpp
sf2::protocol::GimbalReference ref;
ref.pose_epoch = 7;
ref.control_enable = true;
ref.target_valid = true;
ref.reference_time_ec_us = 123456;
ref.yaw_rad = 0.25;
ref.pitch_down_rad = -0.10;
const auto bytes = sf2::protocol::encode_reference(ref, 10, 120000);
const auto decoded = sf2::protocol::decode_reference(bytes);
ASSERT_TRUE(decoded.has_value());
EXPECT_NEAR(decoded->yaw_rad, 0.25, 1e-6);
EXPECT_NEAR(decoded->pitch_down_rad, -0.10, 1e-6);
```

- [ ] **Step 2: Write failing clock-sync tests**

Test a known EC-minus-vision offset of `+3000 us`, low-delay sample acceptance, high-delay rejection, median robustness, 32-bit wrap, `5 ms` jump invalidation, and 2-second expiry.

```cpp
sync.add_exchange(100000, 103500, 103600, 101100);
ASSERT_TRUE(sync.valid(101100));
EXPECT_EQ(sync.vision_to_ec(200000).value(), 203000u);
```

- [ ] **Step 3: Run both tests and confirm missing symbols**

Run:

```bash
cmake --build build-v3 --target test_gimbal_v3_cpp test_clock_sync_estimator -j2
```

Expected: compile failure for absent domain and clock-sync classes.

- [ ] **Step 4: Implement checked unit conversion and quaternion validation**

Conversion uses `llround(rad * 1e6)`, checks `int32_t` range, normalizes yaw to `(-pi, pi]`, and rejects non-finite values. State decoding maps Q14 `[w,x,y,z]` to a normalized `Eigen::Quaterniond`; reject norm error above `0.1` or an invalid attitude flag.

- [ ] **Step 5: Implement robust clock mapping**

`ClockSyncEstimator` stores the best eight samples by round-trip delay, estimates offset with their median, and exposes:

```cpp
void add_exchange(uint32_t t1, uint32_t t2, uint32_t t3, uint32_t t4);
bool valid(uint32_t vision_now_us) const;
std::optional<uint32_t> vision_to_ec(uint32_t vision_time_us) const;
double offset_us() const;
double round_trip_us() const;
```

Samples with RTT over `20000 us` are ignored. Offset jumps over `5000 us` clear the sample window before accepting a new epoch.

- [ ] **Step 6: Run tests and commit**

Run:

```bash
cmake --build build-v3 --target test_gimbal_v3_cpp test_clock_sync_estimator -j2
ctest --test-dir build-v3 -R 'gimbal_v3_cpp|clock_sync_estimator' --output-on-failure
```

Commit:

```bash
git add protocol/gimbal_v3.* io/clock_sync_estimator.* protocol/CMakeLists.txt io/CMakeLists.txt tests
git commit -m "feat(protocol): add v3 domain types and clock sync"
```

---

### Task 5: V3 Serial Link, State History, and PTY Integration

**Files:**
- Create: `io/gimbal_v3_link.hpp`
- Create: `io/gimbal_v3_link.cpp`
- Create: `tests/test_gimbal_v3_link_pty.cpp`
- Modify: `io/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: shared parser, C++ domain types, and `ClockSyncEstimator`.
- Produces: `send`, `pose_at`, `latest_state`, `latest_telemetry`, `state_fresh`, `clock_sync_valid`, and link counters.

- [ ] **Step 1: Write a failing PTY end-to-end test**

The fake EC thread must:

1. Read one 48-byte reference frame and decode it.
2. Reply to a sync request with known timestamps.
3. Send two state frames bracketing an image time.

Assertions:

```cpp
ASSERT_TRUE(link.clock_sync_valid());
const auto pose = link.pose_at(image_time);
ASSERT_TRUE(pose.has_value());
EXPECT_NEAR(pose->yaw_rad, 0.15, 1e-3);
EXPECT_EQ(link.latest_state()->last_command_sequence, sent_sequence);
```

- [ ] **Step 2: Run and confirm `GimbalV3Link` is absent**

Run `cmake --build build-v3 --target test_gimbal_v3_link_pty -j2`.

Expected: compile failure.

- [ ] **Step 3: Implement serial ownership and periodic sync**

The class owns one reader thread, one shared parser, one TX mutex, per-message sequence counters, and a one-second sync cadence after ten initial 100 ms requests. CRC-invalid, duplicate, and reordered state frames update counters only; they do not update pose history.

- [ ] **Step 4: Timestamp state in the vision clock domain**

Convert state header `sender_time_us` from EC to vision monotonic time using the inverse clock offset. Store quaternion, yaw, pitch, yaw rate, pitch rate, epoch, and receive time in one coherent sample. `pose_at()` uses quaternion SLERP and wrap-safe yaw interpolation; it refuses cross-epoch interpolation.

- [ ] **Step 5: Enforce 100 Hz TX and truthful reference flags**

`send()` sets `TIME_SYNC_VALID` only when the estimator is valid, converts the visual reference timestamp to EC time, and never invents velocity/acceleration validity. It logs the exact bytes and sequence after a successful full write.

- [ ] **Step 6: Run PTY and regression tests, then commit**

Run:

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 -R 'gimbal_v3|uart' --output-on-failure
```

Commit:

```bash
git add io/gimbal_v3_link.* io/CMakeLists.txt tests/test_gimbal_v3_link_pty.cpp tests/CMakeLists.txt
git commit -m "feat(io): add timestamped v3 gimbal link"
```

---

### Task 6: Explicit Migration Configuration and Clean V3 Profile

**Files:**
- Modify: `tracking/bridge_config.hpp`
- Modify: `tracking/bridge_config.cpp`
- Create: `tests/test_v3_config.cpp`
- Create: `configs/live_mer139_v3.yaml`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Produces: `SerialProtocol::{legacy_relative_v1, absolute_inertial_v3}` and `TrackingFrame::{gimbal, aim_world}`.
- Later runtime/tracker tasks consume one validated configuration object.

- [ ] **Step 1: Write failing configuration-pair tests**

Assert these pairings:

```cpp
EXPECT_NO_THROW(load_config("absolute_inertial_v3", "aim_world"));
EXPECT_NO_THROW(load_config("legacy_relative_v1", "gimbal"));
EXPECT_THROW(load_config("absolute_inertial_v3", "gimbal"), std::runtime_error);
EXPECT_THROW(load_config("legacy_relative_v1", "aim_world"), std::runtime_error);
```

- [ ] **Step 2: Run and confirm enum/config failures**

Run `cmake --build build-v3 --target test_v3_config -j2`.

Expected: compile failure because the enums and validation do not exist.

- [ ] **Step 3: Implement strict parsing and validation**

Unknown strings and invalid combinations stop startup with the exact message:

```text
absolute_inertial_v3 requires auto_aim.tracking_frame=aim_world
```

There is no default that silently selects v1 when the user typed an invalid v3 value.

- [ ] **Step 4: Create the v3 production profile**

The new YAML must contain:

```yaml
serial:
  protocol: absolute_inertial_v3
  port: /dev/ttyTHS1
  baud: 115200
  command_rate_hz: 100
  state_timeout_ms: 50
  watchdog_timeout_ms: 150
  require_quaternion: true
  v3_control_enable: false

auto_aim:
  tracking_frame: aim_world
  enable_velocity_feedforward: false
  enable_acceleration_feedforward: false
```

Copy camera, detector, PnP, ballistic, and offset values from `live_mer139.yaml`. Do not copy pulse modulation, UART sign inversion, dead-zone, max-step, or `pose_prefer_quaternion: false` settings into the v3 sections.

- [ ] **Step 5: Run tests and commit**

Run:

```bash
cmake --build build-v3 --target test_v3_config -j2
ctest --test-dir build-v3 -R v3_config --output-on-failure
```

Commit:

```bash
git add tracking/bridge_config.* configs/live_mer139_v3.yaml tests/test_v3_config.cpp tests/CMakeLists.txt
git commit -m "feat(config): add explicit absolute-v3 mode"
```

---

### Task 7: Move the Target EKF Consistently into `aim_world`

**Files:**
- Modify: `tasks/auto_aim/target.hpp`
- Modify: `tasks/auto_aim/target.cpp`
- Modify: `tasks/auto_aim/tracker.hpp`
- Modify: `tasks/auto_aim/tracker.cpp`
- Create: `tests/test_aim_world_ekf.cpp`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: validated `TrackingFrame` and armor fields already produced by `Solver`.
- Produces: a target state whose position, velocity, plate yaw, association, covariance, and observations all belong to one selected frame.

- [ ] **Step 1: Write a failing stationary-world-target test**

Construct two armor observations for the same stationary target while the gun rotates 20 degrees. Give each observation different `xyz_in_gimbal` but identical `xyz_in_world`. In world mode:

```cpp
Eigen::VectorXd p0 = Eigen::VectorXd::Ones(11);
Target target(
  first_armor, t0, 0.20, 4, p0, OutpostConfig{},
  0.18, 2, 4.0, 8.0, 0.4, TrackingFrame::aim_world);
target.predict(t1, gimbal_dpsi, gimbal_dR);
target.update(second_armor);
EXPECT_NEAR(target.ekf_x()[1], 0.0, 0.05);
EXPECT_NEAR(target.ekf_x()[3], 0.0, 0.05);
EXPECT_NEAR(target.ekf_x()[5], 0.0, 0.05);
```

Add a legacy-mode assertion showing the existing gimbal-frame self-motion path still transforms state.

- [ ] **Step 2: Run and confirm constructor/API failure**

Run `cmake --build build-v3 --target test_aim_world_ekf -j2`.

Expected: compile failure because `Target` does not accept a tracking frame.

- [ ] **Step 3: Add one frame selector and use it everywhere**

Define private accessors:

```cpp
const Eigen::Vector3d & Target::armor_xyz(const Armor & armor) const;
const Eigen::Vector3d & Target::armor_ypd(const Armor & armor) const;
const Eigen::Vector3d & Target::armor_ypr(const Armor & armor) const;
```

Every constructor, association score, NIS vector, observation covariance, preview gate, and update must call these helpers. There must be no direct `armor.xyz_in_gimbal`, `ypd_in_gimbal`, or `ypr_in_gimbal` access left inside `Target` except in the selector itself.

- [ ] **Step 4: Disable gimbal self-motion in world mode**

For `aim_world`, `predict(dt, gimbal_dpsi, gimbal_dR)` executes only the constant-velocity/constant-yaw-rate model. For legacy gimbal mode it retains the existing state/covariance rotation.

- [ ] **Step 5: Pass the frame through `Tracker` and run all auto-aim tests**

Run:

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 -R 'aim_world_ekf|gimbal_frame_ekf|armor_association|sequential_update|outpost' --output-on-failure
```

Expected: both frame modes pass their own invariant tests.

- [ ] **Step 6: Commit**

```bash
git add tasks/auto_aim/target.* tasks/auto_aim/tracker.* tests/test_aim_world_ekf.cpp tests/CMakeLists.txt
git commit -m "feat(tracking): support consistent aim-world EKF"
```

---

### Task 8: Generate an Angle-Only Absolute Reference Without Pixel Servo

**Files:**
- Create: `tracking/absolute_aim_reference.hpp`
- Create: `tracking/absolute_aim_reference.cpp`
- Modify: `tracking/auto_aim_bridge.hpp`
- Modify: `tracking/auto_aim_bridge.cpp`
- Create: `tests/test_absolute_aim_reference.cpp`
- Modify: `tracking/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: world-frame `AimPoint`, EC epoch, and synchronized reference time.
- Produces: the same `protocol::GimbalReference` domain type created in Task 4, with angles valid and rate/acceleration invalid for the first milestone.

- [ ] **Step 1: Write failing center-is-not-zero and pitch-sign tests**

Use a gun already pointing at yaw `0.40 rad` and a world aim point also at `0.40 rad`:

```cpp
const auto ref = make_angle_only_reference(point, 9, 123000, true);
ASSERT_TRUE(ref.target_valid);
EXPECT_NEAR(ref.yaw_rad, 0.40, 1e-9);
EXPECT_NE(ref.yaw_rad, 0.0);
EXPECT_NEAR(ref.pitch_down_rad, -point.pitch, 1e-9);
EXPECT_FALSE(ref.velocity_valid);
EXPECT_FALSE(ref.acceleration_valid);
```

This test encodes the central behavior change: zero image error does not create a zero absolute command.

- [ ] **Step 2: Write a failing no-pixel-fallback test**

Provide a current detection center that is displaced from the EKF projection while the world aim point is fixed. In v3 mode, changing only the bbox center must not change the outgoing yaw/pitch reference.

- [ ] **Step 3: Run tests and confirm the reference type is missing**

Run `cmake --build build-v3 --target test_absolute_aim_reference -j2`.

Expected: compile failure.

- [ ] **Step 4: Implement the domain type and angle-only constructor**

Task 4's `protocol::GimbalReference` must contain:

```cpp
struct GimbalReference
{
  bool control_enable = false;
  bool target_valid = false;
  bool fire_request = false;
  bool velocity_valid = false;
  bool acceleration_valid = false;
  std::uint16_t pose_epoch = 0;
  std::uint32_t reference_time_ec_us = 0;
  double yaw_rad = 0.0;
  double pitch_down_rad = 0.0;
  double yaw_rate_rad_s = 0.0;
  double pitch_rate_rad_s = 0.0;
  double yaw_acc_rad_s2 = 0.0;
  double pitch_acc_rad_s2 = 0.0;
};
```

`make_angle_only_reference()` normalizes yaw, negates the existing up-positive ballistic pitch exactly once, and zeros all derivative fields.

- [ ] **Step 5: Split bridge outputs explicitly**

Rename `TrackResult::command` to `legacy_command` and add `std::optional<protocol::GimbalReference> absolute_reference`. The bridge follows exactly one branch selected at construction:

```cpp
if (protocol_ == SerialProtocol::absolute_inertial_v3) {
  result.absolute_reference = make_angle_only_reference(
    *selected->aim_point, pose_epoch_, reference_time_ec_us_, fire_request);
} else {
  result.legacy_command = build_legacy_relative_command_for_selected(
    *selected, result.armors, target, timestamp);
}
```

Move the existing local `CandidateSelection` struct into `AutoAimBridge`'s private section without changing its fields, then extract the current relative-command block into:

```cpp
protocol::AimPacketCommand build_legacy_relative_command_for_selected(
  const CandidateSelection & selected,
  const std::list<auto_aim::Armor> & armors,
  const auto_aim::Target & target,
  std::chrono::steady_clock::time_point timestamp);
```

Only this method may access pulse modulation or `pixel_to_look_rad()`.

The entire `choose_detection_center_trusting -> pixel_to_look_rad -> look_to_relative_command_deg -> pulse modulation` chain stays inside the `legacy_relative_v1` branch.

- [ ] **Step 6: Run bridge and reference tests, then commit**

Run:

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 -R 'absolute_aim_reference|aim_pixel_center|bridge_pose' --output-on-failure
```

Commit:

```bash
git add tracking/absolute_aim_reference.* tracking/auto_aim_bridge.* tracking/CMakeLists.txt tests
git commit -m "feat(tracking): emit angle-only absolute references"
```

---

### Task 9: Runtime V3 Wiring, Shadow Mode, Trace, and Fire Gating

**Files:**
- Modify: `app/runtime.hpp`
- Modify: `app/runtime.cpp`
- Modify: `app/debug_frame_state.hpp`
- Modify: `app/frame_trace.hpp`
- Modify: `app/frame_trace.cpp`
- Modify: `tracking/fire_controller.hpp`
- Modify: `tracking/fire_controller.cpp`
- Create: `tests/test_v3_runtime_policy.cpp`
- Modify: `app/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: validated v3 config, `GimbalV3Link`, and bridge absolute reference.
- Produces: 100 Hz v3 commands, time-aligned solver pose, state-based fire request, and complete trace columns.

- [ ] **Step 1: Write failing runtime-policy tests**

Test these decisions without opening a real serial device:

```cpp
protocol::GimbalReference ref{};
ref.pose_epoch = 7;
ref.control_enable = true;
ref.target_valid = true;
ref.fire_request = true;

protocol::GimbalState state{};
state.pose_epoch = 7;
state.control_mode = protocol::ControlMode::auto_track;
state.command_age_ms = 10;
state.imu_valid = true;
state.attitude_valid = true;

EXPECT_FALSE(policy.control_enable(false));
EXPECT_TRUE(policy.fire_allowed(state, ref));
state.pose_epoch = 8;
EXPECT_FALSE(policy.fire_allowed(state, ref));
state.pose_epoch = 7;
state.command_age_ms = 60;
EXPECT_FALSE(policy.fire_allowed(state, ref));
```

Also assert that `TARGET_VALID=false` sends the current pose-hold transition, not zero yaw/pitch.

- [ ] **Step 2: Run and confirm the v3 policy is absent**

Run `cmake --build build-v3 --target test_v3_runtime_policy -j2`.

Expected: compile failure.

- [ ] **Step 3: Construct only the selected link**

Runtime owns either legacy `UartLink` or `GimbalV3Link`. In v3 mode it queries `pose_at(frame_timestamp)` and refuses target processing when no fresh, epoch-consistent quaternion exists. It never substitutes encoder Euler feedback when `require_quaternion=true`.

- [ ] **Step 4: Implement shadow-mode command semantics**

When `serial.v3_control_enable=false`, runtime still sends fully populated target references and records them, but clears only `CONTROL_ENABLE` and `FIRE_REQUEST`. This lets EC validate parsing and telemetry without moving motors.

- [ ] **Step 5: Gate fire using EC state, not relative command magnitude**

Use:

```cpp
const double yaw_error = std::remainder(ref.yaw_rad - state.yaw_rad, 2.0 * std::numbers::pi);
const double pitch_error = ref.pitch_down_rad - state.pitch_down_rad;
```

Require fresh state, matching epoch, synchronized time, `AUTO_TRACK`, no watchdog/limit/saturation flags, and configured position/rate tolerances for the configured stable-frame count.

- [ ] **Step 6: Add trace columns that separate cause from effect**

At minimum record:

```text
v3_pose_epoch,v3_reference_time_ec_us,v3_command_sequence,
v3_yaw_ref_rad,v3_pitch_ref_rad,v3_yaw_rate_ref_rad_s,v3_pitch_rate_ref_rad_s,
v3_yaw_actual_rad,v3_pitch_actual_rad,v3_yaw_rate_actual_rad_s,v3_pitch_rate_actual_rad_s,
v3_yaw_error_rad,v3_pitch_error_rad,v3_yaw_output_permille,v3_pitch_output_permille,
v3_command_age_ms,v3_status_flags,v3_clock_offset_us,v3_clock_rtt_us
```

- [ ] **Step 7: Run tests and a no-hardware shadow smoke test**

Run:

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 -R 'v3_runtime_policy|fire_controller|gimbal_v3_link' --output-on-failure
```

Expected: tests pass; PTY smoke output has `CONTROL_ENABLE=0` and nonzero absolute target angles.

- [ ] **Step 8: Commit**

```bash
git add app tracking/fire_controller.* tests/test_v3_runtime_policy.cpp tests/CMakeLists.txt
git commit -m "feat(runtime): wire v3 shadow control and telemetry"
```

---

### Task 10: Firmware Host Harness, Shared Decoder, and Atomic Command Mailbox

**Files:**
- Create: `firmware/gimbal_ec_v3/tests/host/CMakeLists.txt`
- Create: `firmware/gimbal_ec_v3/tests/host/test_v3_protocol.cpp`
- Create: `firmware/gimbal_ec_v3/tests/host/test_v3_mailbox.cpp`
- Create: `firmware/gimbal_ec_v3/App/Inc/V3CommandMailbox.h`
- Create: `firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c`
- Modify: `firmware/gimbal_ec_v3/Makefile`

**Interfaces:**
- Consumes: `shared/gimbal_protocol/gimbal_v3_wire.*`.
- Produces: a HAL-free validated mailbox snapshot for the real control task.

- [ ] **Step 1: Write the firmware-side golden-vector test first**

Decode the exact approved 48-byte vector with the shared C function and assert epoch, flags, signed pitch, yaw rate, sequence, and CRC result. The test must not call any HAL function.

- [ ] **Step 2: Write failing mailbox safety tests**

Cover:

```cpp
EXPECT_TRUE(v3_command_mailbox_publish(&mailbox, &frame, 1000));
EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &duplicate, 1100));
EXPECT_FALSE(v3_command_mailbox_publish(&mailbox, &old_epoch_frame, 1200));
EXPECT_TRUE(v3_command_mailbox_snapshot(&mailbox, &snapshot));
EXPECT_EQ(snapshot.sequence, frame.sequence);
```

Also test `65535 -> 0`, CRC rejection before publish, and that rejected frames do not refresh `received_at_us`.

- [ ] **Step 3: Run and confirm mailbox symbols are absent**

Run:

```bash
cmake -S firmware/gimbal_ec_v3/tests/host -B firmware/gimbal_ec_v3/tests/host/build
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
```

Expected: compile failure for missing mailbox API.

- [ ] **Step 4: Implement a double-buffered snapshot with short critical sections**

The public API is:

```c
void v3_command_mailbox_init(v3_command_mailbox_t *box, uint16_t pose_epoch);
bool v3_command_mailbox_publish(
  v3_command_mailbox_t *box, const gimbal_v3_frame_t *frame, uint32_t received_at_us);
bool v3_command_mailbox_snapshot(
  const v3_command_mailbox_t *box, v3_command_snapshot_t *out);
void v3_command_mailbox_set_epoch(v3_command_mailbox_t *box, uint16_t pose_epoch);
```

Publishing decodes into the inactive slot, validates type/flags/epoch/sequence, then flips one index inside `taskENTER_CRITICAL/taskEXIT_CRITICAL`. Host tests provide tiny no-op critical-section macros.

- [ ] **Step 5: Add shared and v3 sources to both builds**

The ARM Makefile compiles:

```make
../../shared/gimbal_protocol/gimbal_v3_wire.c \
App/Src/V3CommandMailbox.c
```

and includes `-I../../shared/gimbal_protocol`. The host CMake target compiles the same source files with `-Wall -Wextra -Werror`.

- [ ] **Step 6: Run host tests and ARM build, then commit**

Run:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
make -C firmware/gimbal_ec_v3 -j2
```

Commit:

```bash
git add firmware/gimbal_ec_v3/tests firmware/gimbal_ec_v3/App/Inc/V3CommandMailbox.h \
  firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c firmware/gimbal_ec_v3/Makefile
git commit -m "feat(firmware): add tested v3 command mailbox"
```

---

### Task 11: Firmware `aim_world` Attitude, Mounting Transform, Rates, and Epoch

**Files:**
- Create: `firmware/gimbal_ec_v3/App/Inc/V3AimWorld.h`
- Create: `firmware/gimbal_ec_v3/App/Src/V3AimWorld.c`
- Create: `firmware/gimbal_ec_v3/tests/host/test_v3_aim_world.cpp`
- Modify: `firmware/gimbal_ec_v3/tests/host/CMakeLists.txt`
- Modify: `firmware/gimbal_ec_v3/App/Inc/INS.h`
- Modify: `firmware/gimbal_ec_v3/App/Src/INS.c`
- Modify: `firmware/gimbal_ec_v3/Makefile`

**Interfaces:**
- Consumes: normalized `q_earth_from_sensor`, sensor gyro, and a fixed `q_sensor_from_gimbal` calibration.
- Produces: coherent `q_aim_world_from_gimbal`, yaw, down-positive pitch, Euler rates, validity, sample time, and `pose_epoch`.

- [ ] **Step 1: Write failing identity, yaw, pitch, and rebase tests**

Use quaternion fixtures:

```cpp
v3_aim_world_init(&world, identity_q, identity_q, 10);
v3_aim_world_update(&world, yaw_q(0.5f), zero_gyro, 2000);
const auto s = v3_aim_world_snapshot(&world);
EXPECT_NEAR(s.yaw_rad, 0.5f, 1e-5f);
EXPECT_NEAR(s.pitch_down_rad, 0.0f, 1e-5f);

v3_aim_world_rezero(&world, yaw_q(0.5f), 3000);
EXPECT_EQ(v3_aim_world_snapshot(&world).pose_epoch, 11);
EXPECT_NEAR(v3_aim_world_snapshot(&world).yaw_rad, 0.0f, 1e-5f);
```

Add a `+0.2 rad` rotation about `+y` and assert `pitch_down_rad=+0.2`.

- [ ] **Step 2: Write failing mounting and rate tests**

Give the sensor a fixed 90-degree mounting rotation and prove the output gun frame remains identity after calibration. Test ZYX body-rate conversion with nonzero roll/pitch and assert finite yaw/pitch rates.

- [ ] **Step 3: Run and confirm the attitude module is missing**

Run `cmake --build firmware/gimbal_ec_v3/tests/host/build -j2`.

Expected: compile failure.

- [ ] **Step 4: Implement quaternion composition and local rebase**

Use the exact relationship:

```text
q_earth_from_gimbal = q_earth_from_sensor * q_sensor_from_gimbal
q_aim_world_from_gimbal = inverse(q_earth_from_gimbal_at_zero) * q_earth_from_gimbal
```

Normalize inputs and output; reject norm outside `[0.9, 1.1]`, non-finite values, or a stale sample. Derive yaw and pitch from the gun forward vector using the approved formulas, not from motor encoders.

- [ ] **Step 5: Implement coherent INS snapshot publication**

Expose:

```c
bool INS_GetV3SensorSnapshot(v3_sensor_snapshot_t *out);
```

It copies quaternion, gyro, and MCU microsecond timestamp in one critical section. Start with the onboard BMI088/IST8310 `INS_quat` source and an identity mounting quaternion; keep the mounting quaternion as one explicit constant array in `V3AimWorld.c` for bench calibration.

- [ ] **Step 6: Run host tests and ARM build, then commit**

Run:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build -R v3_aim_world --output-on-failure
make -C firmware/gimbal_ec_v3 -j2
```

Commit:

```bash
git add firmware/gimbal_ec_v3/App/Inc/V3AimWorld.h firmware/gimbal_ec_v3/App/Src/V3AimWorld.c \
  firmware/gimbal_ec_v3/App/Inc/INS.h firmware/gimbal_ec_v3/App/Src/INS.c \
  firmware/gimbal_ec_v3/tests firmware/gimbal_ec_v3/Makefile
git commit -m "feat(firmware): add calibrated aim-world attitude"
```

---

### Task 12: HAL-Free Cascaded Absolute-Angle Controller and Watchdog

**Files:**
- Create: `firmware/gimbal_ec_v3/App/Inc/V3AimControl.h`
- Create: `firmware/gimbal_ec_v3/App/Src/V3AimControl.c`
- Create: `firmware/gimbal_ec_v3/tests/host/test_v3_aim_control.cpp`
- Modify: `firmware/gimbal_ec_v3/tests/host/CMakeLists.txt`
- Modify: `firmware/gimbal_ec_v3/Makefile`

**Interfaces:**
- Consumes: mailbox snapshot, aim-world attitude, mechanical limit inputs, `now_us`, and measured `dt_s`.
- Produces: yaw rate/current request, pitch velocity/torque request, control mode/status flags, and the exact telemetry fields from message `0x82`.

- [ ] **Step 1: Write failing controller-state tests**

Cover:

```cpp
v3_reference_input_t ref = valid_reference();
ref.control_enable = false;
EXPECT_EQ(run_controller(ref, 10).mode, V3_CONTROL_MANUAL_OR_IDLE);

ref = valid_reference();
ref.target_valid = false;
EXPECT_EQ(run_controller(ref, 10).mode, V3_CONTROL_AUTO_HOLD);

ref = valid_reference();
EXPECT_EQ(run_controller(ref, 10).mode, V3_CONTROL_AUTO_TRACK);
ref.pose_epoch++;
EXPECT_TRUE(run_controller(ref, 10).status_flags & V3_STATUS_POSE_EPOCH_MISMATCH);

ref = valid_reference();
EXPECT_TRUE(run_controller(ref, 60).status_flags & V3_STATUS_WATCHDOG_HOLD);
EXPECT_FALSE(run_controller(ref, 151).fire_output);
```

The test fixture defines `valid_reference()` with matching epoch, zero angles and derivatives, all validity fields true, and defines `run_controller(reference, age_ms)` by setting `received_at_us = now_us - age_ms*1000` before calling `v3_aim_control_step` with `dt_s=0.002f`.

On the first no-target transition, assert the hold yaw/pitch equal the measured attitude, not zero.

- [ ] **Step 2: Write failing numerical-control tests**

Assert:

- `+5 deg` yaw position error produces positive yaw rate/current request;
- zero error and zero feedforward produce zero yaw output;
- zero pitch error produces zero pitch torque when gravity gain is configured zero;
- yaw wrap from `+179 deg` actual to `-179 deg` target yields `+2 deg`, not `-358 deg`;
- saturation sets the correct flag and clamps output;
- mode/epoch/watchdog transition resets integrators;
- derivative uses measured `dt_s`, not an assumed loop period.

- [ ] **Step 3: Run and confirm controller symbols are absent**

Run `cmake --build firmware/gimbal_ec_v3/tests/host/build -j2`.

Expected: compile failure.

- [ ] **Step 4: Implement the reference evaluator and state machine**

For a synchronized valid reference:

```c
dt_ref = modular_us_delta(now_us, reference_time_ec_us) * 1e-6f;
angle_set = angle_ref + rate_ref * dt_ref + 0.5f * accel_ref * dt_ref * dt_ref;
rate_ff = rate_ref + accel_ref * dt_ref;
```

Reject `|dt_ref| > 0.050 s`. Use receive age—not trajectory timestamp—for the `50/150 ms` watchdog thresholds.

- [ ] **Step 5: Implement explicit-dt outer and inner loops**

Use the contract:

```text
rate_set = clamp(rate_ff + position_kp * position_error, ±rate_limit)
motor_output = rate_pid(rate_set - rate_actual, dt_s) + acceleration_kff * accel_ref
```

The PID clamps its integrator, applies anti-windup when output saturates, and exposes P/I/D contributions. Pitch gravity feedforward is `gravity_k * sin(pitch_motor_rad + gravity_offset_rad)` and defaults to `gravity_k=0`; there is no constant `+0.5` torque.

- [ ] **Step 6: Separate controller units from motor conversion**

Controller inputs/outputs remain radians, radians/second, and normalized `[-1,1]`. Add named conversion functions at the Gimbal integration boundary for yaw RPM/current and DM pitch velocity/torque; do not embed `22.75`, `57.6`, or integer-degree rounding inside the controller.

- [ ] **Step 7: Run host tests and ARM build, then commit**

Run:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build -R v3_aim_control --output-on-failure
make -C firmware/gimbal_ec_v3 -j2
```

Commit:

```bash
git add firmware/gimbal_ec_v3/App/Inc/V3AimControl.h firmware/gimbal_ec_v3/App/Src/V3AimControl.c \
  firmware/gimbal_ec_v3/tests firmware/gimbal_ec_v3/Makefile
git commit -m "feat(firmware): add absolute-angle cascaded controller"
```

---

### Task 13: Firmware UART DMA, 500 Hz Control, and 100/20 Hz State Publication

**Files:**
- Modify: `firmware/gimbal_ec_v3/Library/Inc/UART_miniPC.h`
- Modify: `firmware/gimbal_ec_v3/Library/Src/UART_miniPC.c`
- Modify: `firmware/gimbal_ec_v3/App/Inc/Gimbal.h`
- Modify: `firmware/gimbal_ec_v3/App/Src/Gimbal.c`
- Modify: `firmware/gimbal_ec_v3/App/Src/Data.c`
- Modify: `firmware/gimbal_ec_v3/App/Src/Status.c`
- Create: `firmware/gimbal_ec_v3/tests/host/test_v3_scheduler.cpp`

**Interfaces:**
- Consumes: shared parser, mailbox, aim-world state, and controller result.
- Produces: safe motor calls plus exact `0x81`, `0x82`, and `0x83` frames.

- [ ] **Step 1: Write failing scheduling and DMA-chunk tests**

Feed one reference frame split across DMA chunks of `7`, `19`, and `22` bytes and assert one publish. Test noise plus two frames in one chunk. For TX scheduling over one simulated second, assert `100` state frames, `20` telemetry frames, and one reply for every sync request.

- [ ] **Step 2: Run host tests and confirm integration helpers are absent**

Run `cmake --build firmware/gimbal_ec_v3/tests/host/build -j2`.

Expected: compile failure.

- [ ] **Step 3: Replace fixed-frame scanning with stream feeding**

Increase the RX DMA capacity to at least 128 bytes. In the UART idle handler, compute the actual received length before resetting DMA and feed exactly those bytes to `gimbal_v3_parser_feed_byte`. A valid `0x01` publishes to the mailbox; a valid `0x02` queues a sync response with `t2` captured at receive and `t3` captured immediately before encode.

- [ ] **Step 4: Add explicit protocol-mode compile configuration**

Use one build define:

```make
AIM_PROTOCOL ?= v3
ifeq ($(AIM_PROTOCOL),v3)
C_DEFS += -DAIM_PROTOCOL_V3=1
else
C_DEFS += -DAIM_PROTOCOL_V3=0
endif
```

V1 and v3 parsers may coexist during shadow testing, but only the explicitly selected mode may publish an active control reference.

- [ ] **Step 5: Make `Gimbal_Task` deterministic**

Use `vTaskDelayUntil` with a 2 ms period. Remove `DM_motor_enable` repetition and both `IMU_RequestData` calls from the loop. Each tick:

1. Snapshot aim-world attitude and mailbox command.
2. Compute measured `dt_s` from the microsecond timer.
3. Run `v3_aim_control_step`.
4. Apply mechanical limits.
5. Convert yaw output to the DJ speed/current boundary.
6. Convert pitch output to DM velocity/torque with `kp=0` for v3 rate control.
7. Store one coherent telemetry snapshot.

- [ ] **Step 6: Schedule state and telemetry without blocking control**

`Data_Task` wakes every 5 ms. With a monotonic tick counter it schedules state when `tick % 2 == 0` and telemetry when `tick % 10 == 5`, so their DMA windows do not collide. State has highest priority, queued sync response is second, and telemetry is third; a skipped telemetry slot increments a counter. UART text printing on this port is disabled in v3 mode.

- [ ] **Step 7: Populate state from inertia and diagnostics from motors**

`yaw_actual`, `pitch_actual`, rates, and Q14 quaternion come from `V3AimWorld`. Encoder and DM mechanical position appear only in `0x82`. Copy command sequence, command age, echo reference time, status flags, and saturation flags from the controller/mailbox snapshots.

- [ ] **Step 8: Run host tests and firmware build**

Run:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
```

Expected: no compiler warning from new v3 files; firmware image fits flash/RAM.

- [ ] **Step 9: Commit**

```bash
git add firmware/gimbal_ec_v3
git commit -m "feat(firmware): integrate v3 UART and timed control task"
```

---

### Task 14: Cross-End EC Simulator and Contract Test

**Files:**
- Create: `tools/v3_ec_simulator.cpp`
- Create: `tests/test_v3_end_to_end_pty.cpp`
- Modify: `tools/CMakeLists.txt`
- Modify: `tests/CMakeLists.txt`

**Interfaces:**
- Consumes: the same shared C codec, mailbox, aim-world math, and controller used by firmware.
- Produces: a deterministic PTY EC process for Linux integration tests and shadow debugging.

- [ ] **Step 1: Write a failing closed-loop PTY test**

Start the simulator at yaw `0.0`, send an angle-only `+5 deg` reference, step a deterministic first-order plant for one second, and assert:

```cpp
EXPECT_EQ(last_state.last_command_sequence, sent_sequence);
EXPECT_NEAR(last_state.yaw_rad, degrees_to_radians(5.0), degrees_to_radians(0.5));
EXPECT_NEAR(last_state.pitch_down_rad, 0.0, degrees_to_radians(0.1));
EXPECT_FALSE(last_state.status_flags & V3_STATUS_WATCHDOG_HOLD);
```

Stop commands and assert watchdog hold starts after 50 ms and fire is false.

- [ ] **Step 2: Run and confirm simulator target is missing**

Run `cmake --build build-v3 --target test_v3_end_to_end_pty -j2`.

Expected: build failure.

- [ ] **Step 3: Implement the simulator with no duplicate protocol logic**

The simulator accepts `--port`, `--rate-hz`, `--yaw-tau-ms`, and `--pitch-tau-ms`, uses the shared parser, answers time sync, evaluates commands with the firmware controller source, integrates the plant, and transmits real v3 state/telemetry frames.

- [ ] **Step 4: Test CRC, epoch, loss, and zero-command semantics end to end**

Add cases for corrupted reference rejection, epoch mismatch, yaw wrap, fragmented serial writes, `TARGET_VALID=false` hold, and “on target at nonzero yaw remains at nonzero yaw”.

- [ ] **Step 5: Run the full host suite and commit**

Run:

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
```

Commit:

```bash
git add tools/v3_ec_simulator.cpp tools/CMakeLists.txt tests/test_v3_end_to_end_pty.cpp tests/CMakeLists.txt
git commit -m "test(integration): add v3 EC simulator contract suite"
```

---

### Task 15: Hardware Shadow Mode and Ten-Minute Protocol Soak

**Files:**
- Create: `tools/analyze_v3_shadow.py`
- Create: `docs/tuning/v3-shadow-checklist.md`
- Modify: `app/frame_trace.cpp`
- Modify: `configs/live_mer139_v3.yaml`

**Interfaces:**
- Consumes: live v3 state/telemetry and shadow references with `CONTROL_ENABLE=0`.
- Produces: a machine-readable pass/fail report before any v3 motor actuation.

- [ ] **Step 1: Write analyzer tests against synthetic pass/fail CSVs**

Create `tests/test_analyze_v3_shadow.py` with cases that fail on CRC growth, state gaps over 30 ms, epoch mismatch, invalid quaternion norm, offset jitter over 1 ms, or a nonzero fire output in shadow mode.

- [ ] **Step 2: Run and confirm analyzer is missing**

Run:

```bash
python3 -m pytest tests/test_analyze_v3_shadow.py -q
```

Expected: import/file failure.

- [ ] **Step 3: Implement the analyzer with fixed thresholds**

Its final output contains exactly these keys:

```json
{
  "duration_s": 600.0,
  "state_rate_hz": 100.0,
  "max_state_gap_ms": 0.0,
  "crc_error_delta": 0,
  "drop_delta": 0,
  "epoch_mismatch_count": 0,
  "quaternion_invalid_count": 0,
  "clock_offset_jitter_ms": 0.0,
  "shadow_fire_output_count": 0,
  "pass": true
}
```

Pass criteria: duration at least 600 s, state rate 95–105 Hz, max gap below 30 ms, CRC error delta 0, epoch mismatch 0, invalid quaternion 0, offset jitter below 1 ms after warm-up, and fire output count 0.

- [ ] **Step 4: Flash parser/state firmware with motors disabled**

Build `AIM_PROTOCOL=v3`, flash the produced image using the team's normal STM32 procedure, physically lift the drive wheels/secure the gimbal, keep remote control outside auto mode, and verify `v3_control_enable: false` in the visual YAML before starting the application.

- [ ] **Step 5: Record and analyze a ten-minute live session**

Run the v3 application with `configs/live_mer139_v3.yaml`, save trace plus raw RX/TX, then run:

```bash
python3 tools/analyze_v3_shadow.py --trace build/live_mer139_v3_trace.csv \
  --output build/live_mer139_v3_shadow_report.json
```

Expected: `"pass": true`. If false, return to the responsible protocol/time task; do not enable control.

- [ ] **Step 6: Commit analyzer and checklist**

```bash
git add tools/analyze_v3_shadow.py tests/test_analyze_v3_shadow.py docs/tuning/v3-shadow-checklist.md app/frame_trace.cpp configs/live_mer139_v3.yaml
git commit -m "test(hardware): add v3 shadow soak gate"
```

---

### Task 16: Gun-Frame IMU Axis and Mounting Calibration Gate

**Files:**
- Create: `tools/check_v3_attitude.py`
- Create: `tests/test_check_v3_attitude.py`
- Create: `docs/tuning/v3-attitude-calibration.md`
- Modify: `firmware/gimbal_ec_v3/App/Src/V3AimWorld.c`

**Interfaces:**
- Consumes: state-frame quaternion/yaw/pitch/rates with motors disabled.
- Produces: a verified `q_sensor_from_gimbal` and a signed-axis report required before control is enabled.

- [ ] **Step 1: Write analyzer tests for the four manual motions**

Synthetic segments must enforce:

```text
left motion:  delta_yaw > +5 deg, |delta_pitch| < 1 deg
right motion: delta_yaw < -5 deg, |delta_pitch| < 1 deg
down motion:  delta_pitch > +5 deg, |delta_yaw| < 1 deg
up motion:    delta_pitch < -5 deg, |delta_yaw| < 1 deg
```

The analyzer also checks quaternion-derived yaw/pitch against transmitted actual angles within `0.2 deg`.

- [ ] **Step 2: Implement and unit-test the attitude checker**

Run:

```bash
python3 -m pytest tests/test_check_v3_attitude.py -q
```

Expected: all synthetic sign and cross-axis cases pass.

- [ ] **Step 3: Capture motor-disabled physical motions**

With ammunition removed and motor outputs disabled:

1. Hold still for 10 s.
2. Rotate gun left about 15 degrees and return.
3. Rotate gun right about 15 degrees and return.
4. Lower barrel about 10 degrees and return.
5. Raise barrel about 10 degrees and return.

Mark segment times in the trace and run the checker. Moving the chassis while keeping the gun inertially fixed must not appear as equivalent gun motion.

- [ ] **Step 4: Apply one fixed mounting rotation if required**

Edit only `k_q_sensor_from_gimbal` in `V3AimWorld.c`. Rebuild, recapture, and rerun until all four direction tests, cross-axis limits, quaternion agreement, and 60-second stillness pass. Do not compensate signs in visual YAML or UART code.

- [ ] **Step 5: Verify epoch reset behavior**

Trigger the explicit re-zero operation once. Assert epoch increments by one, yaw/pitch become zero at the current pose, old commands report epoch mismatch, and no fire output is possible.

- [ ] **Step 6: Record calibration and commit**

Document the final quaternion constants, physical IMU source, date, vehicle, and reports in `docs/tuning/v3-attitude-calibration.md`.

```bash
git add tools/check_v3_attitude.py tests/test_check_v3_attitude.py docs/tuning/v3-attitude-calibration.md firmware/gimbal_ec_v3/App/Src/V3AimWorld.c
git commit -m "calibration: verify v3 gun-frame attitude"
```

---

### Task 17: Enable and Tune RPS-Style Angle-Only Closed Loop

**Files:**
- Create: `tools/analyze_v3_step_response.py`
- Create: `tests/test_analyze_v3_step_response.py`
- Create: `docs/tuning/v3-angle-loop-tuning.md`
- Modify: `firmware/gimbal_ec_v3/App/Inc/Gimbal.h`
- Modify: `configs/live_mer139_v3.yaml`

**Interfaces:**
- Consumes: verified attitude, angle-only references, controller telemetry, and a secured unloaded gimbal.
- Produces: stable yaw/pitch inner-rate gains and outer-position gains with measured step-response evidence.

- [ ] **Step 1: Write and run step-response analyzer tests**

The analyzer computes final gain, rise time, overshoot, settling time, steady-state error, pitch cross-coupling, output saturation fraction, and loop-period statistics. A passing synthetic `+5 deg` yaw step must satisfy:

```text
final gain: 0.90 to 1.10
overshoot: <= 15 percent
steady-state error: <= 0.5 deg
pitch cross-coupling: <= 0.2 deg
control dt p99: <= 2.5 ms
```

Run `python3 -m pytest tests/test_analyze_v3_step_response.py -q`.

- [ ] **Step 2: Tune yaw rate inner loop with position gain zero**

Keep `yaw_position_kp=0`, command limited yaw rates of `±5`, `±10`, and `±20 deg/s`, and tune rate P first, then small I. Require symmetric speed, no sustained oscillation, saturation below 5%, and zero command settling below `1 deg/s`. Record every gain set and result.

- [ ] **Step 3: Tune pitch rate/torque inner loop with gravity gain zero**

Keep outer pitch gain zero. Test `±3`, `±6`, and `±10 deg/s`. Confirm zero velocity/zero error produces no upward creep. Only after stable bidirectional rate control, fit `gravity_k` and `gravity_offset_rad` from hold-current measurements at at least five pitch angles; replace no value with a constant unexplained torque.

- [ ] **Step 4: Tune yaw and pitch position outer loops**

Start with I and D disabled. Apply `±1`, `±3`, and `±5 deg` absolute inertial steps. Raise `position_kp` until response is fast but non-oscillatory, then add only the minimum integral needed for static error. Verify shortest-path yaw behavior across `±180 deg` in a simulator before any physical boundary test.

- [ ] **Step 5: Reproduce the original two open-loop complaints as closed-loop checks**

For a `+5 deg` then `-5 deg` absolute step:

- actual final yaw must be within 90–110% of command, not approximately half;
- pitch actual must remain within `0.2 deg` when pitch reference is unchanged;
- telemetry must show whether any residual is reference, position error, rate error, saturation, or mechanical limit;
- zero pitch reference change must not produce a fixed positive pitch torque.

- [ ] **Step 6: Enable visual angle-only control on a fixed target**

Set `v3_control_enable: true`, keep both derivative flags false, ammunition removed, and fire disabled. Verify acquisition, centered hold at nonzero absolute yaw, temporary target loss hold, reacquisition, and no zero snap.

- [ ] **Step 7: Run analyzer, document gains, and commit**

Run:

```bash
python3 tools/analyze_v3_step_response.py --trace build/v3_step_trace.csv \
  --output build/v3_step_report.json
```

Expected: report passes all fixed thresholds.

```bash
git add tools/analyze_v3_step_response.py tests/test_analyze_v3_step_response.py \
  docs/tuning/v3-angle-loop-tuning.md firmware/gimbal_ec_v3/App/Inc/Gimbal.h configs/live_mer139_v3.yaml
git commit -m "tune(control): validate v3 angle-only closed loop"
```

---

### Task 18: Add Tongji-Style Angular Velocity and Acceleration Feedforward

**Files:**
- Modify: `tasks/auto_aim/aimer.hpp`
- Modify: `tasks/auto_aim/aimer.cpp`
- Modify: `tracking/absolute_aim_reference.hpp`
- Modify: `tracking/absolute_aim_reference.cpp`
- Create: `tests/test_absolute_aim_trajectory.cpp`
- Modify: `tests/CMakeLists.txt`
- Modify: `configs/live_mer139_v3.yaml`

**Interfaces:**
- Consumes: deterministic target-state predictions and ballistic solutions at three future horizons.
- Produces: timestamped absolute yaw/pitch plus stable angular velocity and acceleration with independent validity flags.

- [ ] **Step 1: Write failing derivative tests**

Cover:

- constant `1 rad/s` yaw gives `yaw_rate=1`, `yaw_acc=0`;
- constant `2 rad/s²` yaw acceleration gives the expected rate/acceleration;
- yaw samples crossing `+pi -> -pi` remain continuous;
- a constant-range horizontal circular target changes yaw without artificial pitch rate;
- a fixed target produces zero derivatives;
- an invalid ballistic sample clears both derivative-valid flags.

- [ ] **Step 2: Run and confirm trajectory API is absent**

Run `cmake --build build-v3 --target test_absolute_aim_trajectory -j2`.

Expected: compile failure.

- [ ] **Step 3: Solve three future aim points from the same EKF state**

Add `AimTrajectory` containing samples at `t`, `t+h`, and `t+2h`, with `h=0.010 s`. Each sample independently predicts target geometry and solves ballistics; it does not use bbox displacement or measured gimbal motion.

- [ ] **Step 4: Compute wrap-safe forward derivatives**

After unwrapping yaw samples relative to the first sample:

```text
omega = (-3*a0 + 4*a1 - a2) / (2*h)
alpha = (a0 - 2*a1 + a2) / (h*h)
```

Apply the same formula after converting pitch to down-positive. Clamp derivatives to configured physical limits; a clamp clears the corresponding validity flag and records the reason rather than silently transmitting a false value.

- [ ] **Step 5: Add stateful derivative filtering and reset rules**

Use a first-order low-pass with a configured cutoff and measured frame `dt`. Reset filter state on target ID switch, tracker loss, epoch change, time-sync loss, ballistic invalidity, or a frame gap over 50 ms. The angle reference itself is never low-pass filtered by this derivative filter.

- [ ] **Step 6: Enable rate feedforward alone and validate**

Set:

```yaml
auto_aim:
  enable_velocity_feedforward: true
  enable_acceleration_feedforward: false
```

Use a moving-target replay and then a secured live test. Require lower mean lag without increasing overshoot beyond the Task 17 limit. If it fails, keep velocity invalid and correct the trajectory estimator before continuing.

- [ ] **Step 7: Enable acceleration feedforward and validate**

Only after velocity passes, enable acceleration. Start EC acceleration gain at zero, increase gradually, and require a measurable reduction in acceleration-phase error with no additional steady-state oscillation or saturation increase over 5 percentage points.

- [ ] **Step 8: Run trajectory and regression tests, then commit**

Run:

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 -R 'absolute_aim_trajectory|absolute_aim_reference|trajectory|fire' --output-on-failure
```

Commit:

```bash
git add tasks/auto_aim/aimer.* tracking/absolute_aim_reference.* tests/test_absolute_aim_trajectory.cpp tests/CMakeLists.txt configs/live_mer139_v3.yaml
git commit -m "feat(aim): add absolute angular trajectory feedforward"
```

---

### Task 19: Horizontal-Motion Regression, Full Acceptance, and Operating Guide

**Files:**
- Create: `tools/analyze_v3_tracking.py`
- Create: `tests/test_analyze_v3_tracking.py`
- Create: `docs/v3-operation-and-tuning.md`
- Modify: `README.md`

**Interfaces:**
- Consumes: fixed-target, step-response, replay, and live moving-target traces.
- Produces: final acceptance report and explicit operating/rollback instructions.

- [ ] **Step 1: Write tracking-analyzer tests**

The analyzer separates commanded pitch motion into ballistic/range contribution, target vertical-state contribution, and unexplained residual. Synthetic horizontal motion with constant height/range must have unexplained pitch drift below `0.2 deg`.

- [ ] **Step 2: Implement fixed acceptance metrics**

The report must include:

```text
yaw RMS error and p95 error
pitch RMS error and p95 error
reference-to-actual gain
lag estimate
overshoot
unexplained pitch drift during horizontal motion
watchdog/epoch/CRC/drop counts
saturation fraction
fire-request and fire-output gate counts
```

Pass limits: fixed-target yaw/pitch error `<=0.5 deg`, moving-target p95 error `<=1.0 deg`, horizontal-motion unexplained pitch drift `<=0.3 deg`, command gain `0.90–1.10`, CRC/epoch faults zero, and no fire output while any safety flag is active.

- [ ] **Step 3: Run the horizontal-motion test that originally failed**

Keep the target at nearly constant height and distance while it moves left/right. Confirm:

- red predicted frame does not rise from bbox horizontal movement alone;
- outgoing pitch reference changes only with logged ballistics/range or world-z state;
- actual pitch follows that reference without positive bias;
- yaw tracking no longer injects pitch through a shared PID state or pixel lead.

- [ ] **Step 4: Run loss, reacquisition, wrap, limit, and degraded-link tests**

Verify target loss hold, target ID switch reset, epoch reset rejection, yaw wrap, pitch/yaw mechanical limits, 50/150 ms watchdog behavior, deliberate CRC corruption, dropped state frames, and time-sync loss. Every case must produce the specified status flag and keep fire output false.

- [ ] **Step 5: Run the complete automated verification set**

Run:

```bash
cmake -S . -B build-final -DSF2_BUILD_TESTS=ON
cmake --build build-final -j2
ctest --test-dir build-final --output-on-failure
cmake -S firmware/gimbal_ec_v3/tests/host -B firmware/gimbal_ec_v3/tests/host/build-final
cmake --build firmware/gimbal_ec_v3/tests/host/build-final -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build-final --output-on-failure
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
python3 -m pytest tests/test_analyze_v3_shadow.py tests/test_check_v3_attitude.py \
  tests/test_analyze_v3_step_response.py tests/test_analyze_v3_tracking.py -q
```

Expected: all commands succeed with zero failing tests.

- [ ] **Step 6: Write the operating and rollback guide**

Document exact build commands, configuration mode, required attitude calibration, gain locations, shadow procedure, angle-only procedure, feedforward enable order, trace meanings, fire gates, and explicit rollback to `legacy_relative_v1`. State that rollback requires an operator/configuration change and restart; it is never automatic.

- [ ] **Step 7: Generate final reports and commit**

Run:

```bash
python3 tools/analyze_v3_tracking.py --trace build/v3_horizontal_trace.csv \
  --output build/v3_horizontal_report.json
```

Expected: `"pass": true`.

Commit:

```bash
git add tools/analyze_v3_tracking.py tests/test_analyze_v3_tracking.py docs/v3-operation-and-tuning.md README.md
git commit -m "docs: finalize v3 acceptance and operation guide"
```

## Mandatory Review Checkpoints

1. After Task 5: visual protocol/time/PTY review; no firmware motor work depends on an untested wire format.
2. After Task 10: firmware decoder/mailbox review; no decoded command may move a motor.
3. After Task 14: complete Linux end-to-end contract review.
4. After Task 15: ten-minute hardware shadow report must pass.
5. After Task 16: gun-frame quaternion/sign/epoch report must pass.
6. After Task 17: angle-only closed loop must pass before derivative flags are enabled.
7. After Task 18: velocity must pass before acceleration is enabled.
8. After Task 19: final live acceptance and rollback documentation.

## Protocol Spec Coverage

| Approved spec area | Implemented and verified by |
|---|---|
| Frame envelope, fixed point, endian, CRC and golden vector | Tasks 2–3, 10 |
| Reference `0x01` flags and lost-target semantics | Tasks 8–10, 12, 14 |
| State `0x81` and inertial quaternion/angles | Tasks 4–5, 11, 13 |
| Telemetry `0x82` and execution observability | Tasks 9, 12–13, 17 |
| Time sync `0x02/0x83` and wrap-safe timestamps | Tasks 4–5, 13–15 |
| Epoch, sequence, CRC and watchdog rejection | Tasks 3, 10–14, 19 |
| Fire request versus EC final gate | Tasks 9, 12, 19 |
| 100/100/20 Hz scheduling and bandwidth behavior | Tasks 5, 13, 15 |
| Explicit v1/v3 migration without silent fallback | Tasks 6, 9, 13, 19 |
| RPS angle-only then Tongji derivative rollout | Tasks 17–18 |
| Fixed-target, open-loop complaint and horizontal-motion acceptance | Tasks 17 and 19 |

## Definition of Done

- The old v2 visual and EC directories are unchanged.
- `Autoaim_workv3` builds the visual application and the STM32 firmware from its own tree.
- Visual and firmware use the same shared C wire codec and pass the approved golden vector.
- V3 target state and aim solution remain in `aim_world` through final command generation.
- Centered aim at a nonzero attitude transmits that nonzero absolute attitude, not zero.
- EC inertial state, motor diagnostics, command reference, error, and output are independently observable.
- A `±5 deg` step executes within 90–110%, and an unchanged pitch reference does not rise more than `0.2 deg`.
- Horizontal target motion does not create unexplained upward red-frame or pitch-reference drift.
- Watchdog, epoch, CRC, limits, and fire gates behave exactly as the approved protocol specifies.
- Angle-only control is usable independently; velocity and acceleration feedforward can each be disabled without changing the absolute-angle contract.
