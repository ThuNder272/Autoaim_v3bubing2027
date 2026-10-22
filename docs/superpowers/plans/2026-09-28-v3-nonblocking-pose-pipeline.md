# V3 Nonblocking Pose Pipeline Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Remove blocking pose waits without mispairing images/attitudes or weakening safety, preserve tracking across brief pose outages, and synchronize verified visual changes to NX.

**Architecture:** A bounded pending-frame queue in the existing visual thread selects the latest image with a usable interpolated pose. UART reader and 100 Hz publisher remain independent. Epoch changes, clock changes, expired observations and diagnostic-only frames cannot continue stale target/fire authorization.

**Tech Stack:** C++20, OpenCV, existing GimbalV3Link and AutoAimBridge, GoogleTest/PTY, Python pytest (including unittest fixtures), CMake, SSH/rsync.

**Spec:** `docs/superpowers/specs/2026-09-28-v3-nonblocking-pose-pipeline-design.md` (approved by user's “继续” on 2026-09-28).

## Global Constraints

- At most 4 pending image/detection units; maximum image age 50 ms, measured with full steady-clock time.
- One-shot pose queries; no polling sleep, extrapolation, latest-attitude substitution, or new worker threads.
- Keep image, detections, source ID/time, epoch and clock generation coherent; consume increasing source timestamps at most once.
- Missing epoch is optional, not synthetic zero. Real EC epoch 0 remains valid.
- Short same-epoch pose outages preserve tracker state; true epoch changes reset; 150 ms without matching observations expires continuity and causes one recovery reset.
- No ready image revokes old target/fire immediately; fresh valid-state hold has no target/fire/derivatives. Publisher remains 100 Hz with existing safety checks.
- Keep legacy behavior and production control/fire/feedforward, model, engine, camera exposure and UART protocol unchanged.
- Preserve all pre-existing dirty changes. User explicitly selected this directory; work in place on `feature/absolute-inertial-v3`, not main/master, rather than move their dirty working snapshot into another checkout.
- Task-owned changes must be reviewed against the dirty baseline, not silently include unrelated pre-existing edits. Do not stage/commit another session's changes; controller will package task diffs if protected Git writes are unavailable.
- Only directly update exact reviewed files in `/home/nvidia/Autoaim_workv3` at `nvidia@10.153.75.154`, after current-hash comparison. User explicitly revoked extra backups; do not create backup copies/directories. No remote robot restart, motion, config enabling, firmware flashing or asset/log overwrite.

## Execution choice and ownership

Use the user's previously selected subagent-driven execution, not a new permission prompt. Tasks 1–3 run sequentially with fresh implementers and task-scoped spec/quality reviewers. Task 4 is the controller's authorized deployment workflow after software and broad review. Controller owns plan/ledger/report collection; workers must not spawn agents or operate the robot.

### Task 1: Bounded pending-frame selector

**Files:** Create `app/v3_frame_pipeline.hpp`, `app/v3_frame_pipeline.cpp`, `tests/test_v3_frame_pipeline.cpp`; modify `app/CMakeLists.txt`, `tests/CMakeLists.txt` without dropping existing detector-test registration.

**Interfaces:**

```cpp
struct V3PendingFrame {
  cv::Mat image;
  std::vector<vision::Detection2D> detections;
  std::uint64_t frame_id = 0;
  std::chrono::steady_clock::time_point timestamp;
  std::uint64_t clock_generation = 0;
  std::optional<std::uint16_t> pose_epoch;
  FrameTimings detector_timings;
};
struct V3FrameContext {
  std::chrono::steady_clock::time_point now;
  bool clock_sync_valid = false;
  std::uint64_t clock_generation = 0;
  std::optional<io::GimbalV3StateSample> state;
  std::chrono::milliseconds state_timeout{50};
};
struct V3MatchedFrame { V3PendingFrame frame; io::GimbalV3Pose pose; };
struct V3FramePipelineCounters {
  std::uint64_t dropped_expired = 0, dropped_overflow = 0;
  std::uint64_t dropped_generation = 0, dropped_epoch = 0;
  std::uint64_t dropped_superseded = 0;
};
class V3FramePipeline {
public:
  using PoseLookup = std::function<std::optional<io::GimbalV3Pose>(std::uint32_t)>;
  void enqueue(V3PendingFrame frame);
  std::optional<V3MatchedFrame> take_latest_ready(
    const V3FrameContext & context, const PoseLookup & lookup);
  void clear();
  std::size_t pending_size() const;
  const V3FramePipelineCounters & counters() const;
};
```

Private storage is a deque and last-consumed timestamp. Units must own immutable image content; clone on admission if needed. Expose only production-used methods, not test hooks. Runtime will validate current link generation/state again after selection.

- [ ] Write a real-selector behavioral test first, run the RED state before implementation. Start with an existing compilable test probe that names missing behavior, then add the public API and additional cases; missing-header/compiler errors alone do not constitute the full RED evidence.

```cpp
TEST(V3FramePipeline, LatePoseConsumesOriginalImageOnce) {
  // Fixture admits image ID 10 at t, with pixel (0,0) = 17 and one detection.
  // At t+15ms lookup returns null: no match, pending_size()==1.
  // After arrival, t+25ms lookup returns epoch 7/generation 2 pose at t.
  // Expect source ID 10, original timestamp/pixel/detection, pending_size()==0.
  // A second take must not return the same observation.
}
```

- [ ] Add hand-derived fixtures for capacity (fifth insertion drops oldest), expiry at 50 ms, future timestamps, latest-ready choice retaining newer pending units, stale/invalid state, generation and epoch mismatch, genuine epoch 0, source-time monotonicity and query wrap. Lookup fixtures must validate query time and matching epoch/generation, not blindly return a pose for any image.
- [ ] Implement admission/pruning/selection: discard invalid units, search newest to oldest, select one matching usable pose, remove it and older units, retain newer unready units. Single lookup per candidate, bounded by capacity.

```cpp
const auto query = static_cast<std::uint32_t>(
  std::chrono::duration_cast<std::chrono::microseconds>(frame.timestamp.time_since_epoch()).count());
if (context.now < frame.timestamp || context.now - frame.timestamp >= std::chrono::milliseconds(50)) {
  // Remove and count as expired; no lookup or consumption.
}
```

- [ ] Build/run `test_v3_frame_pipeline` in `build-final`, record RED/GREEN and self-review in the task report; retain baseline dirty files. Commit only task-owned changes when staging can exclude prior hunks; otherwise report an uncommitted reviewed diff to controller.
- [ ] Receive task-scoped spec and quality review before Task 2.

### Task 2: Runtime integration and tracking lifecycle

**Files:** Modify `app/runtime.hpp`, `app/runtime.cpp`, `tracking/auto_aim_bridge.hpp`, `tracking/auto_aim_bridge.cpp`, `tests/test_v3_runtime_policy.cpp`, `tests/test_bridge_pose_lifecycle.cpp`; create `tests/test_v3_runtime_pipeline.cpp` if integration fixture needs a separate file and register it in `tests/CMakeLists.txt`.

**Consumes:** Task 1 types and selector; existing `pose_at()`, `pose_usable()`, independent publisher, exact frame-reference time behavior.

**Produces:** Runtime uses selector without sleep; `AutoAimBridge::reset_tracking()` resets the existing world estimation/candidate/derivative lifecycle (factor the existing epoch-change reset body). The runtime owns last matched time, last authoritative epoch and true-epoch/long-outage reset counts for Task 3 to expose.

**Testability ruling:** Runtime constructs real camera/detector dependencies. If needed, extract a small production-used `app/v3_tracking_session.hpp/.cpp` coordinator for selection/revalidation/lifecycle and register it in `app/CMakeLists.txt`. Tests must call this same production path with the real bridge, not reproduce runtime logic in test-only code. Keep publication and legacy execution in Runtime; do not create a second processing architecture.

- [ ] Add RED real-PTY policy test: synchronized link with no future bracket returns null promptly, rather than waiting ~30 ms; sending the later bracket then permits a subsequent query. Replace old blocking-wait expectation with the pending-selector behavior, not a source-text test.
- [ ] Add RED bridge/runtime behavior proving repeated unavailable pose does not change epoch or reset tracking, confirmed new epoch and genuine zero do, and a 150 ms interruption resets only on recovery. Test actual tracking output/target continuity rather than constructor-count mocks.
- [ ] Implement one-shot policy and main-loop selection, preserving all legacy code and the pre-existing optional `aim` YAML guard.

```cpp
std::optional<io::GimbalV3Pose> V3RuntimePolicy::frame_pose(
  const io::GimbalV3Link & link, std::uint32_t time_us) const {
  return link.clock_sync_valid() ? link.pose_at(time_us) : std::nullopt;
}
// In V3 runtime: record generation before acquisition; detect; enqueue only
// admissible context; select latest ready; recheck link/state/generation.
// Only then set pose/context and process the selected original bundle.
// No selected bundle: do not call bridge.process_frame() or pass epoch 0.
```

- [ ] Reset only for confirmed world changes or expired continuity. Invalidate pending/cache/publisher on clock change before reuse; a recovery cannot transfer previous fire readiness. Empty detections with valid matched pose must still advance the normal target-loss path.
- [ ] Waiting uses fresh hold or publisher clear, without target/fire/derivatives. Keep publisher transaction cancellation, snapshot expiry, exact ACK and shutdown draining; do not extend stale aim with a fresh capture timestamp.
- [ ] Keep image/detections/timestamp variables used downstream from the same selected bundle. Preserve current capture ID/time separately for diagnostics; no stale polygon on a different image. If no selection, use current image/detections with a diagnostic-only empty TrackResult and explicit pending/unavailable reason.
- [ ] Run selector, policy, bridge, reference/trajectory, fire, end-to-end PTY focused tests; report RED/GREEN and source ownership. Obtain task review before Task 3.

### Task 3: Coherent diagnostics, performance analysis and whole-software verification

**Files:** Modify `app/runtime.cpp`, `app/runtime.hpp`, `app/debug_frame_state.hpp`, `app/frame_trace.hpp`, `app/frame_trace.cpp`, `app/display.cpp`, `app/profiler.hpp`, `app/profiler.cpp`, relevant existing trace/analysis tests; create `tools/analyze_v3_pipeline.py`, `tests/test_analyze_v3_pipeline.py` and a focused C++ trace test if none covers new columns. Register only necessary tests.

**Consumes:** Task 1 counters and Task 2 selected-bundle identity/lifecycle counters.

**Counter integration:** If Task 2's production coordinator clears pending frames during epoch/generation/sync invalidation, include `app/v3_tracking_session.hpp/.cpp` in this task solely to account for those actual reason-specific drops. Do not silently omit them from combined runtime diagnostics, double-count them, or change tracker behavior for telemetry.

**Produces:** Append columns (never reorder existing columns): `v3_capture_frame_id`, `v3_capture_time_s`, `v3_tracking_source_frame_id`, `v3_tracking_updated`, `v3_source_age_ms`, `v3_tracking_fps`, `camera_read_ms`, `pose_lookup_ms`, `wait_key_ms`, `v3_pending_frames`, `v3_dropped_expired`, `v3_dropped_overflow`, `v3_dropped_generation`, `v3_dropped_epoch`, `v3_dropped_superseded`, `v3_epoch_resets`, `v3_gap_resets`. Legacy/default rows use zero IDs and invalid source age -1.0. Existing `frame_id`/`timestamp_s` identify the image whose detections/PnP/overlays are recorded; the capture columns identify the loop's newest acquisition.

- [ ] Add RED real serialization/parse tests for a delayed matched source, detection-only row, repeated transaction rows and shutdown rows. Test consumer-visible column/value relationships, not source grep.

```python
def test_duplicate_tx_rows_do_not_inflate_tracking_rate(self):
    # Fixture: captures at 0.00, 0.02, 0.04; matched sources 1, 2;
    # same second matched row repeated for additional UART transactions.
    # analyze_pipeline(path): captured_frames==3, matched_updates==2,
    # camera_detector_fps==50.0; no duplicate source counted as new update.
    report = analyze_pipeline(self.write_fixture())
    self.assertEqual(report["captured_frames"], 3)
    self.assertEqual(report["matched_updates"], 2)
    self.assertAlmostEqual(report["camera_detector_fps"], 50.0)
```

- [ ] Serialize/reset all diagnostics consistently; keep profiler detection throughput based on actual captures, tracking throughput based on actual distinct consumption. Record detector timings for the source bundle in image rows, current loop totals separately; explicitly document that previous-bundle detector time is not this loop's full timing decomposition.
- [ ] Display source age/ID, detection FPS and tracking FPS. Draw all overlays only on their own image and retain detection-only yellow boxes during pending pose.
- [ ] Implement `analyze_pipeline(path: Path | str) -> dict`, CLI `--trace PATH` with JSON stdout. Required-column or malformed/nonfinite/inconsistent identity errors fail explicitly, not a zero-valued apparent success. Report distinct capture/matched counts, their respective rates, source-age distribution, pose query timing, drop/reset totals and observed control/fire maxima. A matched row must have a positive matching source ID; never count SHUTDOWN or duplicate TX events as captures.
- [ ] Run fresh `cmake --build build-final -j2`, full `ctest --test-dir build-final --output-on-failure -j2`, all Python analyzer/attitude tests and compile syntax for the new script. Record exact commands and results, distinguish existing external warnings from new warnings, check unchanged production gates/assets and dirty-baseline preservation.
- [ ] Obtain task spec/quality review and then one broad final review over this plan's diff only, including uncommitted files and deferred findings. Fix important findings through the original implementer and scoped re-review, not controller shortcuts.

### Task 4: Direct NX update and ARM verification (user override: no backups)

**Files:** Create a deployment report under `docs/tuning/2026-09-28-nx-nonblocking-deployment.md`; exact remote manifest derives from reviewed Task 1–3 changed files and preserves overlapping pre-existing edits. Do not transfer local x86 binaries, `.git`, engine/assets, configs or traces.

**Interfaces:** NX target `nvidia@10.153.75.154:/home/nvidia/Autoaim_workv3`; standalone ARM build directory `build-nonblocking-v3`. Direct source update, no backup copies or directories, per user's explicit later instruction.

- [ ] Read-only SSH check of process list, Git diff/status, current source/config hashes and dependency cache. Compare relevant source to saved remote baseline; coordinate rather than overwrite new conflicting edits.
- [ ] Record exact manifest and pre-update hashes only; do not create backup source or binary copies. Explain that uncommitted prior source cannot be guaranteed recoverable.
- [ ] `rsync -av --relative` only exact reviewed relative source/document paths into the project. No `--delete`, no whole-tree mutation. Verify remote source hashes equal local manifest.
- [ ] Configure independent ARM CMake build using remote cache's already verified TensorRT/CUDA/SDK paths, not local x86 paths. Build `sf2_main` and necessary tests/PTY simulator without opening hardware ports; verify executable architecture and `ldd` has no missing/V2 dependency.
- [ ] If robot process is active, leave its running binary/process untouched and hand off new binary. If no process, directly install verified ARM binary at standard build path; do not start it. Confirm control/fire/feedforward remain unchanged and no asset/trace overwritten.
- [ ] Write report with manifest, binary/hash, tests, deployment state and explicit no-backup status. Do not promise recovery of uncommitted old files. Report measured software results without claiming real swing-mode detection recovery or a guaranteed FPS value.

## Preflight task boundaries

Task 1 owns selector/CMake registration; Task 2 consumes selector and owns runtime/lifecycle; Task 3 consumes runtime identities/counters and owns trace/display/analyzer. Shared files are handled sequentially; no parallel implementers. Task 4 deploys the reviewed result and adds no control behavior. Spec wins over conflicting plan examples, and controller must ledger any ruling before execution.
