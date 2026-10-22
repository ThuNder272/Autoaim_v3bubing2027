# Progress Log

## Session: 2026-09-21

### Phase 1: Source Inventory and Constraint Recovery

- **Status:** complete
- **Started:** 2026-09-21
- Actions taken:
  - Received user approval of the v3 protocol.
  - Activated Superpowers `writing-plans` and persistent file planning.
  - Recorded approved architecture, known source findings, and open hardware validation question.
  - Mapped v2 CMake modules and existing GoogleTest coverage.
  - Mapped the STM32/FreeRTOS EC source boundaries relevant to UART, IMU, data, and gimbal control.
  - Inspected the legacy command, UART transport, pose-history, target-filter, aimer, and final bridge interfaces.
  - Identified the pixel-servo and pulse-modulation code as a legacy-only strategy rather than a basis for v3 control.
  - Inspected the EC UART DMA framing and both available IMU quaternion sources.
  - Identified the legacy RX buffer and packed-struct parser as incompatible with the 48-byte CRC-protected v3 frame.
  - Traced current auto-lock through relative command conversion, integer-degree yaw rounding, fixed pitch torque, PID, and motor CAN output.
  - Confirmed that the existing control task period is delay-driven and that v3 needs a deterministic timed controller.
  - Checked both Git working trees and found that the robot-tested state includes extensive uncommitted changes.
  - Decided that v3 bootstrap must snapshot current working trees with provenance instead of copying only committed HEAD files.
  - Verified the ARM cross-compiler is available and reviewed the existing host-test pattern used by `chain_debug_nx`.
- Files created/modified:
  - `task_plan.md` (created)
  - `findings.md` (created)
  - `progress.md` (created)

### Phase 2: Target Project Structure

- **Status:** complete
- Actions taken:
  - Locked a single repository layout containing the visual application, one shared pure-C wire protocol, and an isolated STM32 firmware snapshot.
  - Defined exact protocol, time-sync, transport, tracking-output, attitude, and controller interfaces.
  - Defined explicit legacy/v3 migration configuration with startup validation and no silent fallback.
- Files created/modified:
  - `task_plan.md`
  - `findings.md`
  - `progress.md`

### Phase 3: Detailed Test-First Implementation Plan

- **Status:** complete
- Actions taken:
  - Began converting the locked structure into test-first, reviewable implementation tasks.
  - Wrote 19 independently testable tasks covering snapshot, shared protocol, visual world tracking, firmware control, shadow mode, calibration, staged tuning, and final acceptance.
  - Corrected a clock-sync test vector, removed a duplicate visual command type, and phase-shifted state/telemetry DMA scheduling.
- Files created/modified:
  - `docs/superpowers/plans/2026-09-21-autoaim-workv3-implementation.md`
  - `task_plan.md`
  - `findings.md`
  - `progress.md`

### Phase 4: Plan Verification and Handoff

- **Status:** complete
- Actions taken:
  - Mapped all approved protocol sections to implementation tasks.
  - Scanned the plan for placeholders and duplicate/inconsistent command types.
  - Verified 19 task headings, 121 executable checkboxes, balanced Markdown fences, required sections, and clean placeholder scan.
  - Preserved the execution gate: no visual or firmware business code was changed in this planning phase.
- Files created/modified:
  - `docs/superpowers/plans/2026-09-21-autoaim-workv3-implementation.md`
  - `task_plan.md`
  - `findings.md`
  - `progress.md`

## Test Results

| Test | Input | Expected | Actual | Status |
|---|---|---|---|---|
| Protocol payload size check | Python `struct.calcsize` for all five payloads | 32, 44, 44, 8, 16 bytes | 32, 44, 44, 8, 16 bytes | Pass |
| Protocol CRC vector | Fixed `0x01` example | `0x7E3D` | `0x7E3D` | Pass |

## Error Log

| Timestamp | Error | Attempt | Resolution |
|---|---|---:|---|
| 2026-09-21 | Final verification one-liner failed with a Python nested-quote `SyntaxError` | 1 | Logged immediately; rerun with simpler `print` arguments rather than repeating the quoted expression |
| 2026-09-21 | Git bootstrap commit could not infer author identity | 1 | Configure `Codex <codex@local>` in this new repository only, leaving global Git configuration untouched |

## 5-Question Reboot Check

| Question | Answer |
|---|---|
| Where am I? | Planning complete; waiting for execution-mode selection |
| Where am I going? | Execute the approved plan task-by-task after user selection |
| What's the goal? | A complete implementation plan for a separate v3 project |
| What have I learned? | See `findings.md` |
| What have I done? | Approved protocol and persistent planning files are in place |

### Phase 5: Test-First Implementation and Review

- **Status:** in progress
- **Started:** 2026-09-21
- Actions taken:
  - User selected subagent-driven execution mode.
  - Loaded the subagent-development, isolated-workspace, TDD, and good-test requirements.
  - Created the plan-specific SDD ledger manually because the new v3 directory is intentionally not a Git repository until Task 1.
  - Completed the cross-task interface and per-task self-consistency scan.
  - Ruled that the new repository starts on `feature/absolute-inertial-v3`, while inherited baseline failures and physical-hardware gates remain explicit evidence rather than being hidden.
  - Repository initialization succeeded, but the first commit exposed a missing Git author identity; resolving it with repository-local identity only.
  - Created documentation bootstrap commit `3874642` on `feature/absolute-inertial-v3` and dispatched Task 1 snapshot/baseline implementation.
  - Completed Task 1 at `f81fded`: both dirty robot-tested trees were snapshotted with immutable provenance and independently reviewed.
  - Verified source status hashes remained unchanged and dry-run rsync showed no unaccounted source-file drift.
  - EC baseline cross-build passed and produced ELF/HEX/BIN. Visual configuration passed, while the inherited host GDAL/netCDF versus Conda libcurl ABI mismatch prevented the full visual link; 6 already-built tests passed and 13 were not runnable.
  - Completed and reviewed Task 2: shared pure-C v3 wire codec, CRC, all five fixed message layouts, and independent golden vectors.
  - Task 2 fix review required C11 enforcement plus independent fixed vectors and malformed-frame coverage; fix `a716e08` addressed all findings and focused CTest passed 1/1.
  - Completed and reviewed Task 3 at `6b2bcf9`: bounded allocation-free stream parsing, overlap resynchronization, error counters, and modular 16-bit sequence ordering.
  - Completed and reviewed Task 4 after one fix round: SI-domain C++ wrapper plus four-timestamp clock mapping with delayed-image support and a recent best-eight sample window.
  - Completed and reviewed Task 5 after recovering an interrupted implementer: real-PTY v3 serial link, state history/interpolation, clock sync, 100 Hz reference limiting, and EINTR/backpressure-safe writes.
  - Completed and reviewed Task 6: strict migration configuration, clean shadow-only v3 profile, and exhaustive real-YAML validation cases; runtime consumption remains explicitly scheduled for Task 9.
  - Completed and independently reviewed Task 7: the Target EKF now supports one consistent selected frame, keeps legacy gimbal self-motion compensation as a rollback path, and skips state/covariance rotation in `aim_world`.
  - Fresh Task 7 verification passed the full build and all 8 focused `aim_world_ekf`, `gimbal_frame_ekf`, association, sequential-update, and outpost regressions.
  - Completed and reviewed Task 8 after three focused test-repair rounds: v3 now emits angle-only absolute references from the world AimPoint, while the complete pixel-servo/pulse path remains isolated to legacy mode.
  - Task 8 behavioral coverage now traverses the real `AutoAimBridge::process_frame()` path and detects any eager execution of the legacy pixel-servo helper in v3 mode.
  - Completed and reviewed Task 9 after four safety-focused fix rounds: runtime now selects one transport, publishes v3 references on an independent 100 Hz schedule, supports shadow mode, traces coherent one-shot TX events, and gates fire on exact acknowledged wire-domain setpoints.
  - Task 9 added serialized cancellation, snapshot expiry with wire-completion reserve, bounded/drop-accounted trace records, shutdown tail draining, and canonical refresh identity so unchanged 210 FPS updates can accumulate stable evidence without transferring readiness to changed setpoints.
  - Fresh handoff verification passed the complete build, 5 focused v3/EKF/fire tests, and all 28 project tests with zero failures.
  - Execution paused after Task 9 for handoff; Task 10 is the next implementation task.
  - User resumed execution and requested completion of Tasks 10–18 under the same Superpowers task/review gates.
  - Completed and reviewed Task 10 after one fix round: firmware host tests now exercise the shared wire decoder and a HAL-free double-buffered command mailbox with wire-authoritative sequence validation, replay protection, and idempotent epoch handling.
  - Task 10 verification passed 10/10 firmware host tests, 2/2 shared protocol regressions, and the ARM firmware build.
  - Completed and reviewed Task 11 after two fix rounds: firmware now publishes calibrated `aim_world` gun attitude, down-positive pitch, body/Euler rates, pose epochs, and coherent INS sensor snapshots.
  - Task 11 hardened near-vertical singularity handling and added a monotonic sub-millisecond SysTick timestamp with tested zero/reload/pending-tick behavior; 15/15 focused host tests and the ARM build passed.
  - Completed Task 12 implementation at `8ef39fb` and safety fix round 1 at `6a3f814`: HAL-free cascaded absolute-angle controller, watchdog, numeric fail-safe, and windowed `dt_max` telemetry.
  - Independent review of Task 12 fix round 1 found two Important gaps: yaw/pitch mechanical hold shared one reason bit, and a null required-input FAULT could leave integrator/derivative history for the next TRACK.
  - Task 12 fix round 2 split yaw/pitch limit identities and routed every non-controller null input through a full controller-state reset.
  - Task 12 passed independent re-review and fresh verification: 28/28 focused controller tests, 53/53 firmware host tests, and ARM build exit 0. Task 12 is complete at `dd866f4`.
  - Completed and reviewed Task 13 after two fix rounds: exact-length DMA stream parsing, explicit v1/v3 ownership, deterministic 500 Hz control, and nonblocking wire-completion-driven 100/20 Hz publication.
  - Replaced the plan's physically invalid 5 ms send/drop slots with a bounded dispatcher because a 60-byte frame takes 5.208 ms at 115200 8N1. State remains highest priority, sync service is bounded, telemetry cannot starve, and coalescing is counted.
  - Restored vehicle power/manual/emergency motor ownership, moved sync `t2` capture ahead of generic HAL callbacks, and preserved v1 exact-length parsing.
  - Task 13 passed independent re-review and fresh verification: 63/63 firmware host tests; clean v3 ARM build 105,476 bytes; clean v1 ARM build 90,272 bytes. Task 13 is complete at `5a4fbf0`.
  - Completed and reviewed Task 14 after two fix rounds: deterministic Linux PTY EC simulator using the shared codec and firmware mailbox/aim-world/controller sources directly.
  - Hardened wrong-epoch watchdog semantics, synchronized fire-loss proof, bounded PTY process lifecycle and backpressure handling, wrap-safe sync timestamps, and drift-free 20 Hz telemetry across accepted control rates.
  - Task 14 passed fresh verification: 20/20 focused PTY tests, 29/29 visual tests, and 63/63 firmware host tests. Task 14 is complete at `f289b2a`.
  - Task 15 software passed independent review after fixes through `b04af05`: the shadow analyzer now rejects hidden/rejected unsafe states, stale telemetry, incomplete traces, and unsafe non-event status fields. Final analyzer 85/85 and CTest 29/29 passed; ten-minute IMU/UART hardware soak remains pending.
  - Task 16 attitude-checker software was independently reviewed and fixed at `4030f29`: stale-epoch rejection requires sent-command/EC response evidence, epoch reset is a single ordered increment, and full-gate stillness requires at least 60 seconds. Fresh focused verification: 40/40 tests passed. Physical IMU motions, mounting calibration, and epoch-reset bench evidence remain pending.
  - Task 17 is limited to software analyzers and a safe tuning procedure until Tasks 15–16 physical gates pass; live v3 control remains disabled and no unmeasured gains will be committed.
  - Task 17 software preparation passed independent review at `cd90f8d` after requiring zero derivative references on angle-only traces and proving ±180° yaw shortest-path behavior in the HAL-free controller test. Fresh focused verification: 28/28 analyzer tests and 1/1 yaw-wrap test. Real gain tuning and closed-loop acceptance remain pending.
  - Task 18 may add trajectory/derivative software, but live rate/acceleration feedforward will stay off until measured angle-only control passes on the robot.
  - Task 18 software passed independent review after fix `be98c27`: the reference timestamp uses the post-catch-up epoch without double-counting image latency, and acceleration-only limiting preserves the valid velocity filter. Fresh focused CTest 5/5. Live control/fire/feedforward remain off; physical validation remains pending.
  - Task 19 will complete software acceptance tooling and the operating guide without claiming final robot acceptance from synthetic traces.
  - Task 19 software passed independent review after fix `25194a6`: the tracking analyzer now audits every sent command, rejects IMU/attitude-invalid tracking intervals and EC drops, and computes metrics from separately clock-aligned command and feedback timelines. Fresh focused verification: 92/92 tracking/step tests. The real fixed/horizontal traces and physical acceptance remain pending.
  - Whole-branch review found five cross-task issues and a single final fix wave at `72f2256` addressed them: delayed camera/state bracketing, world-EKF reset on epoch changes, fail-closed clock-sync recovery, gravity-aligned heading-only re-zero, and coordinated firmware world/mailbox epoch reset. Scoped re-review found all five addressed with no new major finding.
  - Fresh final software verification: visual CTest 30/30, firmware host CTest 67/67, attitude/tracking Python 104/104, ARM V3 build exit 0. The implementer's six-suite Python run recorded 225/225. Live control, fire, and derivative feedforward stay disabled. Real UART soak, IMU calibration, angle-loop tuning and moving-target/fault-injection acceptance remain pending.

### Phase 6: NX Absolute-Angle Deployment Audit (2026-09-27)

- User requested continuation after finding that the previous NX launch command selected legacy relative yaw.
- Verified the currently reachable NX is `10.153.167.151`. Its `/home/nvidia/AutoAim_work_v2` has no V3 live config, uses relative yaw, and was not running `sf2_main` at inspection time.
- Next: inspect NX build dependencies and stage a separate V3 source tree while preserving both dirty worktrees and keeping control/fire disabled.
- Found that the separate V3 tree was already deployed and built on NX. Verified ARM ELF, matching key source hashes, config gates, and successful TensorRT engine probe. Added a symlink to the existing NX-local engine without modifying the v2 file.
- Audited the existing 8.09 s NX V3 trace: 830 V3 references sent, zero V3 state/telemetry received, all control/fire flags zero, no target-valid reference, no clean-shutdown marker. The analyzer rejects it. EC firmware readiness remains unverified.
- User clarified that another agent was generating a V3-only TensorRT engine and that V3 must have no V2 runtime/model dependency. The other agent is now stopped; its long-running `trtexec` builder remains active.
- Measured the old trace: ~5.3 FPS with ~178 ms median detector forward time. Added a V3 no-CPU-fallback regression test; observed it fail on the old behavior and pass after a V3-only TensorRT requirement in `YoloDetector`.
- Added a detector-only benchmark executable that uses the real V3 detector without opening the camera or serial link. Synchronized the V3 detector changes and benchmark to NX; ARM `sf2_main` and `sf2_detector_bench` both built successfully. The benchmark currently fails explicitly on the missing V3-local engine, confirming CPU fallback is prevented.
- Stopped the 25-minute level-3 TensorRT build and rebuilt V3-local FP16 engine at optimization level 0 in 82.22 s. Probe passed; promoted the checked `.build` output to `assets/rm4pt_best_nx_local.engine` as a regular file.
- Benchmarks on NX: synthetic detector 73.759 FPS / 10.2402 ms forward; MER-139 camera plus detector 70.1529 FPS over 100 frames / 10.2867 ms forward. Old fallback trace was 5.31 FPS / 178.36 ms forward. Confirmed engine and linked runtime have no V2 path.
- Ran 300 frames of the real V3 main loop with MER-139 and an isolated PTY EC simulator, never opening the physical serial port. Main exited 0, trace was complete, 475 V3 simulator state frames arrived, and effective post-startup FPS was 68.54. Profiler loop time stabilized near 14.59 ms/frame.

## Session: 2026-09-28 — Low FPS and Nonblocking Pose Design

- Audited ended NX trace at the new user-provided SSH address `10.153.75.154` without changing code, settings or robot processes.
- Confirmed ~22 FPS despite ~15 ms detector time, frequent missing-pose blocks, synthetic-epoch tracker resets, and disabled control. State gaps/epoch changes are observed; actual EC source unavailable.
- User approved nonblocking cached matching and requested synchronization to NX. Existing dirty TensorRT/benchmark/runtime/config-loader changes remain preserved.
- Using Superpowers brainstorming for the architectural change and planning-with-files for persistent state. Wrote `docs/superpowers/specs/2026-09-28-v3-nonblocking-pose-pipeline-design.md`; awaiting written design review before implementation planning/code.
- Initial atomic documentation patch failed on wrong progress context; confirmed no files changed, corrected context and retried.
- No implementation tests run, no runtime changes made, no NX files synchronized or programs started in this design step.
- Design self-review found no placeholder, safety contradiction or unbounded queue; repository diff check emitted no whitespace errors. The new-file no-index check returned 1 for its expected file difference and emitted no whitespace diagnostics.
- Committed only the new design document as `b1acc11`; existing code and planning-file changes were not staged into that commit. Written design confirmation is the current Superpowers gate.
- User confirmed the written design with “继续”. Wrote the four-task implementation/deployment plan and selected the earlier approved subagent-driven workflow. Work stays in the explicitly requested dirty V3 directory on its feature branch, preserving previous changes.
- Rebuilt dirty baseline, then CTest passed 31/31; pre-existing local Galaxy SDK warning unchanged. Task 1 selector implementation dispatched with TDD and no unrelated staging.
- NX read-only synchronization preflight found the same dirty runtime/detector files and no active robot program; saved source/config/binary hashes before any remote mutation. Dependency cache uses ARM TensorRT/CUDA, remote tests currently off.
- System Python baseline analyzer/attitude tests passed 217/217. The initial Conda/unittest attempt had missing-pytest imports; corrected the runner without changing dependencies or production code.
- Clarified short-outage HOLD to the user: preserve tracker memory, use fresh valid EC state for angle-only hold without target/fire; expired feedback revokes the visual snapshot. No change to the approved design.
- Task 1 bounded selector completed focused TDD: 24/24 real GoogleTests passed, including extreme full-clock ages. Independent task-scoped spec/quality review dispatched; Task 2 has not started.
- Task 1 independent gate approved both spec and quality, with no findings. Task 2 fresh implementer now integrating the production runtime/lifecycle path; optional small production coordinator is explicitly allowed for real bridge behavioral tests.
- User explicitly requested direct NX modification with no extra backup copies. Updated deployment spec/plan accordingly; exact-file/hash checks, independent ARM compilation and no robot activation still apply. NX has not yet been modified.
- Task 2 scoped verification passed 10/10 CTest executables and compiled sf2_main. Independent runtime/lifecycle review dispatched. Task 3 must include actual queued-frame drops on lifecycle invalidations, which selector clear alone does not count.

## Session: 2026-10-10 — V3-lite v1 Vision Cutover

- Replaced the visual wire path with fixed-size V3-lite v1 frames: 18-byte command, 24-byte pose, 10-byte sync request, and 18-byte sync response.
- Added CRC-16/CCITT-FALSE codec, stream parser, typed conversion, three-sample time synchronization, quaternion pose history/interpolation, epoch reset, ACK+1 command recovery, 100 Hz command limiting, and 50 ms pose freshness gating.
- Kept tracking in `aim_world`; velocity, acceleration, and telemetry are no longer serialized.
- Changed the only accepted runtime protocol to `absolute_inertial_v3_lite_v1`; old `absolute_inertial_v3` is rejected.
- Added `configs/live_mer139_v3_lite.yaml`; all active V3 configs now use `serial.control_enable` and keep `fire.enabled: false`.
- Removed the old visual V3 codec, serial implementation, simulator, and wire/end-to-end tests from the visual build. The old shared files remain only because the untouched firmware snapshot still references them; no visual CMake target links them.
- Renamed the runtime link to `GimbalV3LiteRuntimeLink`, which owns only `GimbalV3LiteLink`; the runtime can no longer emit the old 48/60/24/32-byte frames.
- User explicitly canceled NX synchronization. No remote files were changed and no robot process was started.
- Local full build passed after supplying the system-library `rpath-link` needed by this x86 host's pre-existing Conda/system libcurl split.
- Local CTest passed 25/25, including wire golden vectors, parser recovery, PTY link, clock sync, AimWorld/gimbal EKFs, pose lifecycle, runtime pipeline, config rejection, detector backend, and ballistics.

## Session: 2026-10-13 — V3-lite Firmware-Contract Hardening

- Locked the firmware COMMAND and SYNC_REQUEST golden bytes into tests and matched the EC command rejection rules, including reserved flags, nonzero epoch, yaw/pitch bounds, FIRE dependencies, and TARGET/reference-time coupling.
- Corrected the protocol boundary between internal down-positive pitch and firmware up-positive pitch in both directions; corrected quaternion-derived pitch and added adjacent-POSE yaw/pitch rate estimation with yaw wrap handling.
- Normalized rounded yaw into the wire domain `[-18000, 18000)`, including values immediately below positive 180 degrees.
- Split duplicate and reordered 32-bit POSE timestamps into separate counters.
- Hardened stream recovery to drop only the failed two-byte header, recover nested frames, and preserve bytes buffered after a recovered short frame.
- Isolated pose history by clock-sync generation and cleared stale state on generation changes; command transmission now rechecks state freshness, epoch, sync validity, and generation before and during the write.
- Wired `runtime.invert_yaw` to outgoing V3-lite commands only. Incoming pose and protocol definitions remain unchanged.
- Rejected all velocity/acceleration feedforward configuration for the only V3-lite transport; fire remains disabled.
- Added PTY coverage for pitch sign, angular rates, duplicate/reordered timestamps, yaw inversion, sync-generation invalidation, unavailable status, and freshness expiry.
- Independent review found no remaining Critical issue. The retained 16-bit state token can repeat only as a conservative fire-stability diagnostic edge; the V3-lite duplicate/reorder path itself uses the full 32-bit EC timestamp, and live fire remains out of scope and disabled.
- Fresh full build passed; CTest passed 25/25; `git diff --check` passed.
- `clang-format` is not installed on this host. IDE lint diagnostics could not resolve the CMake include paths/C++20 mode, while the authoritative full CMake build completed successfully.
- No NX synchronization, deployment, real-device startup, or firing action was performed.

## Session: 2026-10-13 — V3-lite SCAN Mode and Shared Protocol Document

- Added `GIMBAL_V3_LITE_MODE_SCAN = 4` to the active V3-lite contract and accepted it in POSE encoding/decoding without normalizing it to HOLD, FAULT, or MANUAL_IDLE.
- Kept values `5` and above illegal; tests now cover rejection on both POSE encode and valid-CRC POSE decode paths.
- Kept firing fail-closed outside TRACK. Added coverage for SCAN through both `V3RuntimePolicy` and the production `FireController::v3_fire_safe()` gate.
- Added the shared visual/EC protocol document at `docs/视觉电控_V3-lite通讯协议_v1.md`, including byte layouts, CRC, flags, pitch convention, time synchronization, parallel startup handshake, 50/150/500 ms state-machine timing, SCAN semantics, and bench acceptance steps.
- Independent read-only review found no blocking issue. Its handshake-order, 50 ms boundary, invalid-decode coverage, and production fire-gate coverage findings were corrected.
- Fresh full build passed; CTest passed 25/25; `git diff --check` passed; edited source/test files have no IDE lint errors.
- The retained firmware snapshot/full V3 path was not restored or modified. No NX synchronization, EC modification, deployment, real-device startup, or firing action was performed.
- Clarified the shared protocol pitch contract as up-positive/down-negative. The existing encoder already negates internal `pitch_down_rad` before writing `aim_pitch_cdeg`, so the wire sign was not inverted again.
- Searched `10.153.114.44` and found no pre-existing file with this name. Copied the updated document to `/home/nvidia/Autoaim_workv3/docs/视觉电控_V3-lite通讯协议_v1.md`; local and remote SHA-256 both are `7018e1eb083e7d35cda3b473f457d3ee30981d6ac8b4519acc53ba9f8586cd0d`.
- Diagnosed the reversed live pitch response: NX was still running the 2026-10-10 binary and its old codec serialized internal down-positive pitch without negation. The trace showed an above-target command near `-0.108 rad`, which the new up-positive EC contract correctly interpreted as a downward command.
- The latest trace contained 19,493 valid V3-lite state rows with `status_flags` in `{3, 7, 15, 19}`; all include `ZERO_READY` bit 1. `ZERO_READY` is EC-to-vision POSE status, not a visual-to-EC COMMAND field.
- Synchronized the current local source, configuration, tests, and documentation to `nvidia@10.153.114.44:/home/nvidia/Autoaim_workv3`, while preserving the NX ARM build directory, TensorRT models, and camera assets.
- Rebuilt `build/sf2_main` successfully on NX. The result is an ARM aarch64 executable dated 2026-10-13 21:05:21; `ldd` reported no missing dependency.
- Verified matching local/NX hashes for the V3-lite codec, link/runtime link, wire codec, live configuration, and shared protocol document. Confirmed `SCAN=4`, command pitch negation, and quaternion pitch negation in the synchronized NX sources.
- No `sf2_main` process was running during synchronization, and the rebuilt program was not started.
- Investigated the first post-sync live run with no prediction box and zero yaw/pitch. Its 568 unique frames included 84 detector hits, but every frame was blocked by `v3_pose_pending`; UART RX and clock sync were healthy while accepted POSE count stayed zero.
- A read-only two-second serial capture decoded 200/200 valid `0x81` POSE frames with zero CRC failures, `status_flags=0x03`, `ZERO_READY=1`, `pose_epoch=1`, and a valid near-unit Q14 quaternion. This disproved an EC wire-format or ZERO_READY failure.
- An isolated link diagnostic then reproduced 300/300 POSE frames being rejected. The cause was a stale NX `sf2_protocol` object: rsync preserved an older header timestamp, so the incremental build mixed old and new `GimbalPoseState` ABIs.
- Performed an NX `--clean-first` rebuild. Fresh diagnostics now decode the captured POSE correctly (`valid=1`, norm `0.999973`) and accept live feedback (`pose=129`, `invalid_pose=0`, CRC/type errors zero, clock sync valid).
- Rebuilt NX `build/sf2_main` is ARM aarch64 with build time 2026-10-13 21:16:53. It was not started automatically.
- The clean rebuild removed the separately built `build/sf2_trt_probe`, causing the next launch to fail closed even though the configured NX-local engine path and engine file were unchanged.
- Rebuilt `sf2_trt_probe` and validated `assets/rm4pt_best_nx_local.engine`: SHA-256 `ad80df0549817270a11026aba8cdaa6df7ed6c08c38a8603dcdd26abf8dfe9c6`, one CUDA device, input `[1,3,640,640]`, output `[1,25200,49]`, probe result `ok`.
- User confirmed that the current outgoing yaw command direction must be reversed while leaving POSE yaw unchanged. Changed only `configs/live_mer139_v3_lite.yaml` from `runtime.invert_yaw: true` to `false`.
- `test_v3_config` passed 1/1. Synchronized the config to NX; local and remote SHA-256 both are `c1d858804fbaa32870be62f46fd702f7259a84d4a302e40ceec211e13b98714a`. No rebuild is required and no program was started.

## Session: 2026-10-13 — Aim Grace Window for Brief Pose Loss

- User approved the previously pending 40 ms grace plan; implemented it test-first. The goal is to stop the 16°→14° reference yank caused by revoking the aim snapshot the moment frame-pose matching hiccups.
- `V3CommandPublisher::hold_last_aim()` marks the stored snapshot as held and resets fire readiness without dropping it, so the last valid aim keeps publishing with `TARGET_VALID=1`.
- The grace window is anchored to the last valid aim's age, not to the hold request, so repeated holds cannot extend it. The first publish more than `aim_grace_timeout` past the last update lazily drops the snapshot (generation bump + fire invalidation) and falls back to the existing fail-safe: current-attitude fill with `TARGET_VALID=0`.
- FIRE is forced low throughout the grace window on both the outgoing `fire_request` and the `fire_request_next_` latch, so a held aim can never carry FIRE=1.
- Runtime wiring: frame pose missing while the pose stream is still fresh and valid calls `hold_last_aim()`; a dead/stale pose stream still calls `clear()`. The debug status `NO_POSE_HOLD` became `POSE_GRACE` (state healthy, frame pose missing); genuine no-target still reports `HOLD`; epoch and clock-generation changes still hard-clear immediately.
- New config `serial.aim_grace_timeout_ms` (default 40). `configs/live_mer139_v3_lite.yaml` is untouched, so its published SHA-256 stays valid and the code default applies on the robot.
- Fixed a latent identity bug exposed by the new tests: `wire_identity()` never set `pose_epoch`, and the wire codec rejects epoch 0, so identities were always empty. Every `update()` therefore reset fire readiness — the fast refresh path was dead code and live FIRE could only pulse in the gap between frame updates. Identities now carry a placeholder epoch plus the real epoch byte and stay distinct across epoch changes.
- Added PTY-driven `tests/test_v3_command_publisher.cpp` (5 cases: hold-then-expire-to-attitude-fill, FIRE forced off while on target, identical-aim refresh keeps fire armed, update-after-hold resumes tracking, hard clear not deferred). Mutation checks confirmed the suite fails with a no-op `hold_last_aim()` and with the epoch-free identity.
- Local fresh build passed; CTest passed 26/26 (was 25/25).
- Synchronized the six changed source/test files to NX and rebuilt only `build/sf2_main` incrementally (no `--clean-first`; `sf2_trt_probe` untouched and still present). New ARM aarch64 binary dated 2026-10-13 22:49:48, BuildID `e89288090c75f4f3cff70d75c1e50ebb3ab0b7b2`. Local/NX source hashes match. No `sf2_main` process was running and the rebuilt program was not started.

## Session: 2026-10-14 — Predicted Aim During Tracker Temp-Lost (Pitch Square-Wave Fix)

- Analyzed the first live trace with the pose grace window (248 s, 2026-10-14 20:59). `POSE_GRACE` appeared (433 rows) and the old 16°→14° pose yank is gone; remaining pitch problems are target-side.
- Trace findings: `target_valid` flipped 1→0 804 times (~3.2/s); each 1→0→1 round trip swung the pitch command by >3° 83 times (median 7.6°, adjacent-row steps up to 32.9°); engage-to-TRACK pitch error exceeded 5° on 16 of 330 engages with post-engage pitch rates up to 301 dps. The harmful gaps had median duration 80 ms — inside the tracker's temp_lost budget (8 frames). Root cause: during temp_lost the tracker keeps predicting, but the aim path dropped the whole aim on `no_observation`/`detection_delta_gate`, so the runtime fell back to the attitude fill and the command square-waved between the aim angle and the current attitude. The -10° commands themselves were correct (target genuinely ~10° above the gimbal axis: `aim_center_y`≈126 vs image center 320); pitch actual is hard-limited to [-12°, +11°]. EC telemetry frames never arrived (`v3_telemetry_valid` all zero), so EC-side loop health is unobservable from the vision trace.
- User approved the fix plan: keep emitting the predicted aim during temp_lost (RPS26/Tongji TEMP_LOST behavior), never fire on it.
- `tracking/auto_aim_bridge.cpp`: the `no_observation` rejection was replaced — when no fresh observation exists but the tracker is still locked, the EKF-predicted aim is emitted with `aim_source="predicted"` (observed aims stay `"current"`), and the bridge forces the reference fire bit low for predicted aims. Tracker going fully `lost` still drops the aim via the existing locked gate; the temp_lost budget (default 8 frames) bounds the hold. `no_observation` disappears as a block reason; single-frame selection-gate flickers (`detection_delta_gate` etc.) are unchanged this round.
- Fire safety plumbing: the publisher recomputes the wire FIRE bit from its own controller gates, so the bridge bit alone cannot guarantee no-fire. Added `V3CommandSnapshot::fire_inhibited`: the publisher now suppresses both the outgoing fire bit and the `fire_request_next_` latch while the current snapshot is fire-inhibited; the runtime sets it from `track_result.aim_source == "predicted"`.
- Tests (test-first, both watched failing): `test_bridge_pose_lifecycle.cpp` gained `TempLostKeepsPredictedAimWithoutFireUntilBudgetExpires` (acquire → 4 blind frames each keep a predicted fire-free reference → budget expiry drops the aim → reacquisition returns to `current` with fire through; requires derivative-rate yaml keys so the trajectory path can carry fire at all). `test_v3_command_publisher.cpp` gained `FireInhibitedSnapshotSuppressesFireBit`. Mutation checks: letting predicted aims carry fire fails the bridge test; removing the publisher `fire_inhibited` gates fails the PTY test. Real implementations restored afterwards.
- Local full build passed; CTest passed 26/26.
- Synchronized the five changed files to NX (current address `10.153.243.190`; the handoff's `10.153.114.44` no longer routes — the NX changed IP) and rebuilt only `build/sf2_main` incrementally. New ARM aarch64 binary dated 2026-10-14 21:33:27, BuildID `e017c61ee3e71320508dfa2a364012d9398b764f`; `sf2_trt_probe` untouched; local/NX source hashes match; the program was not started.
- Field verification for the next run: watch `aim_source` (expect a `predicted` cluster where the square waves used to be), `target_valid` flip count (was 804), pitch reference steps >4° (was 231), and engage-time pitch error (16 engages >5°).

## Session: 2026-10-14 深夜 — 串口链路排障与换口

- After the temp-lost fix build, three live attempts (21:45, ~21:57–23:01, ~23:26) all received zero serial bytes; `status=NO_POSE` throughout, detection and pipeline otherwise healthy.
- Ruled out software: raw byte reads and hand-crafted SYNC_REQUEST probes (correct frame format from the wire codec) bypassing the program saw zero bytes in both directions. No flow control, port opens cleanly, baud 115200 confirmed via stty.
- Ruled out permissions (chmod verified) and NX port hardware duplication: passive + active probes on both `/dev/ttyTHS1` and `/dev/ttyTHS2` return zero bytes, so two independent UARTs are equally silent — the fault is on the shared path (EC not transmitting, or cable/connector toward the EC). TIOCOUTQ is unimplemented on this tegra driver, so TX-drain could not be verified in software; a physical loopback test remains available if needed.
- The NX rebooted twice during the window (21:10 and 22:57), which reset tty permissions and changed nothing about the silence.
- Wiring was moved to `/dev/ttyTHS2` per user; changed `serial.port` in `configs/live_mer139_v3_lite.yaml` from `/dev/ttyTHS1` to `/dev/ttyTHS2` (local + NX synced; new SHA-256 `b7b88789e8f09f2c9850506ae13a6f7295b07178aed2a70ece0898965e78a731`, replacing `c1d85880…`). Config-only change, no rebuild. `ttyTHS2` is `root:dialout` and the nvidia user is in dialout, so the start sequence's chmod line is no longer needed.
- Note: one failed run (21:45) predated a chmod redo, but chmod alone did not restore traffic — the physical-layer conclusion stands. Next action is on the robot side: confirm the EC is powered and its firmware runs, then probe the EC TX pin with a USB-TTL adapter or replace the cable.

## Session: 2026-10-22 — NX 故障，转电脑直连 C 板测试 + 双版本备份

- NX 故障送修，临时方案：C 板经 CH340 USB 串口线直连电脑，电脑（RTX 5060 Laptop）跑完整视觉程序。
- 确认电脑侧环境就绪：CH340 识别为 `/dev/ttyUSB0`（ubuntu22 在 dialout 组，无需 chmod）；大恒 SDK 已装（`/lib/libgxiapi.so`）；`assets/rm4pt_best.engine` 经 `sf2_trt_probe` 验证可加载（RTX 5060 + `.local_tensorrt/lib`）。注意测试时 MER-139 相机需从 NX 拆下插到电脑 USB3 口。
- 增量重建 `build-lite` 通过，ctest 全量 26/26。
- 双版本备份落地：commit `5da31ce` = 最后同步到 NX 的 v3-lite 状态（2026-10-14 21:33 NX BuildID `e017c61e…`），打 tag `nx-synced-20261014`；其后的提交为电脑测试版。物理备份在 `/home/ubuntu22/Astra/Autoaim_workv3_backups/`（git bundle 全量历史 + NX 版源码 tar + 电脑版全量 tar）。
- 已知单文件差异：`configs/live_mer139_v3_lite.yaml` 电脑仓库为 `/dev/ttyTHS1` 版（SHA `c1d858…`），NX 上 2026-10-14 深夜改过 `/dev/ttyTHS2`（SHA `b7b8878…`）；NX 回来同步时以 NX 实际接线为准，勿直接覆盖。
- 新增 `configs/pc_live_mer139_v3_lite.yaml`（port=/dev/ttyUSB0、engine=rm4pt_best.engine、trace 落 build-lite）与 `docs/nx_sync_procedure.md`（NX 恢复后的同步手册）。
- 电脑运行：`LD_LIBRARY_PATH=$PWD/.local_tensorrt/lib ./build-lite/sf2_main configs/pc_live_mer139_v3_lite.yaml`。前提：C 板固件为 V3-lite 协议；若 `/dev/ttyUSB0` 仍收不到 V3 状态，按 2026-10-14 结论优先查电控发送侧。
- 修复电脑端相机 fatal：`cmake/FindGalaxySDK.cmake` 需要 `GxIAPI.h` 头文件，系统只装了运行库（`/lib/libgxiapi.so`），头文件在 `/home/ubuntu22/GalaxySDK-2.6.2606.9251/inc`。以 `GXIAPI_ROOT=/home/ubuntu22/GalaxySDK-2.6.2606.9251` 重新配置 build-lite 后 `SF2_HAVE_GALAXY` 生效。`sf2_detector_bench --camera` 验证：相机打开 + TensorRT 推理 30 帧约 90.4 FPS，RPATH 生效无需 LD_LIBRARY_PATH。新增 `run_sf2_pc.sh`（带 SDK 路径重编并启动，缺省 pc_live 配置）。
