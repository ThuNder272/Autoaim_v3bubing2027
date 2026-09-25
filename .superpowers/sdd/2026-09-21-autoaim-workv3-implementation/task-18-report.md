# Task 18 software implementation report

Status: software trajectory and derivative feedforward implemented and verified. **HARDWARE_GATE_PENDING**: Task 17 angle-only physical acceptance has not happened. No motor motion, live feedforward, fire, gain tuning, or measured moving-target performance is claimed.

Base: `c4a0118` on `feature/absolute-inertial-v3`.

## Design and changed files

- `tasks/auto_aim/aimer.hpp`, `tasks/auto_aim/aimer.cpp`: `AimTrajectory` holds three independently predicted and ballistically solved aim points, at `t`, `t+0.010 s`, and `t+0.020 s`, from copies of the same EKF target state. Candidate armor selection remains unchanged. The bridge can retrieve the trajectory of its selected armor.
- `tracking/absolute_aim_reference.hpp`, `tracking/absolute_aim_reference.cpp`: selected samples yield absolute yaw and down-positive pitch, wrap-safe forward velocity and acceleration, separate validity flags and reasons, raw physical-limit checks, and a derivative-only first-order filter using measured frame `dt`. Invalid ballistic samples, nonfinite values, time-sync loss, target/epoch changes, invalid time, and gaps over 50 ms reset filter history. A rate clamp invalidates both feedforward stages; an acceleration clamp leaves velocity independently valid. A clamped derivative is bounded and its reason is recorded. A zero absolute angle remains a valid direction.
- `tracking/auto_aim_bridge.hpp`, `tracking/auto_aim_bridge.cpp`: minimal additional integration surface approved in the SDD ledger. The selected candidate's three samples reach the reference generator. The filter resets when aim/tracker validity is lost; EC-owned epoch and target identity are supplied. Live stage flags and derivative settings are read from the V3 configuration.
- `app/runtime.cpp`: supplies actual clock-sync validity to the bridge alongside the EC-owned pose epoch and mapped reference time. This is needed for the time-sync reset rule.
- `io/gimbal_v3_link.cpp`, `tests/test_gimbal_v3_link_pty.cpp`: if clock sync expires between frame processing and transmission, the final wire reference clears both derivative validity flags, all four derivative fields, and fire request while preserving the absolute angle/hold fields. The PTY test decodes the actual sent frame.
- `tests/test_absolute_aim_trajectory.cpp`, `tests/test_absolute_aim_reference.cpp`, `tests/CMakeLists.txt`: derivative, ballistic, limit, reset, stage-gate, circular-target, and real process-frame integration tests.
- `configs/live_mer139_v3.yaml`: both feedforward flags, `v3_control_enable`, and `fire.enabled` remain false. Explicit zero derivative limits and cutoff leave any accidental stage change invalid until measured settings are supplied; no gains were guessed.
- This report.

The additional bridge/runtime files carry the selected Aimer candidate and real time-sync state. The link change closes the late sync-loss interval before wire transmission. No V2 or EC source changed.

## RED evidence

1. With `test_absolute_aim_trajectory.cpp` and its CMake target added, `cmake --build build-v3 --target test_absolute_aim_trajectory -j2` first exited 2 because the cached build had no target. `cmake -S . -B build-v3` exited 0. The repeated target build exited 2 with missing `AimTrajectory`, `TrajectoryReferenceContext`, `AngularDerivativeConfig`, and `AngularDerivativeFilter` types.
2. The Aimer integration test then made the same target build exit 2 at link with `undefined reference to auto_aim::Aimer::trajectory_for_armor(int) const`.
3. The real process-frame integration test made `cmake --build build-v3 --target test_absolute_aim_reference -j2` exit 2 because `AutoAimBridge::set_absolute_reference_context` accepted only three arguments; the new test supplied explicit time-sync validity.
4. The raw-spike test made focused CTest exit 8: low-pass filtering had hidden a `5 rad/s` raw yaw rate under the `1 rad/s` limit, leaving both validity flags and fire request true. Limit checks now precede filtering.
5. The disabled-stage test made focused CTest exit 8 because it observed a nonzero rate value with `velocity_valid=false`. Disabled stage fields are now zero. The nonfinite-current-sample test made focused CTest exit 8 because yaw was NaN; the invalid current sample now produces finite zero angles and `target_valid=false`.
6. `./build-v3/tests/test_gimbal_v3_link_pty --gtest_filter='GimbalV3LinkPtyTest.UnsyncedTransmissionClearsDerivativeFeedforwardAndFire'` exited 1 on the PTY-decoded frame: both derivative-valid flags remained true and four derivative values remained nonzero after time sync was lost. The final link guard now clears them before encoding.

## GREEN evidence

- `cmake --build build-v3 --target test_absolute_aim_trajectory test_absolute_aim_reference -j2`: exit 0.
- `ctest --test-dir build-v3 -R 'absolute_aim_trajectory|absolute_aim_reference|trajectory|fire' --output-on-failure`: exit 0, 4/4 passed.
- `cmake --build build-v3 -j2`: exit 0, including the runtime and all C++ test targets. Configure reported the existing optional Galaxy SDK fallback warning.
- `ctest --test-dir build-v3 --output-on-failure`: exit 0, 30/30 passed.
- `git diff --check`: exit 0.
- The focused unsynced PTY command above subsequently exited 0, 1/1 passed.

## Self-review and remaining work

The derivative filter does not modify absolute angles. It unwraps yaw across ±π, converts pitch from up-positive to wire down-positive before differentiating, checks raw derivative limits before any smoothing, and zeros disabled-stage fields. The circular-world-target test uses real target prediction and independent ballistic solves, and the process-frame test proves that selected candidates reach the reference output. A missing or invalid candidate clears feedforward and fire request.

The live derivative limits and cutoff deliberately remain zero pending measured physical parameters. A nonzero cutoff is exercised by tests, not tuned on hardware. The host bridge uses a target-name-plus-armor-slot key; tracker loss resets state before reacquisition. If the sender independently invalidates clock synchronization after frame processing, it clears derivative feedforward and fire on that wire frame; the bridge resets its filter on the next frame's sync status.

Task 15 real UART soak, Task 16 physical IMU/epoch calibration, and Task 17 unloaded angle-only tuning and acceptance remain pending. After those pass, set measured derivative limits and cutoff; enable velocity alone, run moving-target replay and a secured live test, and require lower mean lag without exceeding Task 17's overshoot limit. Only after velocity passes should acceleration be enabled, starting EC acceleration gain at zero and raising it gradually; require reduced acceleration-phase error without new steady-state oscillation or more than five percentage points additional saturation. Keep fire disabled throughout these staged tests until its separate gate is met.
