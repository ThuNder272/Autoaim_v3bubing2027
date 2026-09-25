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

## Review fix round 1 — reference epoch and independent velocity filter

Independent review found two Important issues in commit `f556fc5`: sample[0] already included capture-to-processing catch-up, but the publisher sent the original frame timestamp, so EC extrapolation counted that time again; and an acceleration-only clamp returned an unfiltered, still-valid velocity and reset its history.

The corrected `AimTrajectory` records two times: `reference_epoch = frame + catch-up` and `sample_time = reference_epoch + configured prediction lead`. Sample[0] is solved at `sample_time`. The EC wire reference is stamped at `reference_epoch`, so its `now − reference_epoch` extrapolation advances the lead-adjusted angle only by time elapsed after catch-up. The bridge adds the catch-up offset to its EC reference timestamp and exposes the corresponding vision timestamp; runtime passes that timestamp in the publisher snapshot. The publisher/link then map that vision timestamp to EC time at transmission. This preserves the configured lead rather than extrapolating the captured frame twice. The bridge field is absent for hold/fallback references, which retain their existing frame-time behavior.

Runtime uses a small `V3RuntimePolicy::reference_vision_time_us` boundary to choose the trajectory epoch only when an absolute reference is present. Its test also covers hold fallback and a valid modular timestamp of zero, and makes the runtime-to-publisher selection reviewable. This adds `app/runtime.hpp` and `tests/test_v3_runtime_policy.cpp` to the fix scope.

An acceleration-only clamp now updates and retains the first-order velocity filter using measured frame `dt`, leaves velocity independently valid, invalidates acceleration, resets only acceleration-filter history, and clears fire request. A rate clamp still invalidates both derivative stages and resets all derivative state.

### RED evidence

- `cmake --build build-v3 --target test_absolute_aim_trajectory -j2 && ./build-v3/tests/test_absolute_aim_trajectory --gtest_filter='AbsoluteAimTrajectory.AccelerationClampStillFiltersValidVelocity'`: build exited 0; the focused test exited 1. On frame two, `yaw_rate_rad_s` was raw `1` rather than the filtered value below `0.2`.
- After adding the delayed-frame EC test and compiling the real `V3AimControl.c` into its test target, `cmake --build build-v3 --target test_absolute_aim_trajectory -j2` exited 2: `AimTrajectory` lacked `reference_epoch` and `sample_time`.
- `cmake --build build-v3 --target test_absolute_aim_reference -j2` exited 2: the real process-frame result lacked `absolute_reference_vision_time_us`.
- `cmake --build build-v3 --target test_v3_runtime_policy -j2` exited 2: the runtime test could not find `V3RuntimePolicy::reference_vision_time_us`.

### GREEN evidence

- `cmake --build build-v3 --target test_absolute_aim_trajectory test_absolute_aim_reference -j2`: exit 0.
- `./build-v3/tests/test_absolute_aim_trajectory --gtest_filter='AbsoluteAimTrajectory.AccelerationClampStillFiltersValidVelocity:AbsoluteAimTrajectory.DelayedFrameUsesCatchUpEpochForECEvaluatedAngle'`: exit 0, 2/2 passed.
- `./build-v3/tests/test_v3_runtime_policy --gtest_filter='V3RuntimePolicy.PublishesSelectedTrajectoryEpochButUsesFrameTimeForHold'`: exit 0, 1/1 passed.
- `ctest --test-dir build-v3 -R 'absolute_aim_trajectory|absolute_aim_reference' --output-on-failure`: exit 0, 2/2 targets passed.
- `cmake --build build-v3 -j2`: exit 0.
- `ctest --test-dir build-v3 -R 'absolute_aim_trajectory|absolute_aim_reference|trajectory|fire|v3_runtime_policy' --output-on-failure`: exit 0, 5/5 targets passed.
- `ctest --test-dir build-v3 --output-on-failure`: exit 0, 30/30 passed in 29.30 s on the final code state.
- `git diff --check`: exit 0.

The delayed-frame test starts from an old frame, exercises the 50 ms catch-up bound and 8 ms intentional lead, and calls the actual EC controller at 70 ms. The EC evaluates sample[0] with a 20 ms elapsed interval from the catch-up epoch; the old frame timestamp would produce a 70 ms interval and a materially different angle. The bridge test checks the selected candidate's emitted vision and EC timestamps. The acceleration regression also checks that the next valid frame continues from the filtered velocity state. EC production source and controller gains were not edited. Live `v3_control_enable`, fire, velocity feedforward, and acceleration feedforward remain false; all physical acceptance steps above remain pending.
