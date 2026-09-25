# Task 17 software-safe implementation report

Status: software analyzer, trace fields, synthetic tests, gain/config audit,
and operator tuning instructions implemented. **HARDWARE_GATE_PENDING**:
no controller gains were tuned, no motor was actuated, no real step trace was
collected, and no physical acceptance was claimed.

Base: `02f677c880672332e01e8f2925667400a33c85d2` on
`feature/absolute-inertial-v3`.

## Scope and decisions

The task brief's physical steps 2–6 require the Task 15 UART soak, Task 16
physical attitude calibration, safety observer, unloaded secured gimbal, and
verified quaternion signs, epoch, CRC, watchdog, and mechanical limits. Those
gates remain pending. I implemented only the software-safe part. The host CSV
previously omitted EC loop-period, saturation-count, and internal error
telemetry even though the wire protocol supplied them. These fields are now
carried into the trace without changing control or actuation semantics.

`Gimbal.h` received only a comment separating legacy PID macros from V3 gains.
The live YAML comment states the pending gate while `v3_control_enable:
false`, `fire.enabled: false`, and both derivative flags remain false. No gain
value changed. V3 default software values remain in
`v3_aim_control_default_config()` and have no physical acceptance status.

## TDD evidence

1. RED: `/usr/bin/python3 -m pytest tests/test_analyze_v3_step_response.py -q`
   exited 2 at collection: `ModuleNotFoundError: No module named
   'tools.analyze_v3_step_response'`. After the first implementation, a
   too-small synthetic overshoot fixture failed its expected rejection; the
   fixture was corrected to exceed 15% physically.
2. RED: `cmake --build build-v3 --target test_v3_runtime_policy -j2`
   exited 2 with missing `DebugFrameState` and `FrameTrace` dt/saturation
   fields. After GREEN, the same RED check for EC position/rate error fields
   exited 2 with those four missing members.
3. RED: cached state plus new reference test failed with `changed duplicate
   state sequence`; the fix deduplicates physical state independently of a
   new sent reference.
4. RED: saturation-fraction tests failed because the first implementation
   divided EC per-tick saturation counts by 100 Hz state frames. The fix uses
   a conservative lower bound on EC ticks from the largest observed loop
   period. Missing state/telemetry gap tests then failed as expected and led
   to explicit cadence criteria.
5. RED: nontracking and FIRE_OUTPUT status tests passed incorrectly; they now
   fail the status criterion. A mixed-epoch test also passed incorrectly; it
   now raises `mixed pose epochs in selected step`.
6. GREEN: `/usr/bin/python3 -m pytest tests/test_analyze_v3_step_response.py
   -q` exited 0 after final analyzer changes: `21 passed`. The final pitch
   step test verifies axis-specific cross-coupling labels.
7. GREEN: `./build-v3/tests/test_v3_runtime_policy
   --gtest_filter='V3RuntimePolicy.PublisherDebugExposesCoherentShadowAcceptanceSamples:V3RuntimePolicy.TraceWritesAllRequiredV3CauseAndEffectColumns'`
   exited 0: `2 tests passed`.

## Verification

- `cmake --build build-v3 -j2`: exited 0.
- `ctest --test-dir build-v3 --output-on-failure`: exited 0,
  `29/29` tests passed.
- `/usr/bin/python3 -m pytest tests -q`: exited 0 twice, first
  `151 passed in 117.12s`, then `153 passed in 117.43s`. The last pitch-label
  change was verified by the final focused `21 passed` run after broad-suite
  collection; no C++ production code changed after the C++ suite.
- `git diff --check`: exited 0.
- `build/v3_step_trace.csv` is absent. The brief's real-trace analyzer command
  was therefore not used to claim a pass; the CLI was exercised with a
  synthetic CSV and a missing-path test.

## Changed files

- `tools/analyze_v3_step_response.py`: isolated yaw or pitch step analysis,
  numeric metrics and fail-closed trace checks; JSON numeric pass and explicit
  `hardware_accepted: false`.
- `tests/test_analyze_v3_step_response.py`: synthetic +5/−5 responses,
  acceptance failures, cadence, cache, status, epoch, and CLI checks.
- `app/debug_frame_state.hpp`, `app/frame_trace.hpp`, `app/frame_trace.cpp`,
  `app/v3_command_publisher.cpp`, `tests/test_v3_runtime_policy.cpp`: expose
  and verify existing EC dt, saturation, position error, and rate error fields
  in host CSV.
- `docs/tuning/v3-angle-loop-tuning.md`: exact staged inner/outer procedure,
  ±5° half-response and zero-pitch-creep checks, metrics, evidence fields,
  and prerequisite gates.
- `firmware/gimbal_ec_v3/App/Inc/Gimbal.h`: nonoperational legacy/V3 gain
  separation comment.
- `configs/live_mer139_v3.yaml`: pending-gate comment only.
- This report.

## Self-review and limits

The analyzer treats zero absolute reference as a valid inertial direction,
uses yaw wrapped displacement, requires sent control references with no fire
request, same pose epoch, auto/target-active status, no unsafe EC status,
100 Hz state and 20 Hz telemetry cadence, and one isolated step. It rejects
missing/malformed fields and changed duplicate state/telemetry packets. Rise
time is 10–90%; settling is the first time after the last excursion outside
`max(0.1°, 2% step)`; final value is the final 20% mean. EC loop timing p99 is
the 99th percentile of published maxima, not a direct 500 Hz tick
quantile. Saturation fraction is an upper bound inferred from the maximum
observed EC period and counter growth. A 20 Hz telemetry stream cannot expose
every transient; raw UART and operator observations remain required.

The JSON `pass` certifies only these numeric and status checks for the
selected window, never physical acceptance. It cannot validate quaternion
mounting, raw wire integrity, firmware artifact identity, motor current,
thermal behavior, or the preconditions that permit power. Task 15 real UART
soak, Task 16 physical calibration, unloaded-gimbal stages, gravity fit from
at least five pitch angles, shortest-path simulator check, ±5° physical
half-response/cross-coupling and zero-pitch-creep checks, visual fixed-target
hold/loss/reacquisition, and signed final gain report remain pending. No
firmware gains, fire gate, visual derivative flag, or control-enable flag was
changed.

## Review fix round 1 — derivative evidence and yaw wrap

The review identified two software evidence gaps after `5f500851`: the step
analyzer did not enforce angle-only sent references, and the documented
±180-degree yaw simulator prerequisite had no recorded execution. Both are
addressed without enabling hardware control.

### RED and GREEN

- RED: `/usr/bin/python3 -m pytest tests/test_analyze_v3_step_response.py -q`
  exited 1: `7 failed, 21 passed in 0.33s`. Six mutations with a nonzero
  yaw/pitch rate or acceleration reference, or a velocity/acceleration-valid
  flag, and one derivative mutation on a duplicate cached state all passed
  the old analyzer incorrectly.
- GREEN: the same focused Python command exited 0:
  `28 passed in 0.30s`. The analyzer now requires both validity flags false
  and all four derivative fields exactly zero for every selected sent
  transaction, including one paired with a cached state. The host CSV now
  records the previously missing acceleration values and validity flags;
  pre-fix traces missing those columns fail closed.
- RED: `cmake --build build-v3 --target test_v3_runtime_policy -j2` exited 2
  after adding the trace-mapping assertions. The compiler reported missing
  `v3_velocity_valid`, `v3_acceleration_valid`, `v3_yaw_acc_ref_rad_s2`, and
  `v3_pitch_acc_ref_rad_s2` members in both `DebugFrameState` and `FrameTrace`.
- GREEN: that target built successfully, and the focused mapping command
  `./build-v3/tests/test_v3_runtime_policy
  --gtest_filter='V3RuntimePolicy.PublisherDebugExposesCoherentShadowAcceptanceSamples:V3RuntimePolicy.TraceWritesAllRequiredV3CauseAndEffectColumns'`
  exited 0: `2 tests passed`.
- The yaw wrap gap was missing evidence, not a controller behavior failure.
  Added `AngleOnlyYawUsesShortestPathAcrossPlusMinus180` to the HAL-free
  firmware controller tests; its first run passed. Exact commands:

  ```bash
  cmake --build firmware/gimbal_ec_v3/tests/host/build \
    --target test_v3_aim_control -j2
  ctest --test-dir firmware/gimbal_ec_v3/tests/host/build \
    -R 'v3_aim_control.*AngleOnlyYawUsesShortestPathAcrossPlusMinus180' \
    --output-on-failure
  ```

  Build exited 0; CTest exited 0, `1/1` passed. At actual/reference yaw
  `+179/-179 degrees`, the controller produced `+2 degrees` position error
  and positive rate request. The reverse case produced `-2 degrees` and a
  negative rate request. The test uses zero derivative references, both
  derivative-valid flags false, and fire disabled. This is simulator evidence
  only; no boundary motor motion was performed.
- `ctest --test-dir firmware/gimbal_ec_v3/tests/host/build
  --output-on-failure` exited 0: `64/64` host firmware tests passed.
- `cmake --build build-v3 -j2` exited 0.
- `ctest --test-dir build-v3 --output-on-failure` exited 0:
  `29/29` C++ tests passed in 29.11 s.
- `/usr/bin/python3 -m pytest tests -q` exited 0:
  `161 passed in 118.09s`.
- `git diff --check` exited 0 before staging.

Changed files in this fix round: `tools/analyze_v3_step_response.py`,
`tests/test_analyze_v3_step_response.py`, `app/debug_frame_state.hpp`,
`app/frame_trace.hpp`, `app/frame_trace.cpp`, `app/v3_command_publisher.cpp`,
`tests/test_v3_runtime_policy.cpp`,
`firmware/gimbal_ec_v3/tests/host/test_v3_aim_control.cpp`, this report, and
`docs/tuning/v3-angle-loop-tuning.md`.

Self-review: the analyzer inspects sent transaction fields before physical
state deduplication, so a cached state cannot hide feedforward. Both flags
and all four numeric derivative fields are mandatory and nonzero values fail
even when the matching validity flag is false. The selected window is bounded
by first and last state-bearing rows; sent reference transactions between
them are checked even if that row has no new state. The host trace mapping
adds observability only; controller gains, fire, control enable, and derivative
configuration remain unchanged. Task 15/16 and the physical angle-loop and
visual acceptance gates remain `HARDWARE_GATE_PENDING`.
