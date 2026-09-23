# Task 12 Report: HAL-Free Cascaded Absolute-Angle Controller and Watchdog

## Status

DONE

Commit:

```text
8ef39fb76533c6e4e0419164aa46d2b12620028d
feat(firmware): add absolute-angle cascaded controller
```

## Implementation summary

- Added a HAL-free `V3AimControl` module that consumes a normalized coherent
  mailbox snapshot, `aim_world` attitude, mechanical/safety inputs, modular MCU
  time, and measured loop `dt`.
- Added explicit `MANUAL_OR_IDLE`, `AUTO_HOLD`, `AUTO_TRACK`, and `FAULT`
  state handling with reset-on-mode/epoch/watchdog transitions.
- Implemented receive-age watchdog thresholds at 50/150 ms independently from
  trajectory-time validation. Synchronized references extrapolate angle/rate
  only within `|dt_ref| <= 50 ms`.
- Target loss, epoch mismatch, and watchdog entry latch measured inertial
  yaw/pitch; zero is never used as a no-target sentinel.
- Implemented shortest-path wrapped yaw position control, down-positive pitch,
  explicit-dt rate PID, clamped integrators, saturation anti-windup, P/I/D and
  feedforward terms, normalized actuator output, and saturation counters.
- Pitch gravity compensation is
  `gravity_k * sin(pitch_motor_rad + gravity_offset_rad)` and defaults to
  `gravity_k=0`; there is no constant torque bias.
- Added exact `gimbal_v3_telemetry_t` population for message `0x82`.
- Added named motor-boundary conversions with all gear ratios and actuator
  capacities supplied explicitly; the controller contains no encoder,
  integer-degree, `22.75`, or `57.6` factors.
- Added the controller to host CMake and the ARM Makefile. No Gimbal task, DMA,
  scheduler, UART, or live motor integration was added.

## TDD evidence

The controller test target and desired API were written before implementation.
The first build failed because `V3AimControl.c` did not exist. After declaring
the interface and adding an empty source, the build reached the intended RED
link failure:

```text
undefined reference to `v3_aim_control_default_config'
undefined reference to `v3_aim_control_init'
undefined reference to `v3_aim_control_step'
undefined reference to `v3_reference_input_from_mailbox'
undefined reference to `v3_yaw_axis_rate_to_motor_rpm'
undefined reference to `v3_yaw_normalized_to_motor_current'
undefined reference to `v3_pitch_axis_rate_to_dm_velocity'
undefined reference to `v3_pitch_normalized_to_dm_torque'
```

The fire-enable path received a separate RED/GREEN cycle. With no positive
fire branch, `FireOutputRequiresEverySafetyGate` failed because
`safe.fire_output` and `V3_STATUS_FIRE_OUTPUT` remained false/clear. Restoring
the complete safety conjunction made it pass.

The final focused suite contains 18 tests covering state selection, 50/150 ms
watchdog behavior, measured hold latching, signs, yaw wrapping, zero output,
gravity default, saturation and anti-windup, all required reset transitions,
measured-dt derivative behavior, extrapolation, timestamp rejection,
unsynchronized behavior, mechanical/timing/fire fail-safe behavior, mailbox
SI conversion, exact telemetry, PID terms, and named motor conversions.

## Verification

Required focused host verification:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build \
  -R v3_aim_control --output-on-failure
```

```text
100% tests passed, 0 tests failed out of 18
```

Complete firmware host regression:

```bash
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
```

```text
100% tests passed, 0 tests failed out of 43
```

Required ARM build:

```bash
make -C firmware/gimbal_ec_v3 -j2
```

```text
App/Src/V3AimControl.c compiled with arm-none-eabi-gcc
ELF, HEX, and BIN generated successfully
text 56928, data 304, bss 32728, total 89960
```

## Self-review

- Confirmed the controller source has no HAL dependency and uses radians,
  radians/second, radians/second squared, and normalized `[-1,1]` effort.
- Confirmed yaw error wraps to `[-pi, pi)` and the `+179 -> -179` case produces
  positive two degrees.
- Confirmed command receive age alone drives watchdog state; reference time is
  used only for extrapolation/faulting.
- Confirmed stale, mismatched, no-target, invalid-timing, mechanical-limit, and
  unsynchronized paths cannot assert fire.
- Confirmed integrator and derivative history reset on every required
  mode/epoch/watchdog transition.
- Confirmed output saturation rejects same-direction integration while
  allowing opposite-direction unwind.
- Confirmed only the five Task 12 code/test/build files were committed.

## Concerns

- Controller gains are software defaults only and still require the later
  low-power rate/position and gravity characterization tasks before live use.
- `control_loop_dt_max_us` accumulates since controller initialization. Task 13
  may reset or window this value when it owns the 20 Hz telemetry schedule.
- The ARM linker garbage-collects this unreferenced module until Task 13 adds
  explicit Gimbal integration; this task deliberately performs no actuation.
- The generated firmware Makefile retains repository-preserved CRLF endings,
  so plain `git diff --check` reports the touched Makefile line as trailing
  whitespace. All other Task 12 diffs pass `git diff --check`.

## Fix Round 1/5

Commit:

```text
6a3f814ebb017ac3c689fcb11aa6f0b0932e5d51
fix(firmware): harden absolute-angle controller safety
```

### Findings addressed

- Added complete numeric validation for measured `dt`, used attitude fields,
  active reference fields, controller configuration, pitch motor feedback,
  PID state, and computed intermediates. The default accepted loop range is
  now `[100 us, 20 ms]`.
- Numeric faults reset both PID loops, enter `FAULT`, zero all controller
  outputs and P/I/D/feedforward terms, disable fire, set the controller-local
  `V3_CONTROL_FAULT_NUMERIC` flag, and set the wire-visible
  `LOOP_TIMING_FAULT` fail-safe status. Non-finite telemetry conversions emit
  zero, and actuator permille fields are explicitly clamped to `[-1000,1000]`.
- Receive-age watchdog state is now determined only by `received_at_us`.
  Trajectory-time rejection sets `REFERENCE_TIME_FAULT` and enters hold
  without setting or mutating `WATCHDOG_HOLD`.
- Added explicit hold-reason state for target loss, stale/expired watchdog,
  trajectory-time fault, epoch mismatch, and mechanical limits. Every reason
  transition resets control state and relatches measured yaw/pitch, including
  same-mode transitions such as watchdog hold to fresh no-target hold.
- Non-directional mechanical limits now fail safe into measured-attitude hold.
  The affected axis PID is reset and skipped before actuation, eliminating
  integration during the limit and release kick.
- Added configured per-axis angle/rate/acceleration safety bounds. References
  and extrapolated angle/rate are clamped before control, axis saturation and
  `V3_CONTROL_FAULT_REFERENCE_CLAMPED` are reported, and fire remains blocked.
- Added `v3_aim_control_take_dt_max_us()` so the 20 Hz telemetry owner can
  atomically-at-the-owner-boundary take the current maximum and begin a fresh
  collection window.

### TDD evidence

Each finding received a failing test before its implementation:

- A fresh 10 ms command with a 51 ms trajectory timestamp incorrectly set
  `WATCHDOG_HOLD` and changed `previous_watchdog_state` to 1.
- Watchdog-hold to fresh no-target and then trajectory-time hold retained the
  original latched angles instead of the newly measured attitude.
- Mechanical-limit activation remained in `AUTO_TRACK`, retained a nonzero
  integrator, and produced a release kick of `0.0008`.
- Safety-bound tests initially failed to compile because the configured
  angle/rate/acceleration bounds and clamp diagnostic did not exist.
- NaN/Inf/tiny-dt tests reproduced tracking/fire on a `1e-8 s` period, NaN
  actuator outputs, `32767` permille telemetry, and failure to reset PID state.
- The telemetry-window test initially failed to compile because the
  take-and-reset API did not exist.

### Verification

Focused controller suite:

```text
100% tests passed, 0 tests failed out of 25
```

Complete firmware host suite:

```text
100% tests passed, 0 tests failed out of 50
```

ARM build:

```text
App/Src/V3AimControl.c compiled with arm-none-eabi-gcc
ELF, HEX, and BIN generated successfully
text 56928, data 304, bss 32728, total 89960
```

### Fix-round self-review

- Confirmed no invalid numeric path can reach a nonzero actuator request or
  non-finite controller telemetry/PID output.
- Confirmed generic numeric diagnostics remain controller-local because
  protocol `0x81` reserves status bits 13..15; the existing wire-visible loop
  timing fault is asserted for fail-safe observability.
- Confirmed reference-time faults and receive-age watchdog states are
  independent in state, status flags, and transition handling.
- Confirmed all hold reasons participate in transition reset and relatching.
- Confirmed bounds are symmetric SI limits and no motor conversion factor was
  introduced into the controller.
- Confirmed only the three Task 12 controller/test files were committed.

### Fix-round concerns

- Existing limit inputs are non-directional booleans. The controller therefore
  cannot safely permit motion away from a stop and intentionally zeros/resets
  the affected axis while the limit is active.
- The telemetry maximum take/reset API follows the controller's single-owner
  context contract. Task 13 must call it from that owner when constructing the
  20 Hz telemetry frame, not concurrently from another task.
- Gains and newly explicit safety bounds remain software defaults requiring
  later low-power bench validation before live actuation.

## Fix Round 2/5

Implementation commit:

```text
491435b20237a0dcfb9def6172c2cdf2adb87cb5
fix(firmware): preserve controller fault transitions
```

### Findings addressed

- Split the previous aggregate mechanical hold bit into independent yaw-limit
  and pitch-limit reason bits. Every change to the active limit set now changes
  the complete hold identity, resets loop state, and relatches the current
  measured yaw/pitch before either released axis can act.
- Added transition coverage for yaw-only to pitch-only, pitch-only to
  yaw-only, yaw-only to both, and pitch-only to both. Added release coverage
  for yaw-only, pitch-only, and both-limits states, with zero inherited I/D
  terms and zero actuator kick.
- Split the null guard so a null controller returns only a zeroed fail-safe
  output, while any other required null input with a valid controller routes
  through the normal numeric-fault state transition.
- Null reference, attitude, limits, or config now resets both PID loops,
  clears the hold latch, records `FAULT` as the previous mode, marks the state
  initialized, and prevents the next valid `TRACK` call from inheriting
  integrator or derivative history.

### TDD evidence

The mechanical transition test was run before the reason bits were split. All
four transitions retained the original `0.1/-0.2 rad` hold instead of
relatching `0.7/0.4 rad`; yaw-to-pitch produced `-1` yaw output and
pitch-to-yaw produced `-1` pitch output.

The null-input recovery test was run before changing the guard. For each of
null reference, attitude, limits, and config, the controller remained in its
previous `AUTO_TRACK` state, retained a `0.0004` yaw integrator and initialized
derivative history, then recovered with `-1` normalized yaw output and a
`-100` derivative term.

The all-limit-set release matrix was added to lock in the already implemented
mode-transition reset behavior; no separate RED failure is claimed for it.

### Verification

Required focused controller suite:

```text
100% tests passed, 0 tests failed out of 28
```

Complete firmware host suite:

```text
100% tests passed, 0 tests failed out of 53
```

ARM build:

```text
App/Src/V3AimControl.c compiled with arm-none-eabi-gcc
ELF, HEX, and BIN generated successfully
text 56928, data 304, bss 32728, total 89960
```

`git diff --check` passed for `V3AimControl.c` and
`test_v3_aim_control.cpp`.

### Fix-round self-review

- Confirmed all four non-controller null inputs use the same reset/fault path
  and a null controller is never dereferenced.
- Confirmed every nonempty yaw/pitch limit-set identity is distinct within the
  hold reason mask.
- Confirmed same-mode mechanical transitions relatch both measured axes before
  PID evaluation and reset loop state.
- Confirmed release from yaw-only, pitch-only, or both limits transitions back
  to tracking with fresh PID history.
- Confirmed no Task 13 integration or scheduler work was added.

### Fix-round concerns

- Limit switches remain non-directional, so each active axis must continue to
  fail safe by resetting/skipping its PID rather than allowing motion away
  from the stop.
- The ARM linker continues to garbage-collect the unreferenced controller
  until the separately scoped Task 13 integration is implemented.
