# Task 14 Report: Cross-End EC Simulator and Contract Test

## Status

Implemented the Linux/PTTY V3 EC simulator and a 10-case end-to-end contract
suite on `feature/absolute-inertial-v3`, based on
`7787ad255c3646c3538e9afc74344ebc4b0c97a3`.

## TDD / RED evidence

The closed-loop PTY test and test target registration were written before the
simulator target or implementation.

Command:

```bash
cmake --build build-v3 --target test_v3_end_to_end_pty -j2
```

Actual RED result (exit 2):

```text
gmake: *** 没有规则可制作目标“test_v3_end_to_end_pty”。 停止。
```

This was the expected missing-target failure. Only after recording it were
`v3_ec_simulator` and its production source added. The first GREEN execution
then exposed two test-harness timing assumptions (time needed to approach
179 degrees and acknowledgement preceding the next plant integration step);
the assertions were corrected to observe the intended behavior. The final
contract binary passed all 10 cases.

## Architecture and no-duplication evidence

- `tools/v3_ec_simulator.cpp` is Linux-only PTY infrastructure and has no STM32
  HAL dependency.
- `tools/CMakeLists.txt` compiles these firmware sources directly into the
  simulator:
  - `V3CommandMailbox.c`
  - `V3AimWorld.c`
  - `V3AimControl.c`
- The simulator links the shared `gimbal_v3_wire` target and exclusively uses
  its parser plus reference/state/telemetry/time-sync codecs. It does not
  define protocol offsets, payload layouts, CRC, or sequence-newness logic.
- Watchdog thresholds, target-loss hold, epoch mismatch mode, fire gating,
  shortest-yaw error, reference extrapolation, and controller behavior all
  come from `V3AimControl.c`; none are reimplemented by the simulator.
- Quaternion/yaw/pitch/rate publication comes from `V3AimWorld.c`.
- The only simulator-specific dynamics are deterministic fixed-step,
  first-order yaw and pitch actuator plants parameterized by
  `--yaw-tau-ms` and `--pitch-tau-ms`.
- The process accepts `--port`, `--rate-hz`, `--yaw-tau-ms`, and
  `--pitch-tau-ms`, replies to real V3 time-sync requests, emits state every
  control tick, and emits telemetry at 20 Hz.

Static no-duplication checks found no CRC, CCITT, watchdog, frame-layout, or
yaw-wrap implementation in `tools/v3_ec_simulator.cpp`. `git diff --check`
passed.

## Contract coverage

`tests/test_v3_end_to_end_pty.cpp` covers:

1. +5 degree absolute-yaw closed loop for one second, command sequence echo,
   pitch sign/zero behavior, no premature watchdog, watchdog hold strictly
   after 50 ms, and fire disabled on loss.
2. Corrupted-reference rejection without watchdog refresh, parser recovery,
   and CRC telemetry.
3. Cross-epoch rejection, immediate hold, unchanged accepted sequence, epoch
   status, and fire disabled.
4. Positive shortest path from +178..179 degrees toward -179 degrees.
5. Fragmented serial writes and parser reassembly.
6. Sequence loss accounting while executing the newest valid command.
7. `TARGET_VALID=false` latching and holding the measured nonzero attitude,
   rather than interpreting zero as a target.
8. Remaining on target at nonzero yaw without returning toward zero.
9. Time-sync response identity and EC receive/send timestamps.
10. 100 Hz state to 20 Hz telemetry cadence ratio.

All wire values pass through the shared codec, preserving micro-radian units,
yaw-left-positive, and pitch-down-positive conventions.

## Exact verification commands and results

```bash
cmake --build build-v3 --target test_v3_end_to_end_pty -j2
./build-v3/tests/test_v3_end_to_end_pty --gtest_color=no
```

Result: build passed; 10/10 Task 14 tests passed.

```bash
cmake --build build-v3 -j2
```

Result: passed.

```bash
ctest --test-dir build-v3 --output-on-failure
```

Final result: 29/29 tests passed.

```bash
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
```

Final result: 63/63 tests passed.

```bash
git diff --check
git status --short
git diff --stat
```

Result: no whitespace errors; only Task 14 implementation, CMake registration,
tests, and this report are in scope.

## Self-review

- Confirmed the simulator target directly consumes the three required firmware
  modules and shared wire library.
- Confirmed no root `task_plan.md`, root `progress.md`, SDD ledger, firmware
  source, visual runtime source, or Task 15 file was modified.
- Confirmed process cleanup terminates and reaps the child simulator.
- Confirmed PTY waits are bounded polling; the tests do not use arbitrary
  sleeps.
- Confirmed state and telemetry use independent wire sequences and real shared
  encoders.
- Confirmed strict compiler warnings (`-Wall -Wextra -Werror`) for the simulator.

## Concerns

Two earlier full visual CTest runs each hit the existing timing-sensitive
`GimbalV3LinkPtyTest.RetriesPollInterruptedBySignalAndCompletesWrite` failure.
The unchanged test passed 3/3 in isolated reproduction, and the final exact
full CTest run passed 29/29. No unrelated fix was made. This remains a
pre-existing PTY scheduling flake worth tracking separately.

## Fix Round 1

### Review findings addressed

- Wrong-epoch frames now set only an epoch-mismatch condition around the
  controller input. They do not replace the mailbox snapshot, command payload,
  sequence, or `received_at_us`. Repeated wrong-epoch traffic therefore cannot
  refresh the watchdog; age and expiry remain anchored to the last accepted
  command.
- The closed-loop loss test now sends synchronized, target-valid,
  fire-requesting references, explicitly observes `V3_STATUS_FIRE_OUTPUT`, then
  stops traffic and proves watchdog hold clears fire.
- The PTY parent is nonblocking. Writes use an EINTR-safe, partial-write-safe,
  poll-based hard deadline. Startup uses a close-on-exec status pipe so exec
  failure is immediate and specific. Fork failure closes all descriptors.
  Teardown uses bounded pidfd/waitpid polling, SIGTERM, SIGKILL fallback, and a
  bounded final reap.
- EC timestamps now come from monotonic elapsed host time. Input is timestamped
  before control dispatch, and delayed scheduler periods are skipped rather
  than replayed after a newly received command. Fixed-step plant/controller
  integration remains deterministic.
- State and telemetry transmit failures are fatal and reported. Shared encoded
  frames are no longer silently discarded while the process continues.
- `--rate-hz` now accepts only 50 through 10000 Hz, matching the production
  controller's 20 ms through 100 us valid `dt` range. Telemetry scheduling is
  independently maintained at 20 Hz.
- Tests use nonzero command sequences, post-send acknowledgements, meaningful
  sync ordering, real state/telemetry sender timestamps, and bounded lifecycle
  helpers.

### Strict TDD evidence

The expanded regression suite was written before the simulator changes. The
actual RED command was:

```bash
cmake --build build-v3 --target test_v3_end_to_end_pty -j2 &&
./build-v3/tests/test_v3_end_to_end_pty --gtest_color=no
```

It built successfully and ran 17 tests: 11 passed and 6 failed. The real
failures were:

```text
V3EndToEndPty.RepeatedCrossEpochTrafficCannotRefreshAcceptedCommandAge
V3EndToEndPty.AnswersTimeSyncWithEcReceiveAndSendTimes
V3EndToEndPty.FreshCommandAfterSchedulerDelayDoesNotInstantlyBecomeStale
V3EndToEndPty.ParentWriteDeadlineSurvivesStoppedChildBackpressure
V3EndToEndPty.ChildTerminatesInsteadOfSilentlyDroppingBackpressuredOutput
V3EndToEndPty.RejectsRatesOutsideControllerDtContract
```

Observed failures included no watchdog after more than 150 ms of repeated
wrong-epoch traffic, `t2` equal to the preceding state time, command age
replaying from 30 through 100 ms immediately after `SIGCONT`, the child
continuing after output backpressure, and 20 Hz being accepted as a controller
rate. An initial smaller RED run also independently showed the epoch-watchdog
and sync timestamp failures (9/11 passed).

The corrected focused suite passes 17/17. The parent backpressure helper test
uses a deterministically full nonblocking pipe; the child-output test uses the
real PTY and proves the simulator exits with an explicit error when its bounded
TX deadline expires.

### Architecture / no-duplication recheck

The fix changes simulator scheduling, process I/O, and integration state only.
It still directly compiles and calls `V3CommandMailbox.c`, `V3AimWorld.c`, and
`V3AimControl.c`, and still links the shared `gimbal_v3_wire` parser/codecs.
There is no local CRC, frame layout, watchdog threshold, yaw-wrap, or controller
implementation.

### Fix Round 1 verification

Commands required and run on the final tree:

```bash
cmake --build build-v3 --target test_v3_end_to_end_pty -j2
./build-v3/tests/test_v3_end_to_end_pty --gtest_color=no
cmake --build build-v3 -j2
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
git diff --check
```

Final results:

- Focused Task 14 binary: 17/17 passed in 10.444 s.
- `cmake --build build-v3 -j2`: passed.
- Full visual CTest run 1: 29/29 passed in 22.64 s.
- Full visual CTest run 2: 29/29 passed in 22.62 s.
- Full visual CTest run 3: 29/29 passed in 22.54 s.
- Firmware host CTest: 63/63 passed in 0.12 s.
- `git diff --check`: passed.

All three consecutive full visual runs passed. The prior round's unrelated
`RetriesPollInterruptedBySignalAndCompletesWrite` flake did not recur, and the
expanded Task 14 lifecycle suite passed on every full run.

## Fix Round 2

### Changes

- Added `tools/v3_ec_simulator_support.hpp` with the approved signed modular
  `uint32_t` delta semantics. Sync response `t3` validation now uses this helper,
  so a valid send timestamp after wrap is preserved rather than clamped by
  ordinary unsigned ordering.
- Moved telemetry onto its own monotonic 50 ms deadline. Control and telemetry
  deadlines preserve their original phase and skip missed periods without
  rebasing or burst replay. `ppoll` uses the earlier deadline with nanosecond
  resolution, including accepted rates above 1000 Hz without zero-timeout
  millisecond spinning.
- Exec handshake polling now consumes one absolute deadline and recomputes a
  ceil-rounded positive remaining timeout after each `EINTR`.
- `SYS_pidfd_open` / `__NR_pidfd_open` use is compile-time guarded; unsupported
  headers and runtime failures use bounded `waitpid(WNOHANG)` polling.
- Reaper fallback uses bounded poll waits instead of a `sched_yield` busy loop.
  The intentionally non-terminating child test now has an unconditional RAII
  kill/reap guard, including assertion-return paths.
- Handshake read failures are no longer mistaken for successful exec.

### Focused TDD evidence

The telemetry regression was added before changing scheduling. The actual RED
focused run built and executed one test, which failed 0/1:

```text
V3EndToEndPty.TelemetryMaintainsTwentyHertzAtAcceptedControlRates
rate 50: 20 intervals spanned 1,200,062 us (expected <= 1,050,000)
rate 75: 20 intervals spanned 1,066,664 us (expected <= 1,050,000)
```

The modular sync test and production-helper include were then added before the
helper existed. The actual RED build failed with exit 2:

```text
fatal error: tools/v3_ec_simulator_support.hpp: No such file or directory
```

The focused final suite now includes:

- shared-codec encode/decode of `t2=UINT32_MAX-5`, wrapped `t3=3`, and positive
  modular delta;
- 21 telemetry frames over one second at both 50 Hz and non-divisor 75 Hz,
  with per-interval and total-span bounds;
- deterministic repeated-`EINTR` polling that verifies remaining budgets of
  1000, 600, then 200 ms against one deadline;
- RAII cleanup of a child that intentionally ignores `SIGTERM`.

### Verification

Commands:

```bash
cmake --build build-v3 --target test_v3_end_to_end_pty -j2
./build-v3/tests/test_v3_end_to_end_pty --gtest_color=no
cmake --build build-v3 -j2
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir build-v3 --output-on-failure
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
git diff --check
```

Final results:

- Focused Task 14 binary: 20/20 passed in 12.463 s.
- `cmake --build build-v3 -j2`: passed.
- Full visual CTest run 1: 29/29 passed in 24.60 s.
- Full visual CTest run 2: 29/29 passed in 24.58 s.
- Full visual CTest run 3: 29/29 passed in 24.57 s.
- Firmware host CTest: 63/63 passed in 0.12 s.
- `git diff --check`: passed.

All three consecutive full visual runs passed. No PTY lifecycle flake occurred.
