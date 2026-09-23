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
