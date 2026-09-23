# Task 13 Report: Firmware UART DMA and Timed Control Integration

## Status

DONE_WITH_CONCERNS

## RED evidence

The scheduler/DMA stream test target was added before the integration helpers.
The required first build was run:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
```

It exited with status 2 at link time for the intended missing helpers:

```text
undefined reference to `v3_uart_feed_stream'
undefined reference to `v3_uart_select_tx'
collect2: error: ld returned 1 exit status
```

No production implementation existed when this RED result was observed.

The added tests cover:

- one 48-byte reference split across DMA chunks of 7, 19, and 22 bytes,
  publishing exactly once;
- noise followed by two complete references in one chunk, publishing twice;
- inactive protocol mode parsing without publishing an active reference;
- one simulated second of 5 ms TX slots, selecting 100 state frames and 20
  telemetry frames and servicing every queued sync request;
- skipped telemetry accounting when DMA is busy or sync has priority.

## Implementation summary

- Increased the mini-PC UART RX DMA buffers from 24 to 128 bytes.
- Added persistent byte-stream feeding around the shared
  `gimbal_v3_parser_feed_byte`, without fixed-frame scanning in v3 mode.
- The UART idle ISR computes the exact received byte count before resetting and
  switching DMA buffers. It stores that exact chunk and its receive timestamp
  in a bounded ISR-to-task queue.
- `Data_Task` is the single task-context RX publisher. It drains queued chunks,
  feeds the shared parser, publishes valid `0x01` frames through the
  authoritative mailbox, and queues decoded `0x02` requests. This preserves the
  mailbox's explicit non-ISR single-publisher contract.
- Sync responses preserve request `sync_id`/`t1`, use the ISR-captured receive
  time as `t2`, and capture `t3` immediately before shared-wire encoding.
- Added the required explicit Make configuration:

  ```make
  AIM_PROTOCOL ?= v3
  ifeq ($(AIM_PROTOCOL),v3)
  C_DEFS += -DAIM_PROTOCOL_V3=1
  else
  C_DEFS += -DAIM_PROTOCOL_V3=0
  endif
  ```

- Only the selected protocol can publish active references or command motors.
  The host test explicitly verifies that inactive v3 parsing cannot publish.
- Replaced the v3 Gimbal loop with a deterministic 2 ms
  `vTaskDelayUntil` loop. Motor enable occurs once; the loop contains no
  `IMU_RequestData` calls and no blocking delays.
- Each 500 Hz tick snapshots the INS-backed `V3AimWorld`, mailbox command, and
  measured microsecond `dt`; runs `v3_aim_control_step`; applies conservative
  non-directional mechanical-limit handling; emits DJ current and DM
  velocity/torque commands with DM `kp=0`; and stores one coherent status and
  telemetry snapshot.
- `v3_aim_control_take_dt_max_us()` is called only by the Gimbal/controller
  owner every 50 control ticks. `Data_Task` only copies the resulting coherent
  snapshot.
- `Data_Task` uses a monotonic 5 ms tick. State is selected at
  `tick % 2 == 0`; telemetry at `tick % 10 == 5`; priority is state, queued sync
  response, then telemetry. Missed telemetry increments a counter.
- State `0x81` uses one `V3AimWorld` sample for quaternion, yaw, pitch, rates,
  and sender time. Command sequence/age/reference echo and controller mode,
  status, and saturation flags come from coherent mailbox/controller
  snapshots.
- Telemetry `0x82` uses controller diagnostics plus raw yaw encoder and DM
  mechanical angle. Shared wire encoders produce `0x81`, `0x82`, and `0x83`.
- Text output to UART1 returns immediately in v3 mode.

## Verification

Required host build:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
```

Result: exit 0; all five host test executables built.

Required full host test suite:

```bash
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
```

Result:

```text
100% tests passed, 0 tests failed out of 58
```

The Task 13 scheduler subset contributed 5 passing tests.

Required clean ARM v3 build:

```bash
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
```

Result: exit 0; ELF, HEX, and BIN generated.

```text
text   70988
data     276
bss    32420
total 103684
```

Flash load is 71,264 bytes of 1 MiB. Data plus BSS is 32,696 bytes of the
linker's 128 KiB normal RAM region, so the image fits both regions.

Warning audit of the clean build found no warning attributed to
`UART_miniPC.c`, `Gimbal.c`, or `Status.c`. The build still reports repository
baseline warnings in BMI088, IST8310, INS headers/source, referee, remote
control, and the unchanged `data_rc.RC_ctrl=get_remote_control_point()` line in
`Data.c`; no warning was introduced by the new v3 integration paths.

Diff check:

```bash
git -c core.whitespace=cr-at-eol diff --check
```

Result: exit 0. `cr-at-eol` is required because the generated firmware files
retain their repository-preserved CRLF endings.

Scope inspection confirmed that root `task_plan.md`, root `progress.md`, and
the SDD ledger were not modified.

## Self-review

- Confirmed parser state persists across DMA chunks and the ISR never scans
  stale bytes beyond the exact DMA count.
- Confirmed mailbox publication occurs only in `Data_Task`, not in the ISR,
  preserving its authoritative task-context/single-publisher contract.
- Confirmed `AIM_PROTOCOL_V3=0` cannot publish v3 control references.
- Confirmed `t2` is captured with the completed DMA chunk and `t3` immediately
  before encoding the corresponding response.
- Confirmed each TX message type owns an independent 16-bit sequence counter.
- Confirmed state and telemetry share one race-safe Gimbal-to-Data snapshot.
- Confirmed the control-loop maximum take/reset API has one owner and is never
  called from `Data_Task`.
- Confirmed mechanical limits are treated as non-directional booleans. An
  active limit drives controller hold/reset behavior; no direction is inferred.
- Confirmed v3 motor calls are zero-output on controller fault/manual states
  and DM rate control uses `kp=0`.
- Confirmed `0x81` absolute attitude fields come from `V3AimWorld`; encoder and
  DM mechanical position appear only in `0x82`.
- Confirmed UART1 text printing and legacy UART1 feedback frames are disabled
  when v3 is selected.
- Confirmed no Task 14 work, roadmap files, or SDD ledger changes were made.

## Concerns

- At 115200 8N1, a 60-byte state frame occupies approximately 5.21 ms on the
  wire. The mandated telemetry slot is exactly 5 ms after the preceding state
  slot, so real DMA can still be busy even though the logical slots differ.
  The implementation safely skips and counts that telemetry slot as required,
  but sustained hardware operation may deliver fewer than 20 telemetry frames
  per second. Resolving this requires a protocol-level scheduling or baud-rate
  decision, not an unapproved Task 13 timing change.
- The integration uses direct-axis motor ratios of 1.0, the existing
  30,000-count DJ current boundary, and the DM 10 Nm boundary. These require
  low-power bench confirmation before live tracking.
- `safety_fire_permitted` remains false because no authoritative whole-vehicle
  fire-safety input was provided at this boundary. This deliberately prevents
  Task 13 from enabling firing.
- The clean ARM build still contains the pre-existing project warnings listed
  above, although no new warning is emitted by the Task 13 v3 paths.

## Fix Round 1/5

### Status

DONE_WITH_CONCERNS

Planned commit message:

```text
fix(firmware): harden v3 UART dispatch and motor ownership
```

### Blocking findings addressed

1. Replaced the 5 ms slot-time send/drop decision with a bounded pending
   dispatcher:
   - state and telemetry each use a one-element latest-value pending slot;
   - a second due item coalesces into that slot and increments its coalescing
     counter;
   - sync requests remain in the bounded eight-entry ring;
   - state has first priority;
   - sync and telemetry alternate when both remain pending, preventing
     telemetry starvation while bounding sync service;
   - accepted DMA transmission clears pending work and advances its sequence;
     HAL rejection leaves both pending work and sequence unchanged.
2. `HAL_UART_TxCpltCallback` immediately pumps the next pending frame after the
   UART wire transfer completes. Data/control tasks only enqueue and attempt a
   nonblocking pump. The single TX buffer is never encoded again while DMA owns
   it.
3. Added the HAL-free `V3GimbalOwnership` policy. Vehicle gimbal power and the
   existing RC gimbal mode are authoritative:
   - power off, RC stop/emergency mode, invalid mode, or auto mode without
     `CONTROL_ENABLE` selects fail-safe stop;
   - RC manual mode selects the existing manual motor path;
   - only power-on + explicit RC auto mode + v3 `CONTROL_ENABLE` selects v3
     motor output.
   The three owners are mutually exclusive in the Gimbal loop. Pitch motor
   enable/disable follows vehicle power transitions rather than unconditional
   startup.
4. Moved `t2` capture to the first operation after UART IDLE recognition,
   before flag clearing, DMA count/reset/switching, or chunk copying. That
   timestamp remains attached to the queued exact-length chunk and is copied
   into the later `0x83` response; `t3` remains captured immediately before
   encode.
5. Legacy v1 scanning now takes the actual DMA receive length. It searches only
   `[0, received_length)`, so a valid-looking frame in the enlarged buffer's
   stale tail cannot publish. The redundant Data-task full-buffer rescan was
   removed.

### TDD evidence

The fix-round tests were written before their production APIs. The first
focused build failed because the ownership policy header did not exist:

```text
fatal error: V3GimbalOwnership.h: No such file or directory
```

After adding only the ownership policy, the next focused build reached the
intended scheduler/legacy RED failures:

```text
error: `v3_uart_tx_dispatcher_t` was not declared
error: `v3_uart_tx_dispatcher_note_tick` was not declared
error: `v3_uart_tx_dispatcher_peek` was not declared
error: `v3_uart_tx_dispatcher_accept` was not declared
error: `uart_miniPC_legacy_find_aim_frame` was not declared
```

The final focused suite has nine tests. New regression coverage verifies:

- actual 115200 8N1 occupancy using 5,209 us for 60-byte frames and 2,778 us
  for 32-byte sync responses over a 1.1-second simulation;
- 100 accepted states, 20 accepted telemetry frames, and all 50 queued sync
  requests serviced;
- maximum modeled sync depth of two or less and latency of 20 ms or less;
- no state or telemetry coalescing under the modeled nominal load;
- pending work remains stable until DMA acceptance;
- telemetry coalescing increments the missed/coalesced counter;
- stale-tail bytes cannot form a legacy frame;
- supplied IDLE receive time reaches the sync queue unchanged;
- every vehicle power/RC/control-enable ownership gate.

### Verification

Focused scheduler/DMA and ownership tests:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2 \
  --target test_v3_scheduler
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build \
  -R 'v3_scheduler|V3GimbalOwnership' --output-on-failure
```

Result:

```text
100% tests passed, 0 tests failed out of 9
```

Full host regression:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
```

Result:

```text
100% tests passed, 0 tests failed out of 62
```

Clean ARM v3:

```bash
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
```

Result: exit 0; ELF, HEX, and BIN generated.

```text
text 72188, data 280, bss 32944, total 105412
```

Clean ARM v1:

```bash
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v1 -j2
```

Result: exit 0; ELF, HEX, and BIN generated.

```text
text 56976, data 304, bss 32928, total 90208
```

Warning audit:

- v3 clean build emitted 46 existing warning lines, the same count observed
  before this fix round;
- v1 clean build emitted 47 existing warning lines;
- neither build emitted a warning from `UART_miniPC.c` or
  `V3GimbalOwnership.c`;
- v1 emitted no set-but-unused warning from the enlarged UART RX path;
- the remaining direct `Gimbal.c` v1 warning is the pre-existing unhandled
  `STEP_GIMBAL_AUTO_SCAN_ROTATE` enum case in the legacy switch;
- remaining warnings are the repository baseline BMI088/IST8310/INS/referee/
  remote-control warnings and the unchanged Data const-qualification warning.

Diff check:

```bash
git -c core.whitespace=cr-at-eol diff --check
```

Result: exit 0.

### Self-review

- Confirmed the scheduler uses wire completion, not 5 ms polling, to continue
  transmission.
- Confirmed normal modeled occupancy sustains all required periodic counts and
  does not rely on impossible 5 ms completion of a 60-byte frame.
- Confirmed state/telemetry pending storage is bounded and sync storage remains
  bounded.
- Confirmed task-side snapshot/coalescing updates are inside a FreeRTOS
  critical section; ISR completion is the only asynchronous consumer.
- Confirmed TX bytes are immutable from successful DMA acceptance until the
  completion callback.
- Confirmed sequence counters advance only after `HAL_UART_Transmit_DMA`
  returns `HAL_OK`.
- Confirmed a rejected transmit retains pending work and the same sequence for
  retry.
- Confirmed `0x81`, `0x82`, and `0x83` still use the shared encoders.
- Confirmed sync `t2` is early and `t3` is late.
- Confirmed v3 motor output cannot run without power, explicit RC auto
  selection, and `CONTROL_ENABLE`.
- Confirmed manual, stop/emergency, and v3 auto branches issue mutually
  exclusive motor calls.
- Confirmed v1 scans only the exact DMA count and no longer rescans the enlarged
  buffer from `Data_Task`.
- Confirmed root planning/progress files, the SDD ledger, and Task 14 remain
  untouched.

### Remaining concerns

- Direct-axis motor ratios and actuator limits still require low-power bench
  validation before live tracking.
- Whole-vehicle fire permission remains conservatively false because no
  authoritative fire-safety input is available at this boundary.
- Both ARM configurations retain unrelated repository baseline warnings
  described above.

## Fix Round 2/5

### Status

DONE_WITH_CONCERNS

Planned commit message:

```text
fix(firmware): capture UART idle time before HAL callbacks
```

### Finding addressed

`USART1_IRQHandler` now snapshots whether RX IDLE is pending immediately on
IRQ entry. When IDLE is pending under v3, it captures `received_at_us` before
calling `HAL_UART_IRQHandler`, so a simultaneous TX-complete callback cannot
dispatch and encode another frame before `t2` is sampled.

The IRQ entry sequencing is implemented through a small HAL-free seam:

- timestamp capture runs first only for a snapshotted pending IDLE;
- the generic IRQ handler always runs next, including for non-IDLE
  interrupts;
- the post-HAL branch uses the entry snapshot instead of rereading a flag
  which HAL may have cleared;
- the existing explicit flag clear, DMA count/reset, double-buffer switch,
  exact-length copy, and queued timestamp propagation remain in the IDLE
  branch.

This prevents both losing a real IDLE after generic HAL processing and
processing a stale/non-pending IDLE.

### TDD evidence

The focused regression was added before the sequencing seam existed. The
first focused build failed with exit code 2:

```text
test_v3_scheduler.cpp:174:27: error:
‘uart_miniPC_irq_enter’ was not declared in this scope
```

The regression then passed after the minimum implementation. It verifies
that:

- a pending IDLE captures `123456 us` before a simulated generic handler
  advances time by `700 us`;
- the observed call order is timestamp capture followed by generic handler;
- a non-IDLE interrupt does not call the timestamp source, leaves its
  timestamp at zero, and still invokes the generic handler.

### Verification

Focused scheduler and ownership suite:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2 \
  --target test_v3_scheduler
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build \
  -R 'v3_scheduler|V3GimbalOwnership' --output-on-failure
```

Result:

```text
100% tests passed, 0 tests failed out of 10
```

Full host regression:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build --output-on-failure
```

Result:

```text
100% tests passed, 0 tests failed out of 63
```

Clean ARM v3:

```bash
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
arm-none-eabi-size \
  firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.elf
```

Result: exit 0; ELF, HEX, and BIN generated.

```text
text 72252, data 280, bss 32944, total 105476
```

Clean ARM v1:

```bash
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v1 -j2
arm-none-eabi-size \
  firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.elf
```

Result: exit 0; ELF, HEX, and BIN generated.

```text
text 57040, data 304, bss 32928, total 90272
```

Warning audit:

- v3 emitted the same 46 repository-baseline warning lines;
- v1 emitted the same 47 repository-baseline warning lines;
- neither build emitted a warning from `UART_miniPC.c`;
- no v1 set-but-unused warning was introduced.

CRLF-aware diff check:

```bash
git -c core.whitespace=cr-at-eol diff --check
```

Result: exit 0.

### Self-review

- Confirmed the IDLE status bit is sampled before any generic HAL callback can
  run.
- Confirmed v3 captures the IRQ-entry time only when that sampled IDLE bit is
  pending.
- Confirmed HAL processing runs for both IDLE and non-IDLE interrupts.
- Confirmed the IDLE branch is controlled by the entry snapshot, not by a
  possibly changed post-HAL status register.
- Confirmed the existing IDLE flag clear and DMA double-buffer reset sequence
  remains after HAL handling.
- Confirmed the early timestamp remains attached to the copied RX chunk and
  reaches the sync response as `t2`.
- Confirmed root planning/progress files, the SDD ledger, and Task 14 remain
  untouched.

### Remaining concerns

- Direct-axis motor ratios and actuator limits still require low-power bench
  validation before live tracking.
- Whole-vehicle fire permission remains conservatively false because no
  authoritative fire-safety input is available at this boundary.
- Both ARM configurations retain unrelated repository baseline warnings.
