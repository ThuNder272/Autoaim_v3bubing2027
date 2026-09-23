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
