# V3 operation, acceptance, and explicit rollback

The V3 software can be built and tested from this repository. Physical
acceptance remains pending: Task 15's ten-minute UART soak, Task 16's IMU
mounting/sign/epoch calibration, Task 17's angle-only tuning, and Task 18's
velocity then acceleration trials have not been completed. Task 19 has no
real fixed-target or horizontal-motion acceptance trace yet. A passing
synthetic fixture or automated suite does not close any of these gates.

The approved contract is `absolute_inertial_v3`, in `aim_world`, with yaw
left-positive and pitch down-positive. Host references and EC state run at
100 Hz; EC telemetry runs at 20 Hz. A zero angle is an absolute direction.
The production V3 profile is `configs/live_mer139_v3.yaml`; its
`serial.v3_control_enable`, `fire.enabled`,
`auto_aim.enable_velocity_feedforward`, and
`auto_aim.enable_acceleration_feedforward` remain false. Legacy live profiles
are different configurations and can contain enabled fire settings; do not
substitute them during V3 acceptance.

## Build and software verification

Run from `Autoaim_workv3`. Keep the visual, firmware, configuration and raw
trace hashes with the operator record. These commands do not flash an EC or
start live control. Use a fresh `build-final` directory for final acceptance;
archive a previous directory before reusing the name.

```bash
cmake -S . -B build-final -DSF2_BUILD_TESTS=ON
cmake --build build-final -j2
ctest --test-dir build-final --output-on-failure
cmake -S firmware/gimbal_ec_v3/tests/host -B firmware/gimbal_ec_v3/tests/host/build-final
cmake --build firmware/gimbal_ec_v3/tests/host/build-final -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build-final --output-on-failure
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
/usr/bin/python3 -m pytest tests/test_analyze_v3_shadow.py tests/test_check_v3_attitude.py tests/test_analyze_v3_step_response.py tests/test_analyze_v3_tracking.py -q
```

Visual dependencies are described in the README. ARM compilation requires
`arm-none-eabi-gcc` on PATH or the Makefile's `GCC_PATH`. `/usr/bin/python3`
is intentional on this workstation: the active Conda `python3` need not have
pytest. An optional camera SDK fallback warning is not evidence that a real
camera works. Record warnings and failed commands; do not relabel a failed
environment check as successful verification.

On this workstation, default discovery combines system OpenCV/GDAL/netCDF
with Conda yaml-cpp's library directory. The first clean default build failed
with unresolved `CURL_OPENSSL_4` symbols. The system libcurl exports that
version; Conda's libcurl exports unversioned symbols. The existing `build-v3`
uses the following explicit linker search override; reproduce it for this
environment, then rebuild and rerun CTest. No source change is required:

```bash
cmake -S . -B build-final -DSF2_BUILD_TESTS=ON -DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link,/lib/x86_64-linux-gnu
cmake --build build-final --clean-first -j2
ctest --test-dir build-final --output-on-failure
```

## Required rollout order

1. Follow [the shadow checklist](tuning/v3-shadow-checklist.md). Record at least
   ten minutes of genuine full-duplex UART at the configured baud rate with
   motor control and fire disabled. Preserve raw UART, host CSV, the analyzer
   command and JSON, software/firmware hashes, and the signed operator record.
2. Follow [attitude calibration](tuning/v3-attitude-calibration.md). Validate
   sensor-to-gimbal mounting, quaternion order, manual yaw/pitch signs,
   gravity/alignment, timestamp behavior and EC-owned epoch changes with
   physical observations. Keep the calibration result and exact mounting
   constant. Synthetic quaternion checks cannot measure mounting.
3. Follow [angle-only tuning](tuning/v3-angle-loop-tuning.md), including its
   secured unloaded-gimbal preflight. Both derivative validity flags and all
   derivative references stay zero. Only a reviewed operator configuration
   after the prerequisite gates may enable control. Fire stays disabled.
   Verify separate yaw/pitch loops, the isolated ±5-degree gain checks,
   fixed-target/nonzero-attitude hold, loss and reacquisition. An unchanged
   pitch reference must not cause more than 0.2 degrees actual pitch rise.
4. After angle-only acceptance, supply measured derivative bounds and filter
   cutoff in the V3 configuration, then trial velocity feedforward alone.
   Compare the same replay and secured live motion against the angle-only
   baseline: lag must improve without exceeding the angle-only overshoot
   limit. Acceleration remains disabled.
5. Only after velocity acceptance may acceleration be trialed. Start the EC
   acceleration gain at zero and increase it through recorded controlled
   attempts. Require lower acceleration-phase error, no new steady-state
   oscillation, and no more than five percentage points additional saturation.
   Preserve both successful and rejected attempts. Fire stays disabled through
   these stages. No live derivative limits or gains are supplied by Task 19.

V3 gains are initialized by `v3_aim_control_default_config()` in
`firmware/gimbal_ec_v3/App/Src/V3AimControl.c`. Yaw and pitch each have
independent position/rate settings. The legacy `PID_*` macros in `Gimbal.h`
are not V3 tuning controls, and YAML does not configure EC loop gains.
Gravity compensation is a signed measured fit, not a constant upward torque.
The detailed gain locations and measurements belong to the angle-only guide.
Both feedforward stages can be disabled while preserving absolute angles.

## Tracking analyzer and trace interpretation

`tools/analyze_v3_tracking.py` reads complete transaction CSVs. It accepts
`--profile fixed`, `moving`, `horizontal` (default), or `replay`. Fixed uses
maximum absolute yaw/pitch error ≤0.5 degrees. Other profiles use p95 ≤1.0
degree. Every excited axis (reference span ≥0.25 degrees) needs gain
0.90–1.10. Horizontal requires at least one degree yaw motion and unexplained
pitch drift ≤0.3 degrees. Moving/replay require at least one excited axis
with a one-degree span. Replay can analyze disabled control, but requires
the same complete feedback schema; an ordinary video-only CSV cannot prove
EC tracking and is rejected when evidence is missing.

```bash
/usr/bin/python3 tools/analyze_v3_tracking.py --trace build/v3_fixed_trace.csv --profile fixed --output build/v3_fixed_report.json
/usr/bin/python3 tools/analyze_v3_tracking.py --trace build/v3_horizontal_trace.csv --output build/v3_horizontal_report.json
/usr/bin/python3 tools/analyze_v3_tracking.py --trace build/v3_moving_trace.csv --profile moving --output build/v3_moving_report.json
```

The named traces above are required future inputs, not checked-in results.
`build/v3_horizontal_trace.csv` was absent during Task 19. Capture the real
run after prerequisites pass, stop normally to drain the publisher and write
the completion marker, preserve its original bytes and hash, then run the
exact horizontal command above. Do not generate a synthetic file with this
name or manually append a completion marker to an interrupted recording.

Exit code 0 means this trace met its numeric checks, 1 means measured criteria
failed, and 2 means missing/malformed/ambiguous evidence. An input error writes
no new report; an older file at the requested output path is not a result for
the failed invocation. `hardware_accepted` is always false because an offline
tool cannot attest physical prerequisites or human observations. Record the
exit code and trace hash with each report.

The report gives both axes' RMS, p95, peak and signed mean error, reference
span, gain, lag and overshoot; pitch attribution; EC CRC/drop counts; host
CRC, rejected-frame and missing-event counts; watchdog/epoch/fire counts;
and separate yaw/pitch saturation fractions. CRC or epoch faults, any EC
drop count, unsafe fire request/output, missing packets, rejected states,
invalid IMU/attitude or clock synchronization, or fault status prevent a pass.
Every sent command is audited independently, including rows with cached or
absent state. Sent command sequence and reference time must be finite unsigned
16-bit/32-bit integers; sequence gaps fail acceptance and duplicate/reordered
IDs reject the file. Each sent valid-target command needs selected pitch
evidence and enabled control (only replay exempts the control-enable check).
IMU_VALID and ATTITUDE_VALID are required throughout the tracking interval,
including its 50 ms pairing margins; invalid feedback cannot be discarded
merely because it lies outside the metric interpolation span. State must
average 95–105 Hz with gaps below
30 ms; telemetry 18–22 Hz with gaps below 150 ms and cover both state-span
ends within 150 ms. At least 100 distinct tracking samples and one second
are necessary. These minimums do not replace the Task 15 ten-minute soak.

| CSV evidence | Meaning |
| --- | --- |
| `v3_event_new`, `v3_transaction_sequence` | One publisher transaction, independent of camera frame rate. Non-event drawing rows do not add samples. |
| `v3_reference_sent`, `v3_command_sequence`, `v3_reference_time_ec_us` | Whether and which reference was actually sent; failed/rate-limited sends cannot supply reference evidence. |
| `v3_clock_offset_us` | EC-minus-host clock offset used for this sent reference; inverse mapping uses C++ half-away-from-zero rounding and uint32 wrap. |
| `v3_target_valid`, `v3_control_enable`, `v3_fire_request` | Actual transmitted flags. Host fire request is not EC fire output. |
| `v3_state_sequence`, `v3_state_time_s`, `v3_state_pose_epoch` | Distinct accepted state identity, host receive time and EC epoch. Cached identical samples are counted once. |
| `v3_telemetry_sequence`, `v3_telemetry_time_s` | Independent 20 Hz telemetry identity and host receive time. |
| `v3_pitch_evidence_valid` | The sent snapshot contains a valid selected ballistic sample. False means unknown, not zero contribution. |
| `v3_aim_planar_range_m`, `v3_aim_world_z_m` | Selected future impact point's horizontal distance and up-positive world height, in metres. |
| `v3_aim_ballistic_pitch_down_rad` | Negative of the selected sample's up-positive ballistic elevation correction, in radians. |
| `v3_status_flags` bit 7 | EC-reported `FIRE_OUTPUT`; measured at state publication, not every control tick. |
| `v3_trace_complete`, final link counters | Frozen shutdown audit. Missing first/last packets cannot be hidden by contiguous visible sequences. |

The selected `AimPoint` travels from bridge to publisher snapshot to sent
record before CSV serialization. Its identity is the adjacent sent command
sequence/reference timestamp. No attribution uses the row's later camera
frame, `aim_pitch_drop_rad`, or legacy packet fields. Unsupplied evidence is
invalidated; NaN is used for unavailable transaction values. The wire format,
control references, controller gains and enable gates are unchanged by this
observability addition.

Pitch attribution uses a baseline sample `(z0, d0, b0)`, where `b` is the
logged down-positive ballistic correction. The range/ballistic change is
`b - b0 - atan2(z0,d) + atan2(z0,d0)`. The vertical-state change is
`-atan2(z,d) + atan2(z0,d)`. The remaining sent-pitch change is unexplained.
This exact split attributes range first at baseline height, then height at
current range. A fixed mounting/aim offset cancels; it is not re-fitted to
hide drift. Reported drift is residual peak-to-peak, so a transient excursion
cannot disappear by returning to baseline. World-z/range spans are reported
for the operator to compare with physical target measurements.

Commands and states form separate timelines. Reference host time is
`(reference_time_ec_us - llround(clock_offset_us)) mod 2^32` microseconds;
the wrap cycle must be uniquely consistent with adjacent feedback transactions
within 50 ms. The state receive time resolves the wrap cycle only; it never
replaces the reference timestamp. Missing synchronization, ambiguous mapping,
reference-time regression, or a gap over 50 ms rejects the analysis. Repeated
source epochs are allowed only for identical reference/geometry evidence;
all repeated sends still undergo control/fire/identity audits. Interpolation
cannot cross a target-inactive interval: capture separate continuous tracking
trials for numeric acceptance and retain loss/fault captures as distinct tests.

Yaw is unwrapped before gain estimation. Positive lag means received feedback
follows an earlier clock-mapped reference. Reference values are linearly
interpolated at state receive times, with no extrapolation; feedback outside
the observed reference span is counted separately and remains in safety
audits. The delay search uses a common support window over 0–500 ms at 10 ms
resolution; gain is a least-squares slope with a fitted intercept. This lag
includes UART and host receive latency and is not an EC actuator-delay
measurement. Validating sent command identities does not prove EC command
acknowledgement; retain raw UART for that check. Pure ramps, short records or
repetitive motion can make lag ambiguous. A constant axis has null gain,
lag and overshoot and must be accepted by a separate excited step. Instantaneous
error and signed bias are not lag-compensated. Tracking overshoot means
excursion outside the reference envelope, as a percentage of reference span.
For actual step rise/settling/overshoot acceptance use the dedicated analyzer:

```bash
/usr/bin/python3 tools/analyze_v3_step_response.py --trace build/v3_step_trace.csv --axis yaw --start-s 120 --end-s 124 --output build/v3_yaw_step_report.json
```

Saturation uses modular 16-bit EC counter increments divided by a conservative
control-tick bound from the maximum logged loop period. It does not divide
by state-frame count. CRC/drop totals include the first observed EC count
and subsequent increments; an unknown reset cannot silently erase faults.
Fire-request counts use sent transactions; fire-output and unsafe-output
counts use distinct state samples. Their rates differ, so subtracting them
does not measure rejected fire requests. No sampled CSV proves that output
remained false between packets; retain independent hardware/UART evidence.

## Horizontal motion and fault acceptance still required

Keep the target at measured nearly constant height and distance while moving
left/right. Save video showing detected and predicted frames, physical
target measurements, raw UART and complete CSV. Confirm that bbox horizontal
movement alone does not raise the predicted red frame; changes in outgoing
pitch are explained by logged range/ballistics or world-z; actual pitch has
no persistent positive bias; and yaw motion cannot inject pitch through
shared controller state or legacy pixel lead. Numeric attribution does not
prove visual frame behavior or external height constancy.

| Required case | Software evidence available | Physical evidence still needed |
| --- | --- | --- |
| Loss/reacquisition and target-ID change | Publisher, fire-controller and derivative-reset regressions | Hold measured attitude, reset readiness, reacquire without zero snap |
| Epoch/reset, replay, sequence wrap | Mailbox rejection and host-link tests | Captured reboot/rezero epoch and rejected old commands |
| Yaw ±180-degree wrap | HAL-free shortest-path controller test | Safe measured direction within actual mechanism travel |
| Pitch/yaw mechanical limits | Controller limit flags, reset and no-kick tests | Real switches/travel, limit status and no fire output |
| 50/150 ms watchdog | `ReceiveAgeDrivesBothWatchdogThresholds` | Timestamped link interruption, prescribed hold/mode transitions and output observation |
| CRC corruption and dropped states | Parser, mailbox and PTY rejection tests | Real UART corruption/drop capture, counters and output inhibition |
| Time-sync loss | Link final-send guard and EC extrapolation/fire tests | Actual sync loss, reference-time status, fire inhibition and recovery |

Every physical case needs its expected status/mode, actual status/mode, UTC
time window, config/source/firmware hashes, stimulus details, raw artifacts,
observer record and explicit result. Keep fire output false throughout fault
tests. Automated tests exercise software paths; none is a recorded physical
failure-injection outcome.

## Fire gates and rollback

The host requires enabled configuration, fresh synchronized valid attitude,
matching epoch/target, exact acknowledged command identity, stable bounded
angle/rate errors, and valid control/target intent before requesting fire.
EC owns the final fire gate. Invalid IMU/attitude, inactive auto/target,
watchdog, saturation, epoch/sequence fault, mechanical limit, loop timing
or reference-time fault must inhibit output. Inspect EC status independently
of the host request. Task 19 does not enable fire or authorize a fire trial.

If a trial fails, follow the established stop/power-removal procedure, preserve
the failing capture and return the V3 configuration to control/fire/derivative
gates false. Disabling both feedforward flags keeps the absolute-angle
contract and is the first derivative-stage rollback after a failed trial.

Protocol rollback is explicit: stop the application, record the failed
revision and configuration, select an operator-reviewed configuration with
`serial.protocol: legacy_relative_v1`, and select/build the matching legacy
EC path (`make -C firmware/gimbal_ec_v3 clean` then
`make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v1 -j2`). The Makefile selects the
legacy branch for non-`v3`; `v1` is the documented spelling. Deploy only the
matched reviewed firmware/configuration through the established operator
procedure, retain fire/control inhibition, and restart both ends as needed.
Revalidate signs, units and mechanical ownership before resuming use.
Do not mix absolute V3 references with the relative V1 receiver. Rollback
requires an operator/configuration change and restart; it is never an
automatic parser fallback, timeout fallback or silent response to bad V3 data.
