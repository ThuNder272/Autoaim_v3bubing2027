# V3 angle-only loop tuning — bench procedure, hardware gate pending

This is an operator procedure, not authorization to energize motors. As of this
software change `serial.v3_control_enable` and `fire.enabled` remain `false`.
Task 15's real full-duplex UART soak, Task 16's physical quaternion/axis
calibration, CRC/epoch/watchdog checks, and the secured unloaded-gimbal gate
must pass and be signed before any live control. Remove ammunition, disable
feed/fire power, secure the gimbal, keep emergency power removal reachable, and
have a safety observer. Never infer these gates from synthetic tests.

`aim_world` is yaw left-positive, pitch down-positive. A zero absolute angle is
a real inertial direction. Do not interpret it as “no correction.” Keep both
visual derivative flags false throughout angle-only acceptance. Fire remains
disabled. Every selected sent reference must have both derivative validity
flags false and yaw/pitch rate and acceleration references exactly zero;
the step analyzer verifies these fields even on cached-state transactions.
The host reference and state stream is 100 Hz; EC telemetry is 20 Hz.

## Gain and configuration audit

The `PID_*` macros in `Gimbal.h` belong to the legacy path and are not V3
gain settings. V3 gains are constructed in `v3_aim_control_default_config()`
in `firmware/gimbal_ec_v3/App/Src/V3AimControl.c`. Current yaw and pitch
software defaults are `position_kp=4`, `rate_kp=0.5`, `rate_ki=0.1`,
`rate_kd=0`, `integrator_limit=0.3`, `rate_limit_rad_s=3`,
`output_limit_normalized=1`, `acceleration_kff=0`, and `gravity_k=0` with
`gravity_offset_rad=0`. These are **not measured or accepted vehicle gains**.
The runtime YAML has no gain keys; editing YAML cannot tune those gains.
Before each bench build, record the exact firmware source diff, git commit,
artifact SHA-256, vehicle/IMU identity, and all gain values. Do not transplant
legacy `PID_*` numbers or replace gravity compensation with a fixed positive
pitch torque. Record every attempted gain set, including rejected sets.

## Stage 0: read-only preflight

Confirm Task 15 report, Task 16 report, quaternion axes/signs, pose epoch,
CRC, watchdog hold, mechanical limits, remote mode, no fire output, and the
two-person physical gate. Inspect the command packet and decoded EC state
against a manual left/right/down/up motion with motor power off. Start a raw
bidirectional UART capture and time-synchronized host trace before control
work. A missing or failing prerequisite stops the procedure.

For the later controlled runs, capture sent absolute references, actual
quaternion-derived yaw/pitch, rate references/actuals, position/rate errors,
output permille, status flags, encoder/limit state, loop-period fields,
saturation counters, pose epoch, packet sequence, CRC/drop counters, and UART
timing. Keep reference/state at 100 Hz and distinct telemetry near 20 Hz.
Timestamp each stimulus and bracket an isolated response window with at least
ten baseline state samples and one second after the step.

## Stage 1: yaw inner rate loop

With `yaw.position_kp=0`, yaw `rate_ki=rate_kd=0`, no derivative
feedforward, and conservative current/rate limits, command limited yaw rates
of `+5,-5,+10,-10,+20,-20 deg/s`. Begin with a small rate P; raise it one
measured build at a time until tracking is symmetric and nonoscillatory.
Only then add the smallest I that removes static rate error. At each rate,
record commanded and actual steady speeds in both directions, settling,
oscillation, output, cumulative saturation count, and thermal/current data.
Require no sustained oscillation, saturation below 5% of control samples,
and actual speed below `1 deg/s` after returning the command to zero. A rate
reference of zero is a zero-speed demand, not permission to coast indefinitely.

## Stage 2: pitch inner rate/torque loop

Set `pitch.position_kp=0`, pitch `rate_ki=rate_kd=0`, and `gravity_k=0`.
Apply `+3,-3,+6,-6,+10,-10 deg/s` with the same P-then-minimal-I sequence,
limits, saturation and zero-speed checks. At zero velocity command and zero
position error, verify there is **no upward creep** and no fixed positive
pitch output. Investigate sign, sensor bias, integrator state, friction,
gravity, and mechanical limits before changing gains.

Only after stable bidirectional rate control, measure the hold current or
torque at **at least five distinct pitch angles** across the safe travel.
Fit `gravity_k * sin(pitch_motor_rad + gravity_offset_rad)` to signed hold
measurements. Save raw angles/current, calibration method, fitted parameters,
residuals, and units. Recheck zero-error/zero-velocity behavior at every
angle and both motion directions. Do not add an unexplained constant torque.

## Stage 3: absolute position outer loops

Keep outer I and D disabled (the current V3 outer law has P only). With the
respective stable rate loops, command isolated absolute inertial steps
`+1,-1,+3,-3,+5,-5 deg` on yaw, then pitch. Raise each `position_kp`
incrementally until response is fast and nonoscillatory; reduce it if
overshoot, rate/current limits, cross-axis movement, or settling worsen.
Add only minimal integral if a measured static error remains, with explicit
anti-windup review. V3 currently has no outer integral term; any addition is
new software work with tests and review, not an undocumented bench tweak.
Verify yaw shortest-path behavior across `+180/-180 deg` in the simulator
before any physical boundary experiment. Do not cross a physical limit based
on a simulator pass alone.

Software preparation result on this revision: the HAL-free firmware controller
test `AngleOnlyYawUsesShortestPathAcrossPlusMinus180` passed both boundary
directions. At actual yaw `+179 deg` and absolute reference `-179 deg`, it
produced `+2 deg` position error and positive rate request. At actual yaw
`-179 deg` and reference `+179 deg`, both were `-2 deg`; neither demanded a
358-degree rotation. The test used zero derivative references with validity
flags false and fire disabled. Reproduce before bench work:

```bash
cmake --build firmware/gimbal_ec_v3/tests/host/build \
  --target test_v3_aim_control -j2
ctest --test-dir firmware/gimbal_ec_v3/tests/host/build \
  -R 'v3_aim_control.*AngleOnlyYawUsesShortestPathAcrossPlusMinus180' \
  --output-on-failure
```

Observed result: `1/1` passed; this is a software controller check only.

## Stage 4: original complaint checks

From a settled inertial baseline, command a `+5 deg` absolute yaw step,
settle, then command `-5 deg` as a **separate isolated window**. For each,
actual final yaw change must be 90–110% of commanded change; the prior
approximately half response is a failure. With pitch reference unchanged,
peak actual pitch departure must stay within `0.2 deg`. A zero pitch reference
change must not generate a fixed positive pitch torque or upward creep.
Correlate each residual with sent reference, EC position error, rate error,
output permille/saturation counter, and mechanical limit flag. An unexplained
residual fails the gate even if a summary threshold passes.

## Analysis and evidence

`tools/analyze_v3_step_response.py` reads one isolated host transaction CSV
window. Use `--axis yaw` or `--axis pitch` and `--start-s` / `--end-s` to
select each step; a trace with multiple reference steps is rejected. Example:

```bash
/usr/bin/python3 tools/analyze_v3_step_response.py \
  --trace build/v3_step_trace.csv --axis yaw \
  --start-s 120.0 --end-s 124.0 \
  --output build/v3_yaw_plus5_step_report.json
```

The report gives final gain, 10–90% rise time, overshoot, time to remain
within `max(0.1 deg, 2% of step)` of target, tail steady-state error, peak
cross-axis motion, saturation fraction, and control-period mean/p99/max.
Saturation fraction conservatively divides cumulative EC saturation-count
growth by the minimum plausible EC control ticks over the post-step 20 Hz
telemetry interval, calculated from the largest observed EC loop period. The
reported p99 is of 20 Hz telemetry samples of the EC maximum published every
50 control ticks (about 100 ms at the current 2 ms loop), a conservative
upper bound rather than the true per-tick p99. A passing `+5 deg` yaw analysis
requires gain 0.90–1.10, overshoot ≤15%, error ≤0.5 deg, pitch
cross-coupling ≤0.2 deg, conservative
dt p99 ≤2.5 ms, saturation <5%, 95–105 Hz state with <30 ms gaps,
18–22 Hz telemetry with <150 ms gaps, observable rise/settling, EC auto/target
active flags throughout, and no watchdog, fire, epoch, sequence, mechanical
limit, or timing fault flags. A JSON `pass` means only that this selected
trace window meets those numeric checks; `hardware_accepted` remains false because software
cannot attest the physical prerequisites. Missing fields or mixed epochs fail
closed. The 20 Hz trace cannot explain all subwindow torque spikes; retain raw
UART and bench observations.

For every gain attempt, save: UTC start/end; operator and safety observer;
vehicle, EC board and IMU IDs; software commit and firmware hash; signed
prerequisite reports; quaternion mounting constant; exact gain/config values;
axis/direction/amplitude; trace and raw UART paths plus SHA-256; analysis
command and JSON path; gain/rise/overshoot/settling/error/coupling/saturation/
dt metrics; rate symmetry and zero-speed settling; pitch hold-current fit;
status/CRC/drop/epoch/watchdog/limit findings; temperature/current; reason
for accepting or rejecting the attempt. A final hardware acceptance report
requires all four stages, both original-complaint checks, and the visual
angle-only fixed-target checks (acquisition, nonzero-yaw centered hold,
temporary loss hold, reacquisition, no zero snap). Only then can the approved
operator consider changing `v3_control_enable` under the hardware procedure.
Derivative feedforward stays disabled until angle-only acceptance passes.
