# V3 gun-frame attitude and mounting calibration

This gate verifies that EC state-frame quaternion / yaw / pitch follow the
protocol axes in
`docs/superpowers/specs/2026-09-20-gimbal-v3-protocol-design.md` §3 before any
control enablement:

- yaw left-positive, pitch down-positive
- `q_aim_world_from_gimbal = [w, x, y, z]`
- `yaw = atan2(fy, fx)`, `pitch_down = atan2(-fz, hypot(fx, fy))`

The checker reuses the same extraction as firmware `V3AimWorld` and must not
introduce a second sign convention.

## Mounting constant

Edit only this named constant when a measured mounting rotation is required:

```text
firmware/gimbal_ec_v3/App/Src/V3AimWorld.c
V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL  # [w, x, y, z]
```

**Current software default (uncalibrated):** identity

```text
V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL = {1.0, 0.0, 0.0, 0.0}
```

Do **not** invent a vehicle-specific measured quaternion here. Leave identity
until a real motor-disabled capture on the target vehicle passes the checker.
Do not compensate signs in visual YAML or UART code.

Physical IMU source, vehicle identity, calibration UTC date, and pass report
paths are **not** filled in this software commit.

| Field | Value |
|---|---|
| `V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL` | `{1, 0, 0, 0}` (identity, uncalibrated) |
| Physical IMU source | `HARDWARE_GATE_PENDING` |
| Vehicle | `HARDWARE_GATE_PENDING` |
| Calibration date (UTC) | `HARDWARE_GATE_PENDING` |
| Checker report path | `HARDWARE_GATE_PENDING` |
| Firmware artifact SHA-256 | `HARDWARE_GATE_PENDING` |

## Acceptance calculations

`tools/check_v3_attitude.py` consumes motor-disabled state samples:

- Distinct valid rows (`v3_state_sample_valid=1`) ordered by
  `v3_state_time_s`.
- Quaternion-derived yaw/pitch must match transmitted
  `v3_yaw_actual_rad` / `v3_pitch_actual_rad` within **0.2 deg** on every
  sample (`max_quat_angle_error_deg`).
- Motion windows use peak excursion from the first sample in the window:

```text
left:  max(delta_yaw) > +5 deg, max|delta_pitch| < 1 deg
right: min(delta_yaw) < -5 deg, max|delta_pitch| < 1 deg
down:  max(delta_pitch) > +5 deg, max|delta_yaw| < 1 deg
up:    min(delta_pitch) < -5 deg, max|delta_yaw| < 1 deg
```

- Stillness: window duration ≥ 60 s, yaw and pitch peak-to-peak ≤ 0.5 deg,
  and quaternion agreement holds.
- Epoch reset: `pose_epoch` makes exactly one ordered uint16 increment
  (including `65535 → 0`), the first post-reset yaw is near zero and pitch
  remains within 0.5 deg of its pre-reset value while the barrel is held still, and
  the trace shows a reference from the old epoch actually sent after the
  reset (`v3_event_new=1`, `v3_reference_sent=1`, `v3_send_status=0`). A later,
  distinct EC state must set `POSE_EPOCH_MISMATCH` (status bit 8); every
  post-reset EC state must have `FIRE_OUTPUT` (status bit 7) clear. The host
  `v3_fire_request` field does not prove whether the EC fired.
- Missing columns, empty traces, NaN/Inf, non-increasing distinct-state
  timestamps, or changed duplicates fail closed (CLI exit 2). Identical
  cached state samples on consecutive publisher rows are allowed.

Synthetic unit tests cover the four motions, wrong-sign and cross-axis
failures, quaternion agreement, stillness, chassis-fixed-gun non-motion, epoch
reset, and malformed input. They do **not** replace the hardware gate.

## Software preflight

```bash
PATH=/usr/bin:$PATH python3 -m pytest tests/test_check_v3_attitude.py -q
git rev-parse HEAD
```

Confirm `V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL` is still the intended mounting
constant before flashing.

## HARDWARE_GATE_PENDING — physical motions

With ammunition removed and motor outputs disabled:

1. Hold still for ≥ 10 s (final stillness window used for acceptance must be
   ≥ 60 s).
2. Rotate gun left about 15 degrees and return.
3. Rotate gun right about 15 degrees and return.
4. Lower barrel about 10 degrees and return.
5. Raise barrel about 10 degrees and return.

Mark segment times in the trace and run:

```bash
python3 tools/check_v3_attitude.py \
  --trace build/live_mer139_v3_attitude_trace.csv \
  --stillness START:END \
  --left START:END \
  --right START:END \
  --down START:END \
  --up START:END \
  --epoch-reset START:END \
  --output build/v3_attitude_report.json
```

This is the full-gate command. Its stillness window must contain at least
60 seconds of distinct EC states, even if a shorter
`--stillness-min-duration-s` is supplied. Mark `--epoch-reset` from before
the single re-zero through a deliberately sent old-epoch reference and a
later EC state reporting its rejection. If collecting motion windows before
the re-zero experiment, run a partial check with `--partial` first; its
result is not a full-gate pass.

**Status: `HARDWARE_GATE_PENDING`** — no physical motion capture has been
performed in this software session.

## HARDWARE_GATE_PENDING — chassis-fixed-gun check

Move the chassis while keeping the gun inertially fixed. The left/right/up/down
windows must **not** report an equivalent gun motion (primary axis excursion
must stay below the +5/−5 deg thresholds). Synthetic coverage exists; the
physical check remains pending.

**Status: `HARDWARE_GATE_PENDING`**

## HARDWARE_GATE_PENDING — re-zero capture

For a later controlled bench session, invoke `Gimbal_V3_RequestRezero()` once
from a deliberate local task-context service call. It queues one request;
the Gimbal task consumes it with a fresh INS snapshot, rebases heading,
invalidates the command mailbox, clears controller history, and publishes
hold/status in that iteration. Pending duplicate requests are coalesced.
No UART reset opcode or automatic runtime reset exists. A local task-context
service hook must call this API rather than editing world or mailbox variables.
The V3 linker retains this entry point; do not invoke it from an interrupt or
while the RTOS scheduler is halted.
Keep motor outputs disabled for the calibration capture. Assert:

- `pose_epoch` increments by one
- yaw becomes zero; physical pitch and roll retain their gravity-relative values
- old commands report epoch mismatch
- no fire output is possible

Host firmware tests cover heading-only reset at nonzero pitch/roll, old-command
rejection, hold output and fresh-epoch recovery through the reset coordinator.
The checker’s synthetic `epoch_reset` window covers yaw reset and pitch
continuity. A physical re-zero was **not** performed in this session.

## Camera time qualification

The current live camera timestamp is host receipt/conversion completion time,
not a measured exposure timestamp. Runtime queries after inference and allows
up to 30 ms of additional waiting for bracketing 100 Hz states; missing or
unsynchronized brackets produce `NO_POSE_HOLD`. This fixes availability only.
Exposure latency and jitter still require physical measurement or a sensor
timestamp-to-host-clock mapping before dynamic accuracy can be accepted.

Clock offset jumps over 5 ms, RTT over 20 ms, and a 2 s gap revoke sync.
After an anomaly, three fresh low-RTT exchanges consistent within 1 ms of
the candidate median are required to reacquire it. Mapped pose history and
queued command snapshots from the previous clock mapping are discarded.

**Status: `HARDWARE_GATE_PENDING`**

## After a real pass

1. If signs fail, apply one fixed mounting rotation to
   `V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL`, rebuild `AIM_PROTOCOL=v3`, recapture,
   and rerun until all four directions, cross-axis limits, quaternion
   agreement, and 60 s stillness pass.
2. Fill the table above with the measured quaternion, IMU source, vehicle,
   UTC date, report path, and firmware hashes.
3. Keep `serial.v3_control_enable: false` until Task 17 explicitly enables
   angle-only control under its own gate.
