# Task 16 Report: Gun-Frame IMU Axis and Mounting Calibration Gate

## Status and commit

Software gate committed as
`9e4f53e3286ac431b6ffa9922d79885de38c713f`
(`calibration: verify v3 gun-frame attitude`) on `feature/absolute-inertial-v3`
(base `8d1b3e638d7fdd60b6fdeb4dc0d37ed0564c96b6`). Physical hardware gate is
**HARDWARE_GATE_PENDING**. No measured mounting quaternion, vehicle, date, or
pass report was invented. Firmware mounting constant
`V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL` was left at identity.

## Scope and software acceptance

- Created `tools/check_v3_attitude.py`: fail-closed attitude / sign checker
  that derives yaw/pitch from `q_aim_world_from_gimbal` using the same forward-
  vector formulas as `V3AimWorld.publish_attitude` (yaw left-positive, pitch
  down-positive).
- Created `tests/test_check_v3_attitude.py`: synthetic coverage for all four
  motions, wrong-sign and cross-axis failures, quaternion-versus-transmitted
  agreement within 0.2 deg, stillness, chassis-fixed-gun non-motion, epoch
  reset, and malformed input.
- Created `docs/tuning/v3-attitude-calibration.md`: operator checklist pointing
  at `V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL`, with identity as the uncalibrated
  default and `HARDWARE_GATE_PENDING` for the five physical motions, chassis-
  fixed-gun check, and re-zero capture.
- Did **not** modify `firmware/gimbal_ec_v3/App/Src/V3AimWorld.c`: the named
  constant already exists; inventing a measured mount would violate the
  controller ruling for this software-only session.

## TDD / RED evidence

Strict TDD: synthetic tests were written and collected before the checker
module existed.

Command:

```bash
PATH=/usr/bin:$PATH python3 -m pytest tests/test_check_v3_attitude.py -q
```

Actual RED result (collection error, exit 2 from pytest):

```text
==================================== ERRORS ====================================
_______________ ERROR collecting tests/test_check_v3_attitude.py _______________
ImportError while importing test module '.../tests/test_check_v3_attitude.py'.
...
E   ModuleNotFoundError: No module named 'tools.check_v3_attitude'
=========================== short test summary info ============================
ERROR tests/test_check_v3_attitude.py
!!!!!!!!!!!!!!!!!!!! Interrupted: 1 error during collection !!!!!!!!!!!!!!!!!!!!
1 error in 0.06s
```

After implementing `tools/check_v3_attitude.py`, the same command went GREEN.

## Exact verification commands and results

```bash
PATH=/usr/bin:$PATH python3 -m pytest tests/test_check_v3_attitude.py -q
```

Result: `25 passed in 0.50s`, exit 0.

```bash
git diff --check
```

Result: exit 0 (no whitespace errors).

Firmware was **not** touched, so `AIM_PROTOCOL=v3` rebuild and firmware host
tests were not re-run for this task.

## Synthetic coverage summary

| Area | Result |
|---|---|
| Left / right / down / up signed motions | pass |
| Wrong-sign and cross-axis failures | fail as required |
| Quaternion vs transmitted angles ≤ 0.2 deg | pass / fail-closed |
| 60 s stillness + jump rejection | pass / fail as required |
| Chassis motion with inertially fixed gun | not accepted as left motion |
| Epoch +1, angles near zero, stale cmd / no fire | synthetic pass; physical pending |
| Malformed / missing columns / NaN / Inf / time | `AnalysisError` fail-closed |

## Hardware gate status

| Item | Status |
|---|---|
| Five motor-disabled physical motions | `HARDWARE_GATE_PENDING` |
| Chassis-fixed-gun check | `HARDWARE_GATE_PENDING` |
| Physical re-zero capture | `HARDWARE_GATE_PENDING` |
| Measured `V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL` | identity default retained |
| Vehicle / date / pass report | not filled (not invented) |

Epoch reset behavior that can be proven without hardware is covered by:

- existing firmware host test `V3AimWorld.RezeroRebasesLocallyAndIncrementsEpoch`
- synthetic checker case `test_epoch_reset_increments_epoch_zeros_angles_and_blocks_fire`

No physical re-zero was performed or claimed.

## Self-review and concerns

- Plan text still says `k_q_sensor_from_gimbal`; the live named constant is
  `V3_AIM_WORLD_Q_SENSOR_FROM_GIMBAL`. The calibration doc points at the real
  symbol.
- Stillness peak-to-peak threshold (0.5 deg) is a software gate choice for
  synthetic / future captures; confirm against vehicle vibration once hardware
  runs exist.
- Full `require_all` pass needs all four motions, stillness, and epoch_reset
  windows. Operators using partial captures should pass `--partial`.
- This task does not authorize `serial.v3_control_enable: true` or Task 17.

## Report path

`/home/ubuntu22/Astra/Autoaim_workv3/.superpowers/sdd/2026-09-21-autoaim-workv3-implementation/task-16-report.md`
