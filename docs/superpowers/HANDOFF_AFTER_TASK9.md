# Autoaim_workv3 handoff after Task 9

## Resume point

- Repository: `/home/ubuntu22/Astra/Autoaim_workv3`
- Branch: `feature/absolute-inertial-v3`
- Functional implementation head: `b2b52bdb00880e2e486c5181439dfa33d61ec17b`
- Completed and independently reviewed: Tasks 1–9
- Next task: Task 10, **Host Firmware Harness, Decoder, and Atomic Mailbox**
- Do not resume work in `/home/ubuntu22/Astra/AutoAim_work_v3`; that is a separate older repository.

## Required reading

1. `docs/superpowers/specs/2026-09-20-gimbal-v3-protocol-design.md`
2. `docs/superpowers/plans/2026-09-21-autoaim-workv3-implementation.md`
3. `task_plan.md`
4. `progress.md`
5. `.superpowers/sdd/2026-09-21-autoaim-workv3-implementation/progress.md`

Continue with the Superpowers subagent-driven workflow. Generate the Task 10
brief from the approved plan, implement it test-first, and require an independent
spec/quality review before Task 11.

## Current software state

- Shared C wire codec, CRC, fixed layouts, parser, C++ domain wrapper, clock
  mapping, PTY serial link, pose history, and strict migration config are complete.
- Target EKF supports consistent `aim_world` operation while preserving explicit
  legacy gimbal-frame rollback.
- V3 bridge output is an absolute angle-only reference and does not execute the
  legacy pixel-servo/pulse chain.
- Runtime owns exactly one selected transport and has no silent protocol fallback.
- V3 references publish independently at a 10 ms cadence.
- Shadow mode preserves absolute targets while clearing control and fire.
- Fire readiness is bound to the exact acknowledged wire-domain setpoint and
  cannot transfer across target/epoch/setpoint changes.
- Cancellation, snapshot expiry, sync completion margin, bounded trace records,
  and shutdown tail draining are implemented.

## Fresh verification at handoff

```bash
cmake --build build-v3 -j2
ctest --test-dir build-v3 \
  -R 'v3_runtime_policy|fire_controller|gimbal_v3_link|absolute_aim_reference|aim_world_ekf' \
  --output-on-failure
ctest --test-dir build-v3 --output-on-failure
```

Result: build passed, focused tests passed 5/5, full suite passed 28/28.

## Deferred review minors

- Task 8: generic invalid-aim cleanup still resets legacy pitch EMA state on V3
  frames.
- Task 8: V3 stores inactive legacy zeros in legacy command-history fields.
- Task 9: V3 `uart_open` diagnostics do not expose reader-detected disconnection
  as link health.

These do not block Task 10, but the final whole-branch review must triage them.

## External gates

Tasks 15–19 contain real bench/robot measurements. Complete all software,
simulator, documentation, and analysis portions, but do not mark physical
acceptance checks complete without measured evidence.
