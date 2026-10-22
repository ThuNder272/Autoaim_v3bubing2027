# Task Plan: Autoaim_workv3 Implementation Planning

## Goal

Produce a complete, test-first implementation plan for a new `/home/ubuntu22/Astra/Autoaim_workv3` project that implements the approved inertial absolute-angle protocol without modifying the existing v2 or EC source trees during planning.

## Current Phase

Phase 7 in progress — nonblocking pose matching approved in chat and NX sync requested; written design awaiting review, implementation/deployment not started

## Phases

### Phase 1: Source Inventory and Constraint Recovery

- [x] Record the approved protocol and architectural decisions
- [x] Map the v2 build, runtime, tracking, UART, configuration, and test files
- [x] Map the EC UART, IMU, gimbal control, and testable boundaries
- [x] Record exact reusable and replaceable components in `findings.md`
- **Status:** complete

### Phase 2: Target Project Structure

- [x] Define how the new v3 directory is bootstrapped without changing v2
- [x] Define focused protocol, time sync, coordinate-frame, tracking, control, logging, and test modules
- [x] Define explicit interfaces and migration feature flags
- **Status:** complete

### Phase 3: Detailed Test-First Implementation Plan

- [x] Write bite-sized protocol and host-test tasks
- [x] Write vision absolute-angle pipeline tasks
- [x] Write EC decode, state feedback, and cascaded-control tasks
- [x] Write replay, shadow mode, bench, and live acceptance tasks
- **Status:** complete

### Phase 4: Plan Verification and Handoff

- [x] Check every approved protocol section is covered by a task
- [x] Scan for placeholders and inconsistent interface names
- [x] Verify referenced paths, commands, and test entry points exist or are explicitly created
- [x] Deliver execution options without starting implementation automatically
- **Status:** complete

### Phase 5: Test-First Implementation and Review

- [ ] Execute Tasks 1–19 from the approved implementation plan in order
- [ ] Require a task-scoped spec and quality review after every task
- [ ] Run the broad whole-branch review and final verification
- [ ] Hand off any real-hardware gates with exact commands and evidence requirements
- **Status:** in progress

### Phase 6: NX Absolute-Angle Deployment Audit

- [x] Audit NX dependencies and deployment; record that EC firmware readiness remains unverified
- [x] Verify the existing independent V3 tree, ARM binary, and absolute-angle configuration
- [x] Build a TensorRT engine from V3's own ONNX model on NX; remove any V2 engine reference
- [x] Make V3 fail closed when TensorRT is unavailable, then rebuild on NX
- [x] Measure TensorRT inference and detector pipeline FPS against the 5.3 FPS CPU baseline
- [x] Report exact hardware gates still needed before live angle control
- **Status:** complete

### Phase 7: Nonblocking V3 Pose Matching and NX Sync (2026-09-28)

- [x] Diagnose the latest NX trace without altering robot state
- [x] Obtain approval for cached matching instead of blocking pose waits, plus NX sync authority
- [x] Record the written design and safety/deployment boundaries
- [x] Obtain review of `docs/superpowers/specs/2026-09-28-v3-nonblocking-pose-pipeline-design.md` (user: continue)
- [x] Write implementation plan and failing regression tests
- [ ] Implement and verify while preserving existing dirty changes
- [ ] Directly update exact NX targets without backups (user override), and compile an ARM binary
- [ ] Report throughput separately from pending real-robot acceptance
- **Status:** in progress

## Key Questions

1. Which v2 components can be copied unchanged, and which hybrid relative-command components must be replaced?
2. Which EC IMU quaternion is rigidly tied to the gun frame, and where should the fixed mounting calibration be applied?
3. What host-side test harness can validate the EC parser and controller without flashing hardware?
4. How should v1 and v3 modes be selected explicitly during migration?

## Decisions Made

| Decision | Rationale |
|---|---|
| Create v3 as a separate project directory | Protects the working v2 project and permits staged validation |
| Use the approved `aim_world` absolute-angle protocol | Eliminates zero-as-no-error ambiguity and aligns vision and EC semantics |
| Plan RPS-style absolute angles before Tongji-style derivatives | Produces a smaller first closed-loop milestone with clear rollback |
| Keep planning non-invasive | The user approved the protocol, not yet an implementation execution mode |
| Share one pure-C v3 wire codec between vision and firmware | Guarantees identical layout, CRC, parser, and golden vectors on both ends |
| Put an EC snapshot under `firmware/gimbal_ec_v3` | Keeps the complete two-ended implementation versioned together without touching the working EC tree |
| Keep legacy and v3 command strategies explicit | Prevents silent fallback and keeps old pulse/pixel behavior out of v3 |
| Execute with fresh implementer/reviewer subagents per task | The user selected execution option 1; each task receives an independent quality gate |

## Errors Encountered

| Error | Attempt | Resolution |
|---|---:|---|
| Final verification Python one-liner had nested f-string quoting syntax error | 1 | Replace the fragile f-string with simple comma-separated `print` calls and rerun the complete check |
| Initial Phase 7 documentation patch referenced a findings line in progress.md | 1 | Atomic patch rejected without changes; corrected to actual progress tail |

## Notes

- Approved spec: `docs/superpowers/specs/2026-09-20-gimbal-v3-protocol-design.md`.
- Do not modify `/home/ubuntu22/Astra/AutoAim_work_v2` or `/home/ubuntu22/Astra/2026-2027_RM/shaobing_gimbalchangeul2_copy` during planning.
- Re-read this file before locking the target directory structure.
