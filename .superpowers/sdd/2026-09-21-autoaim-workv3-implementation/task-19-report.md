# Task 19 software acceptance and operating guide report

Status: SOFTWARE_IMPLEMENTED_AND_VERIFIED; HARDWARE_GATE_PENDING.
Base: `29caabc` (`docs: record reviewed trajectory software gate`).
Implementation: `3b7c56ed6a728f9ed8b712c49ab1e78f48c78cb8` (`docs: finalize v3 acceptance and operation guide`).
Review fix round 1 below supersedes the original analyzer's command/state audit and time-alignment descriptions. The original full-build results remain historical; the fix was verified with 92 affected/adjacent Python tests.
No live control, fire, feedforward, physical tuning, or physical fault injection was performed.

Concise verification: environment-corrected clean visual build and CTest **30/30**, firmware host **64/64**, ARM V3 build, and all six Python suites **193/193** passed. The original default visual link failed due to mixed Conda/system libcurl; the documented existing linker override resolved it. Hardware acceptance remains pending, and the absent horizontal trace produced exit 2 with no report.

## Result and scope

Implemented the offline tracking analyzer with 32 synthetic tests, exact pitch attribution, complete-transaction/state/telemetry audit, fixed acceptance thresholds, sampled fault/fire counts, gain/lag/overshoot metrics, and independent axis saturation fractions. Added the operating/rollback guide and README link. Expanded observability only where the existing camera-frame fields could not identify the ballistic sample belonging to an asynchronous sent reference.

The V3 configuration file is unchanged: control, fire, velocity feedforward and acceleration feedforward remain false. No firmware source, controller gains, wire format, reference values, or V2 directories were changed. The ARM make clean removed only generated `firmware/gimbal_ec_v3/build` artifacts and the following build recreated them. Generated `firmware/gimbal_ec_v3/tests/host/build-final/` is retained locally under a precisely scoped `.gitignore` rule and is not part of the commit.

## Changed files

Planned files:

- `.gitignore`: ignores only the generated firmware host `build-final/` directory; its artifacts are retained.
- `tools/analyze_v3_tracking.py`: CSV parser, evidence validation, fixed/moving/horizontal/replay profiles, metrics, exact independent range/ballistics/height decomposition, JSON CLI with 0/1/2 exit status.
- `tests/test_analyze_v3_tracking.py`: synthetic success/failure, pitch attribution, half gain, delay and yaw wrap, fixed bias, each safety flag including saturation, CRC/epoch/watchdog/drop/fire counts, modular saturation counts, missing/malformed/NaN/epoch/time/boolean evidence, duplicate and hidden-tail audits, stream-rate rejection, replay inhibition and CLI outcomes.
- `docs/v3-operation-and-tuning.md`: exact build commands, workstation linker issue, calibration and staged tuning, trace semantics, limitations, physical pending cases, fire gates and explicit matched-firmware/configuration rollback to `legacy_relative_v1` with restart.
- `README.md`: links the guide and states the outstanding hardware gates.

Minimal additional observability:

- `tracking/auto_aim_bridge.hpp`, `tracking/auto_aim_bridge.cpp`: retain the selected independent `AimPoint` (trajectory sample zero or selected angle-only point) and clear it on aim loss.
- `app/runtime.cpp`: includes that selected point in the publisher snapshot.
- `app/v3_command_publisher.hpp`, `app/v3_command_publisher.cpp`: copy the point from the same snapshot as a successfully sent valid-target reference, never from a newer drawing frame; do not attach it to unsent, rate-limited or hold references.
- `app/debug_frame_state.hpp`, `app/frame_trace.hpp`, `app/frame_trace.cpp`: serialize five fields: `v3_target_valid`, `v3_pitch_evidence_valid`, `v3_aim_planar_range_m`, `v3_aim_world_z_m`, `v3_aim_ballistic_pitch_down_rad`. The three contributions are invalidated to NaN for absent transaction evidence; validity false never means a zero contribution.
- `tests/test_absolute_aim_reference.cpp`: real bridge integration proves selected armor identity, point/reference pitch agreement, and clearing on target loss.
- `tests/test_v3_runtime_policy.cpp`: real PTY publisher records retain the earlier selected point after a newer snapshot arrives; a later camera frame cannot replace the earlier transaction evidence; failed/rate-limited records omit it; exact CSV values and invalidation are checked.
- This report.

The evidence sample identity is the adjacent sent command sequence and reference timestamp. Range and world-z are metres; world-z is up-positive; ballistic contribution is down-positive radians. No new field is inferred from command pitch, so drift cannot explain itself algebraically.

## RED / GREEN evidence

1. Added the tracking tests before production code. `/usr/bin/python3 -m pytest tests/test_analyze_v3_tracking.py -q` exited 1: **26 failed**, all because the tracking analyzer had not been implemented. The helper asserted the missing module file before attempting import.
2. Initial implementation exited 1: **25 passed, 1 failed**. The remaining failure was an incorrect independent fixture expectation: atan(0.2/6) is 1.909152433 degrees, not greater than 2 degrees. Corrected the test's hand-derived expected angle; repeated test command exited 0, **26 passed**.
3. Added C++ observability assertions before the fields existed. `cmake --build build-v3 --target test_v3_runtime_policy test_absolute_aim_reference -j2` exited 2 on missing `sent_aim_point`, `v3_pitch_evidence_valid` and CSV fields. Added publisher snapshot-coherence assertions; `cmake --build build-v3 --target test_v3_runtime_policy -j2` exited 2 because the four-field snapshot initializer was not supported. `cmake --build build-v3 --target test_absolute_aim_reference -j2` exited 2 on missing `TrackResult::absolute_aim_point`.
4. Implemented the minimal evidence chain. Both C++ targets built with exit 0. `ctest --test-dir build-v3 -R 'v3_runtime_policy|absolute_aim_reference' --output-on-failure` exited 0, **2/2 targets passed** (7.88 s).
5. Added saturation safety bits and missing shutdown-tail packet tests. Python exited 1: **3 failed, 26 passed**. Bits 5/6 did not yet count unsafe fire output, and the final packet count was not audited. Added the full fire inhibition mask and final state/telemetry count checks. Python exited 0, **29 passed**.
6. Added a contiguous but half-rate stream test plus independent nonzero-height range attribution and replay tests. Python exited 1: **2 failed, 30 passed**. The half-rate stream wrongly passed. A misplaced assertion from an adjacent test was also caught and restored to its intended test. Added state/telemetry rate, gap and endpoint checks. Final focused Python exited 0, **32 passed**.

The synthetic constant-height/range horizontal fixture reports zero unexplained drift (below the requested 0.2-degree synthetic limit). This is a synthetic regression result only. The 0.4-degree unexplained drift fixture fails the 0.3-degree live numeric criterion. A 0.5 gain fixture and 1.1-degree actual pitch bias also fail.

## Full automated verification

Both `build-final` and firmware host `build-final` were absent before this run.

| Command / stage | Actual result |
| --- | --- |
| `cmake -S . -B build-final -DSF2_BUILD_TESTS=ON` | Exit 0; existing optional Galaxy SDK headers warning |
| `cmake --build build-final -j2` | Exit 2; inherited Conda/system libcurl symbol-version link conflict |
| Reproduce with `cmake --build build-final --target sf2_calib_capture -j2` | Exit 2; same `CURL_OPENSSL_4` unresolved symbols |
| `cmake -S . -B build-final -DSF2_BUILD_TESTS=ON -DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link,/lib/x86_64-linux-gnu` | Exit 0; matches existing working build-v3 environment override |
| `cmake --build build-final --clean-first -j2` | Exit 0; fresh full visual build, including sf2_main and all test targets |
| `ctest --test-dir build-final --output-on-failure` | Exit 0; **30/30 passed**, 29.43 s |
| `cmake -S firmware/gimbal_ec_v3/tests/host -B firmware/gimbal_ec_v3/tests/host/build-final` | Exit 0 |
| `cmake --build firmware/gimbal_ec_v3/tests/host/build-final -j2` | Exit 0 |
| `ctest --test-dir firmware/gimbal_ec_v3/tests/host/build-final --output-on-failure` | Exit 0; **64/64 passed**, 0.18 s |
| `make -C firmware/gimbal_ec_v3 clean` then `make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2` | Both exit 0; ELF/HEX/BIN generated |
| `/usr/bin/python3 -m pytest tests/test_analyze_v3_shadow.py tests/test_check_v3_attitude.py tests/test_analyze_v3_step_response.py tests/test_analyze_v3_tracking.py -q` | Exit 0; **185 passed**, 153.26 s |
| `/usr/bin/python3 -m pytest tests/test_compute_gimbal_ff.py tests/test_uart_latency.py -q` | Exit 0; **8 passed**, 0.03 s |
| `./build-final/tests/test_v3_config --gtest_filter=V3MigrationConfig.ProductionProfileIsSafeAngleOnlyV3WithoutLegacyServoControls` | Exit 0; **1/1 passed** |
| `git diff --check`; `git diff --cached --check`; `/usr/bin/python3 -m py_compile tools/analyze_v3_tracking.py` | Each exit 0; staged check passed after normalizing log whitespace |
| Exact horizontal analyzer command | Exit 2: trace absent; no horizontal report created |

The literal unmodified default build did **not** pass; the environment-corrected clean build did. The full build is not represented as warning-free.

Root-cause evidence: default discovery uses system OpenCV/GDAL/netCDF plus Conda yaml-cpp and its rpath. `objdump -T` shows system `curl_easy_init` has `CURL_OPENSSL_4`, whereas Conda's is unversioned `Base`. The existing `build-v3/CMakeCache.txt` already has the system `-rpath-link` override; the fresh default cache did not. Applying that exact environment-only override resolves the same failing link without source edits.

Inherited warnings:

- Optional Galaxy SDK headers absent; OpenCV camera fallback configured.
- Third-party serial floating-point/enumeration arithmetic deprecation at `third_party/serial/src/impl/unix.cc:527`.
- Existing TensorRT headers emit deprecated API warnings (PluginV2/creator/version, stream reader, GPU allocator, output allocator, dynamic quantization and attention).
- ARM: IST8310 I2C argument pointer types; whitespace after continuation backslashes in BMI088/INS; ignored packed attribute in remote_control.h; unused static IMU declarations in INS.h; unused referee variable; discarded const qualifier in Data.c.
No warning originated in the new analyzer or added observability lines.

ARM size: text **72,252**, data **280**, bss **32,944**, total **105,476** bytes.
ELF SHA-256: `5eb10e786d192018aba539aac8039feea75a33f8640c0163fb1eb8fc67c62342`.
BIN SHA-256: `69c26a1782b6aebe955f6daae0b98dc50ff0c958848f1e24597773ae96a87408`.
These are build artifacts, not proof of flashed or operating hardware.

## Self-review and acceptance limits

- Fixed-target uses peak absolute yaw/pitch error ≤0.5 degrees. Moving/horizontal/replay uses p95 ≤1 degree; each sufficiently excited axis must have gain 0.90–1.10.
- Horizontal pitch attribution is an exact telescoping split: range changes evaluated at baseline height, then height changes evaluated at current range, plus independent ballistic correction. Constant calibration offsets cancel; no command-fitted trend is removed. Residual peak-to-peak catches excursions that later return to baseline.
- Gain/lag are sampled host-receive-time estimates, with yaw unwrap, positive-delay search 0–500 ms at 10 ms resolution and common support. The intercept is fitted; signed bias and instantaneous errors are separately reported. Ramps or repetitive stimuli can make delay ambiguous. Constant axes have null gain/lag/overshoot and require separate step acceptance.
- Tracking overshoot is envelope excursion, not a replacement for the existing isolated-step analyzer's rise/settling/overshoot checks.
- EC cumulative saturation increments are divided by conservative control-tick count, not by 100 Hz state count. EC CRC/drop increments are wrap-aware and include first observed fault counts.
- Transaction sequence gaps, changed/reordered duplicate states/telemetry, mixed epochs, missing fields, invalid numeric/boolean values, missing completion, hidden tail packets, rejected unsafe states and poor stream timing cannot receive a passing report.
- A valid-target sent reference without selected pitch evidence fails closed. State flags, output counts and packet audit also cover non-tracking events. Fire safety includes watchdog, both saturation flags, epoch/sequence/limit/timing/reference-time faults, and missing IMU/attitude/auto/target status.
- Fire request events and fire output samples have different clocks; their difference is not a rejected-request count.
- Video/physical height constancy, red predicted frame behavior, between-packet outputs, real watchdog timing and physical injection outcomes cannot be proven by sampled CSV. `hardware_accepted` always remains false.
- The production profile test and empty diff for `configs/live_mer139_v3.yaml` confirm the existing gates remain false. No automatic V1 fallback was added.
- CSV fields are inserted before the existing terminal completion field so existing last-column completion checks remain valid. Full existing Python and C++ suites passed with the extended CSV.
- No control or prediction logic was retuned. Additional files only transport/serialize independent observation evidence.

## Physical pending checklist

- [ ] Task 15: real ≥600 s UART soak with raw full-duplex capture, passing shadow JSON, timing/CRC/epoch evidence and signed operator record.
- [ ] Task 16: physical mounting/quaternion/sign/epoch calibration and stored measured constant.
- [ ] Task 17: secured unloaded angle-only tuning, both axes, ±5-degree 90–110% gain, unchanged-pitch ≤0.2-degree motion, fixed-target/nonzero-attitude/loss/reacquisition evidence.
- [ ] Task 18 velocity-only: measured limits/cutoff, replay and secured live comparison showing reduced lag without unacceptable overshoot.
- [ ] Task 18 acceleration: measured gain progression after velocity passes, improved acceleration-phase error, no new oscillation or >5 percentage-point added saturation.
- [ ] Task 19: genuine `build/v3_fixed_trace.csv` and `build/v3_horizontal_trace.csv` plus video and target height/range measurements. Both were checked and absent.
- [ ] Task 19: real loss/reacquisition, target-ID change, epoch rejection, yaw wrap, mechanical limit, 50/150 ms watchdog, CRC corruption, dropped state and time-sync-loss evidence; every physical fault case records expected/actual status and no fire output.
- [ ] Operator-reviewed fire acceptance and explicit matched V1 rollback/restart validation. No such physical execution was performed here.

Available safe regressions were run in the full suites: controller loss hold, integrator/target/epoch reset, shortest-path yaw wrap, limit transitions, both watchdog thresholds, corrupted CRC and mailbox rejection, dropped/duplicate/reordered state handling, time-sync loss and final-send derivative/fire invalidation. These are software outcomes only.

After prerequisites and real capture, the exact pending horizontal command is:

```bash
/usr/bin/python3 tools/analyze_v3_tracking.py --trace build/v3_horizontal_trace.csv --output build/v3_horizontal_report.json
```

Observed now: exit 2, `tracking analysis failed: cannot open trace: [Errno 2] No such file or directory: 'build/v3_horizontal_trace.csv'`. `build/v3_horizontal_report.json` was also verified absent. No fake pass report or fabricated trace was created.

## Key diagnostic output and provenance

The reproduced linker error (exit 2) included:

```text
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_easy_strerror@CURL_OPENSSL_4'
collect2: error: ld returned 1 exit status
```

These diagnostic commands exited 0:

```bash
objdump -T /usr/lib/x86_64-linux-gnu/libcurl.so.4 | rg 'curl_easy_init'
objdump -T /home/ubuntu22/miniconda3/lib/libcurl.so.4 | rg 'curl_easy_init'
rg 'CMAKE_EXE_LINKER_FLAGS:|YAML_CPP_LIBRARY:|OpenCV_DIR:' build-final/CMakeCache.txt build-v3/CMakeCache.txt
sha256sum firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.elf firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.bin
```

Observed symbol versions were `CURL_OPENSSL_4 curl_easy_init` (system) and
`Base curl_easy_init` (Conda). Before the workaround, `build-final` had
empty `CMAKE_EXE_LINKER_FLAGS`; `build-v3` had
`-Wl,-rpath-link,/lib/x86_64-linux-gnu`. Both selected system OpenCV and
Conda yaml-cpp. Artifact hashes and sizes are retained above.

Final suite output summaries:

```text
100% tests passed, 0 tests failed out of 30
Total Test time (real) = 29.43 sec
100% tests passed, 0 tests failed out of 64
Total Test time (real) = 0.18 sec
185 passed in 153.26s (0:02:33)
8 passed in 0.03s
[  PASSED  ] 1 test.  (production safe-profile test)
```

The raw appendix was removed for review readability. Its original is retained
in implementation commit `3b7c56e`; its initial default-build log was already
tool-truncated, while the isolated reproduction preserved the failure. The
command results, exact counts, RED/GREEN sequence, warnings, artifact hashes
and physical-pending evidence above are historical results from that
implementation verification. This report-only condensation does not claim a
new suite run; its check is `git diff --check`.

## Review fix round 1 — independent commands, valid attitude, clock alignment

Base: `5f083d3`. Independent review identified three Important fail-open paths:
commands on no-state rows bypassed evidence validation; control checks omitted
cached-state sends; and tracking feedback could lack IMU/attitude validity.
It also found that command identity/time were not validated and references
were incorrectly assigned a cached state's receive time. The minor EC-drop
inconsistency was verified: an isolated `rx_drop_count=3` previously passed.

Changes are limited to `tools/analyze_v3_tracking.py`, its Python test file,
the operation guide, and this report. No C++ trace fields or mapping code,
firmware, configuration, control/fire/feedforward gates, or gains changed.

- Every sent command is now audited before state handling. Valid-target sends
  require independent selected pitch evidence; all such sends contribute to
  control and pitch-drift audits even when state is cached or absent. Fire
  requests with missing/unsafe state or invalid intent fail acceptance.
- Both IMU_VALID and ATTITUDE_VALID are required on tracking feedback,
  including the 50 ms pairing margins and active-target samples outside the
  interpolated metric span. Invalid intervals are counted, not filtered out.
- Command sequence and reference time are required finite unsigned 16-/32-bit
  integers. Duplicate/reordered IDs reject the file; skipped command IDs and
  any EC drop count fail acceptance. Command and state epochs must agree.
- The sender's actual mapping was checked in `ClockSyncEstimator::vision_to_ec`
  and `GimbalV3Link::send_checked`: EC reference time equals host reference time
  plus C++ `llround(offset)`, modulo 2^32. The analyzer reverses that mapping,
  including positive/negative half-away-from-zero rounding. Adjacent feedback
  transactions resolve only the wrap cycle, never the reference epoch itself.
- A mapping must have exactly one candidate within 50 ms of adjacent
  feedback. Regressing reference times, conflicting values at a repeated
  epoch, missing sync, >50 ms reference gaps and interpolation through target
  loss reject the analysis. Repeated identical source samples remain possible;
  every transmitted instance is still audited independently.
- Distinct mapped reference epochs and distinct feedback receive times form
  separate timelines. Metrics interpolate reference values at feedback times
  without extrapolation; excluded boundary feedback is counted and remains
  subject to safety checks. Lag includes UART/host receive latency; it is not
  an EC actuator-delay measurement or proof of EC command acknowledgement.

### RED and GREEN

All tracking commands below use `/usr/bin/python3 -m pytest tests/test_analyze_v3_tracking.py -q`, except where another exact command is given.

| Stage | Observed result |
| --- | --- |
| Added review regressions before implementation | Exit 1: `19 failed, 32 passed in 19.25s` |
| Initial implementation | Exit 1: `1 failed, 50 passed in 14.86s`; slow-stream fixture now failed earlier on inconsistent command/state clocks |
| Updated slow-stream fixture to slow both independent clocks; added guards | Exit 0: `62 passed in 18.50s` |
| Boundary-invalid-attitude RED: `/usr/bin/python3 -m pytest tests/test_analyze_v3_tracking.py -q -k 'outside_interpolated_span or receive_latency or cpp_rounding'` | Exit 1: `1 failed, 4 passed, 59 deselected in 0.84s` |
| Audited attitude in pairing margins; final tracking suite | Exit 0: `64 passed in 5.80s` |
| `/usr/bin/python3 -m pytest tests/test_analyze_v3_tracking.py tests/test_analyze_v3_step_response.py -q` | Exit 0: `92 passed in 20.32s` |
| `/usr/bin/python3 -m py_compile tools/analyze_v3_tracking.py` | Exit 0 |
| `git diff --check` | Exit 0 |

Initial RED outputs included `assert not report["pass"]` observing True for
disabled-control cached/no-state sends, invalid IMU/attitude, and isolated EC
drops; `DID NOT RAISE AnalysisError` for missing evidence and NaN/out-of-range
IDs/times; and lag `Obtained: 0.05, Expected: 0.09`. Command-only/state-only
asynchronous rows previously failed with `insufficient distinct tracking
evidence`. All these tests now pass. The later boundary probe observed zero
invalid-attitude samples where one was required; that interval is now counted.

Coverage includes 16-bit sequence and 32-bit reference-time wrap, signed
offset rounding at ±1234.5 us with a strict 0.1 us assertion, independently
mapped command epochs, arbitrary no-state commands, missing/unsafe evidence,
sequence reorder/duplicates, out-of-bounds pairing, and conflicting epochs.
A separate latency fixture has 20 ms simulated response delay plus 30 ms
feedback receive delay and correctly reports 50 ms; no physical measurement
is implied. The original pitch-decomposition regression remains unchanged.

Only Python analysis and documentation changed, so C++/ARM builds were not
rerun for this fix. Their original results above are not claimed as new runs.
The horizontal command was rerun exactly as listed above: exit 2, missing
`build/v3_horizontal_trace.csv`; no pass report was generated. All physical
pending checklist items remain open and every live gate remains false.
