# Task 19 software acceptance and operating guide report

Status: SOFTWARE_IMPLEMENTED_AND_VERIFIED; HARDWARE_GATE_PENDING.
Base: `29caabc` (`docs: record reviewed trajectory software gate`).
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
2. Initial implementation produced **25 passed, 1 failed**. The remaining failure was an incorrect independent fixture expectation: atan(0.2/6) is 1.909152433 degrees, not greater than 2 degrees. Corrected the test's hand-derived expected angle; repeated test command exited 0, **26 passed**.
3. Added C++ observability assertions before the fields existed. `cmake --build build-v3 --target test_v3_runtime_policy test_absolute_aim_reference -j2` exited 2 on missing `sent_aim_point`, `v3_pitch_evidence_valid` and CSV fields. Added publisher snapshot-coherence assertions and separately rebuilt: exit 2 also showed the four-field snapshot initializer was not supported. The absolute-reference target separately exited 2 on missing `TrackResult::absolute_aim_point`.
4. Implemented the minimal evidence chain. Both C++ targets built with exit 0. `ctest --test-dir build-v3 -R 'v3_runtime_policy|absolute_aim_reference' --output-on-failure` exited 0, **2/2 targets passed** (7.88 s).
5. Added saturation safety bits and missing shutdown-tail packet tests. Python exited 1: **3 failed, 26 passed**. Bits 5/6 did not yet count unsafe fire output, and the final packet count was not audited. Added the full fire inhibition mask and final state/telemetry count checks. Python exited 0, **29 passed**.
6. Added a contiguous but half-rate stream test plus independent nonzero-height range attribution and replay tests. The half-rate stream wrongly passed. A misplaced assertion from an adjacent test was also caught and restored to its intended test. Added state/telemetry rate, gap and endpoint checks. Final focused Python exited 0, **32 passed**.

The synthetic constant-height/range horizontal fixture reports zero unexplained drift (below the requested 0.2-degree synthetic limit). This is a synthetic regression result only. The 0.4-degree unexplained drift fixture fails the 0.3-degree live numeric criterion. A 0.5 gain fixture and 1.1-degree actual pitch bias also fail.

## Full automated verification

Both `build-final` and firmware host `build-final` were absent before this run.

| Command / stage | Actual result |
| --- | --- |
| `cmake -S . -B build-final -DSF2_BUILD_TESTS=ON` | Exit 0; existing optional Galaxy SDK headers warning |
| `cmake --build build-final -j2` | Exit 2; inherited Conda/system libcurl symbol-version link conflict |
| Reproduce with `cmake --build build-final --target sf2_calib_capture -j2` | Exit 2; same `CURL_OPENSSL_4` unresolved symbols |
| Reconfigure with `-DCMAKE_EXE_LINKER_FLAGS=-Wl,-rpath-link,/lib/x86_64-linux-gnu` | Exit 0; matches existing working build-v3 environment override |
| `cmake --build build-final --clean-first -j2` | Exit 0; fresh full visual build, including sf2_main and all test targets |
| `ctest --test-dir build-final --output-on-failure` | Exit 0; **30/30 passed**, 29.43 s |
| Host firmware configure/build at `firmware/gimbal_ec_v3/tests/host/build-final` | Both exit 0 |
| Host firmware CTest | Exit 0; **64/64 passed**, 0.18 s |
| `make -C firmware/gimbal_ec_v3 clean` then `make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2` | Both exit 0; ELF/HEX/BIN generated |
| Required four Python suites with `/usr/bin/python3` | Exit 0; **185 passed**, 153.26 s |
| Remaining Python suites: compute_gimbal_ff and uart_latency | Exit 0; **8 passed** |
| Production V3 safe-profile test | Exit 0; **1/1 passed** |
| `git diff --check`, Python py_compile | Exit 0 |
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

## Verification output appendix

The final successful verification output is retained below, with trailing whitespace normalized for the repository. The first default visual build output was tool-truncated; its precise failure was reproduced separately with complete output, also included. This limitation is explicit rather than presenting the truncated first log as complete.

### Initial visual configure

```text
-- The C compiler identification is GNU 12.3.0
-- The CXX compiler identification is GNU 12.3.0
-- Detecting C compiler ABI info
-- Detecting C compiler ABI info - done
-- Check for working C compiler: /usr/bin/cc - skipped
-- Detecting C compile features
-- Detecting C compile features - done
-- Detecting CXX compiler ABI info
-- Detecting CXX compiler ABI info - done
-- Check for working CXX compiler: /usr/bin/c++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
-- Found OpenCV: /usr (found version "4.5.4") found components: core imgproc highgui videoio calib3d dnn
CMake Warning at CMakeLists.txt:140 (message):
  Galaxy SDK headers not found.  Daheng camera support will use OpenCV
  fallback.


-- Configuring done
-- Generating done
-- Build files have been written to: /home/ubuntu22/Astra/Autoaim_workv3/build-final
```

### Initial default visual build (tool-truncated; reproduced below)

```text
[  1%] Building C object CMakeFiles/gimbal_v3_wire.dir/shared/gimbal_protocol/gimbal_v3_wire.c.o
[  1%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/serial.cc.o
[  2%] Linking C static library libgimbal_v3_wire.a
[  2%] Built target gimbal_v3_wire
[  3%] Building CXX object tools/CMakeFiles/sf2_tools.dir/math_tools.cpp.o
[  4%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/unix.cc.o
/home/ubuntu22/Astra/Autoaim_workv3/third_party/serial/src/impl/unix.cc: In member function ‘void serial::Serial::SerialImpl::reconfigurePort()’:
/home/ubuntu22/Astra/Autoaim_workv3/third_party/serial/src/impl/unix.cc:527:28: warning: arithmetic between floating-point type ‘double’ and enumeration type ‘serial::stopbits_t’ is deprecated [-Wdeprecated-enum-float-conversion]
  527 |     byte_time_ns_ += ((1.5 - stopbits_one_point_five) * bit_time_ns);
      |                        ~~~~^~~~~~~~~~~~~~~~~~~~~~~~~
[  5%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/list_ports/list_ports_linux.cc.o
Warning: truncated output (original token count: 10059)
Total output lines: 446

[  5%] Linking CXX static library libserial.a
[  5%] Built target serial
[  6%] Building CXX object tools/CMakeFiles/v3_ec_simulator.dir/v3_ec_simulator.cpp.o
[  7%] Building CXX object tools/CMakeFiles/sf2_tools.dir/trajectory.cpp.o
[  8%] Building CXX object tools/CMakeFiles/sf2_tools.dir/extended_kalman_filter.cpp.o
[  9%] Building C object tools/CMakeFiles/v3_ec_simulator.dir/__/firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c.o
[ 10%] Building C object tools/CMakeFiles/v3_ec_simulator.dir/__/firmware/gimbal_ec_v3/App/Src/V3AimWorld.c.o
[ 11%] Building C object tools/CMakeFiles/v3_ec_simulator.dir/__/firmware/gimbal_ec_v3/App/Src/V3AimControl.c.o
[ 12%] Linking CXX executable ../v3_ec_simulator
[ 12%] Built target v3_ec_simulator
[ 13%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/armor_packet.cpp.o
[ 14%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/ec_uart_protocol.cpp.o
[ 15%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/ec_uart_stream_parser.cpp.o
[ 15%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/gimbal_v3.cpp.o
[ 16%] Linking CXX static library libsf2_protocol.a
[ 16%] Built target sf2_protocol
[ 17%] Building CXX object vision/CMakeFiles/sf2_vision.dir/yolo_detector.cpp.o
[ 18%] Building CXX object vision/CMakeFiles/sf2_vision.dir/tensorrt_runner.cpp.o
In file included from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimeCommon.h:34,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:22,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:27,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:22,
                 from /home/ubuntu22/Astra/Autoaim_workv3/vision/tensorrt_runner.cpp:12:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: In member function ‘virtual int32_t nvinfer1::IPluginV2Ext::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:639:75: warning: ‘nvinfer1::PluginVersion::kV2_EXT’ is deprecated [-Wdeprecated-declarations]
  639 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_EXT) << 24U)
      |                                                                           ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:99:5: note: declared here
   99 |     kV2_EXT TRT_DEPRECATED_ENUM = 1,
      |     ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:639:75: warning: ‘nvinfer1::PluginVersion::kV2_EXT’ is deprecated [-Wdeprecated-declarations]
  639 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_EXT) << 24U)
      |                                                                           ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:99:5: note: declared here
   99 |     kV2_EXT TRT_DEPRECATED_ENUM = 1,
      |     ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: In member function ‘virtual int32_t nvinfer1::IPluginV2IOExt::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:758:75: warning: ‘nvinfer1::PluginVersion::kV2_IOEXT’ is deprecated [-Wdeprecated-declarations]
  758 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_IOEXT) << 24U)
      |                                                                           ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:101:5: note: declared here
  101 |     kV2_IOEXT TRT_DEPRECATED_ENUM = 2,
      |     ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:758:75: warning: ‘nvinfer1::PluginVersion::kV2_IOEXT’ is deprecated [-Wdeprecated-declarations]
  758 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_IOEXT) << 24U)
      |                                                                           ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:101:5: note: declared here
  101 |     kV2_IOEXT TRT_DEPRECATED_ENUM = 2,
      |     ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:840:104: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  840 |     virtual IPluginV2* createPlugin(AsciiChar const* name, PluginFieldCollection const* fc) noexcept = 0;
      |                                                                                                        ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:858:11: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  858 |         = 0;
      |           ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:921:31: warning: ‘IPluginCreator’ is deprecated [-Wdeprecated-declarations]
  921 | using IPluginCreator = v_1_0::IPluginCreator;
      |                               ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:784:22: note: declared here
  784 | class TRT_DEPRECATED IPluginCreator : public IPluginCreatorInterface
      |                      ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:921:45: warning: ‘IPluginCreator’ is deprecated [-Wdeprecated-declarations]
  921 | using IPluginCreator = v_1_0::IPluginCreator;
      |                                             ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:784:22: note: declared here
  784 | class TRT_DEPRECATED IPluginCreator : public IPluginCreatorInterface
      |                      ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:666:47: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  666 |     virtual IPluginV2& getPlugin() noexcept = 0;
      |                                               ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1176:113: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
 1176 |     virtual IPluginV2Layer* addPluginV2(ITensor* const* inputs, int32_t nbInputs, IPluginV2& plugin) noexcept = 0;
      |                                                                                                                 ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual int32_t nvinfer1::IPluginV2DynamicExt::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:553:53: warning: ‘nvinfer1::PluginVersion::kV2_DYNAMICEXT’ is deprecated [-Wdeprecated-declarations]
  553 |         return (static_cast<int32_t>(PluginVersion::kV2_DYNAMICEXT) << 24 | (NV_TENSORRT_VERSION & 0xFFFFFF));
      |                                                     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:103:5: note: declared here
  103 |     kV2_DYNAMICEXT TRT_DEPRECATED_ENUM = 3,
      |     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:553:53: warning: ‘nvinfer1::PluginVersion::kV2_DYNAMICEXT’ is deprecated [-Wdeprecated-declarations]
  553 |         return (static_cast<int32_t>(PluginVersion::kV2_DYNAMICEXT) << 24 | (NV_TENSORRT_VERSION & 0xFFFFFF));
      |                                                     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:103:5: note: declared here
  103 |     kV2_DYNAMICEXT TRT_DEPRECATED_ENUM = 3,
      |     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:689:30: warning: ‘IStreamReader’ is deprecated [-Wdeprecated-declarations]
  689 | using IStreamReader = v_1_0::IStreamReader;
      |                              ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:607:22: note: declared here
  607 | class TRT_DEPRECATED IStreamReader : public IVersionedInterface
      |                      ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:689:43: warning: ‘IStreamReader’ is deprecated [-Wdeprecated-declarations]
  689 | using IStreamReader = v_1_0::IStreamReader;
      |                                           ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:607:22: note: declared here
  607 | class TRT_DEPRECATED IStreamReader : public IVersionedInterface
      |                      ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual void* nvinfer1::v_1_0::IGpuAllocator::all…5059 tokens truncated…Axis() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5759:30: warning: ‘virtual int32_t nvinfer1::apiv::VDynamicQuantizeLayer::getAxis() const’ is deprecated [-Wdeprecated-declarations]
 5759 |         return mImpl->getAxis();
      |                ~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:999:36: note: declared here
  999 |     TRT_DEPRECATED virtual int32_t getAxis() const noexcept = 0;
      |                                    ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘void nvinfer1::IDynamicQuantizeLayer::setBlockSize(int32_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5772:28: warning: ‘virtual void nvinfer1::apiv::VDynamicQuantizeLayer::setBlockSize(int32_t)’ is deprecated [-Wdeprecated-declarations]
 5772 |         mImpl->setBlockSize(size);
      |         ~~~~~~~~~~~~~~~~~~~^~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1002:33: note: declared here
 1002 |     TRT_DEPRECATED virtual void setBlockSize(int32_t axis) noexcept = 0;
      |                                 ^~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘int32_t nvinfer1::IDynamicQuantizeLayer::getBlockSize() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5782:35: warning: ‘virtual int32_t nvinfer1::apiv::VDynamicQuantizeLayer::getBlockSize() const’ is deprecated [-Wdeprecated-declarations]
 5782 |         return mImpl->getBlockSize();
      |                ~~~~~~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1001:36: note: declared here
 1001 |     TRT_DEPRECATED virtual int32_t getBlockSize() const noexcept = 0;
      |                                    ^~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘bool nvinfer1::IAttention::setCausal(bool)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:7028:32: warning: ‘virtual bool nvinfer1::apiv::VAttention::setCausal(bool)’ is deprecated [-Wdeprecated-declarations]
 7028 |         return mImpl->setCausal(isCausal);
      |                ~~~~~~~~~~~~~~~~^~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:917:33: note: declared here
  917 |     TRT_DEPRECATED virtual bool setCausal(bool isCausal) noexcept = 0;
      |                                 ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘bool nvinfer1::IAttention::getCausal() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:7042:32: warning: ‘virtual bool nvinfer1::apiv::VAttention::getCausal() const’ is deprecated [-Wdeprecated-declarations]
 7042 |         return mImpl->getCausal();
      |                ~~~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:918:33: note: declared here
  918 |     TRT_DEPRECATED virtual bool getCausal() const noexcept = 0;
      |                                 ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘nvinfer1::IAttention* nvinfer1::INetworkDefinition::addAttention(nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::AttentionNormalizationOp, bool)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:9635:35: warning: ‘virtual nvinfer1::IAttention* nvinfer1::apiv::VNetworkDefinition::addAttention(nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::AttentionNormalizationOp, bool)’ is deprecated [-Wdeprecated-declarations]
 9635 |         return mImpl->addAttention(query, key, value, normOp, causal);
      |                ~~~~~~~~~~~~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1241:40: note: declared here
 1241 |     TRT_DEPRECATED virtual IAttention* addAttention(
      |                                        ^~~~~~~~~~~~
[ 22%] Linking CXX executable ../sf2_trt_probe
[ 22%] Built target sf2_trt_probe
[ 23%] Building CXX object tests/CMakeFiles/test_ekf_nis.dir/test_ekf_nis.cpp.o
[ 24%] Linking CXX executable test_sanity
[ 24%] Built target test_sanity
[ 24%] Building CXX object tests/CMakeFiles/test_trajectory.dir/test_trajectory.cpp.o
[ 25%] Linking CXX executable test_trajectory
[ 25%] Built target test_trajectory
[ 26%] Building CXX object tests/CMakeFiles/test_uart_protocol.dir/test_uart_protocol.cpp.o
[ 27%] Linking CXX executable test_uart_protocol
[ 27%] Built target test_uart_protocol
[ 28%] Building CXX object tests/CMakeFiles/test_uart_stream_parser.dir/test_uart_stream_parser.cpp.o
[ 29%] Linking CXX executable test_ekf_nis
[ 29%] Built target test_ekf_nis
[ 30%] Building CXX object tests/CMakeFiles/test_gimbal_v3_wire.dir/test_gimbal_v3_wire.cpp.o
[ 30%] Linking CXX executable test_uart_stream_parser
[ 30%] Built target test_uart_stream_parser
[ 30%] Building CXX object tests/CMakeFiles/test_gimbal_v3_stream_parser.dir/test_gimbal_v3_stream_parser.cpp.o
[ 31%] Linking CXX executable test_gimbal_v3_wire
[ 31%] Built target test_gimbal_v3_wire
[ 32%] Building CXX object tests/CMakeFiles/test_gimbal_v3_cpp.dir/test_gimbal_v3_cpp.cpp.o
[ 33%] Linking CXX executable test_gimbal_v3_stream_parser
[ 33%] Built target test_gimbal_v3_stream_parser
[ 34%] Building CXX object tests/CMakeFiles/test_v3_end_to_end_pty.dir/test_v3_end_to_end_pty.cpp.o
[ 35%] Linking CXX executable test_gimbal_v3_cpp
[ 35%] Built target test_gimbal_v3_cpp
[ 36%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/armor.cpp.o
[ 37%] Linking CXX executable test_v3_end_to_end_pty
[ 37%] Built target test_v3_end_to_end_pty
[ 38%] Building CXX object io/CMakeFiles/sf2_io.dir/clock_sync_estimator.cpp.o
[ 39%] Building CXX object io/CMakeFiles/sf2_io.dir/daheng_camera.cpp.o
[ 40%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/solver.cpp.o
[ 41%] Building CXX object io/CMakeFiles/sf2_io.dir/gimbal_v3_link.cpp.o
[ 42%] Building CXX object io/CMakeFiles/sf2_io.dir/uart_link.cpp.o
[ 43%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/target.cpp.o
[ 44%] Linking CXX static library libsf2_io.a
[ 44%] Built target sf2_io
[ 45%] Building CXX object src/CMakeFiles/sf2_ec_probe.dir/ec_probe.cpp.o
[ 45%] Linking CXX executable ../sf2_ec_probe
[ 45%] Built target sf2_ec_probe
[ 46%] Building CXX object src/CMakeFiles/sf2_calib_capture.dir/calib_capture.cpp.o
[ 47%] Linking CXX executable ../sf2_calib_capture
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_getinfo@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_perform@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_cleanup@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_global_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_remove_handle@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_addpart@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_version_info@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_name@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_filename@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_info_read@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_setopt@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_free@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_cleanup@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_data_cb@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_perform@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_add_handle@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_slist_free_all@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_easy_strerror@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_slist_append@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_poll@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_version@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_setopt@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_data@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_wait@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_global_cleanup@CURL_OPENSSL_4'
collect2: error: ld returned 1 exit status
gmake[2]: *** [src/CMakeFiles/sf2_calib_capture.dir/build.make:112: sf2_calib_capture] Error 1
gmake[1]: *** [CMakeFiles/Makefile2:698: src/CMakeFiles/sf2_calib_capture.dir/all] Error 2
gmake[1]: *** Waiting for unfinished jobs....
[ 48%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/tracker.cpp.o
[ 49%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/aimer.cpp.o
[ 49%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/outpost_direction_estimator.cpp.o
[ 50%] Linking CXX static library libsf2_auto_aim.a
[ 50%] Built target sf2_auto_aim
gmake: *** [Makefile:101: all] Error 2
```

### Complete isolated link-failure reproduction

```text
Consolidate compiler generated dependencies of target gimbal_v3_wire
Consolidate compiler generated dependencies of target serial
[  5%] Built target gimbal_v3_wire
[ 21%] Built target serial
Consolidate compiler generated dependencies of target sf2_tools
Consolidate compiler generated dependencies of target sf2_protocol
[ 42%] Built target sf2_tools
[ 63%] Built target sf2_protocol
Consolidate compiler generated dependencies of target sf2_io
[ 89%] Built target sf2_io
Consolidate compiler generated dependencies of target sf2_calib_capture
[ 94%] Linking CXX executable ../sf2_calib_capture
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_getinfo@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_perform@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_cleanup@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_global_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_remove_handle@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_addpart@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_version_info@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_name@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_filename@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_info_read@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_setopt@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_free@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_cleanup@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_data_cb@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_perform@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_add_handle@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_slist_free_all@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_easy_strerror@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_slist_append@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_poll@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_version@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_setopt@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_mime_data@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_init@CURL_OPENSSL_4'
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_multi_wait@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to `curl_global_cleanup@CURL_OPENSSL_4'
collect2: error: ld returned 1 exit status
gmake[3]: *** [src/CMakeFiles/sf2_calib_capture.dir/build.make:112: sf2_calib_capture] Error 1
gmake[2]: *** [CMakeFiles/Makefile2:698: src/CMakeFiles/sf2_calib_capture.dir/all] Error 2
gmake[1]: *** [CMakeFiles/Makefile2:705: src/CMakeFiles/sf2_calib_capture.dir/rule] Error 2
gmake: *** [Makefile:303: sf2_calib_capture] Error 2
```

### System/Conda symbol and cache diagnosis

```text
000000000001e780 g    DF .text	0000000000000061  CURL_OPENSSL_4 curl_easy_init
0000000000039820 g    DF .text	000000000000010e  Base        curl_easy_init
build-v3/CMakeCache.txt:CMAKE_EXE_LINKER_FLAGS:STRING=-Wl,-rpath-link,/lib/x86_64-linux-gnu
build-v3/CMakeCache.txt:OpenCV_DIR:PATH=/usr/lib/x86_64-linux-gnu/cmake/opencv4
build-v3/CMakeCache.txt:YAML_CPP_LIBRARY:FILEPATH=/home/ubuntu22/miniconda3/lib/libyaml-cpp.so
build-final/CMakeCache.txt:CMAKE_EXE_LINKER_FLAGS:STRING=
build-final/CMakeCache.txt:OpenCV_DIR:PATH=/usr/lib/x86_64-linux-gnu/cmake/opencv4
build-final/CMakeCache.txt:YAML_CPP_LIBRARY:FILEPATH=/home/ubuntu22/miniconda3/lib/libyaml-cpp.so
```

### Environment-corrected visual configure

```text
CMake Warning at CMakeLists.txt:140 (message):
  Galaxy SDK headers not found.  Daheng camera support will use OpenCV
  fallback.


-- Configuring done
-- Generating done
-- Build files have been written to: /home/ubuntu22/Astra/Autoaim_workv3/build-final
```

### Full clean visual build

```text
[  0%] Building C object CMakeFiles/gimbal_v3_wire.dir/shared/gimbal_protocol/gimbal_v3_wire.c.o
[  1%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/serial.cc.o
[  2%] Linking C static library libgimbal_v3_wire.a
[  2%] Built target gimbal_v3_wire
[  3%] Building CXX object tools/CMakeFiles/sf2_tools.dir/math_tools.cpp.o
[  4%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/unix.cc.o
/home/ubuntu22/Astra/Autoaim_workv3/third_party/serial/src/impl/unix.cc: In member function ‘void serial::Serial::SerialImpl::reconfigurePort()’:
/home/ubuntu22/Astra/Autoaim_workv3/third_party/serial/src/impl/unix.cc:527:28: warning: arithmetic between floating-point type ‘double’ and enumeration type ‘serial::stopbits_t’ is deprecated [-Wdeprecated-enum-float-conversion]
  527 |     byte_time_ns_ += ((1.5 - stopbits_one_point_five) * bit_time_ns);
      |                        ~~~~^~~~~~~~~~~~~~~~~~~~~~~~~
[  5%] Building CXX object third_party/serial/CMakeFiles/serial.dir/src/impl/list_ports/list_ports_linux.cc.o
[  5%] Linking CXX static library libserial.a
[  5%] Built target serial
[  6%] Building CXX object tools/CMakeFiles/v3_ec_simulator.dir/v3_ec_simulator.cpp.o
[  7%] Building CXX object tools/CMakeFiles/sf2_tools.dir/trajectory.cpp.o
[  8%] Building CXX object tools/CMakeFiles/sf2_tools.dir/extended_kalman_filter.cpp.o
[  9%] Building C object tools/CMakeFiles/v3_ec_simulator.dir/__/firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c.o
[ 10%] Building C object tools/CMakeFiles/v3_ec_simulator.dir/__/firmware/gimbal_ec_v3/App/Src/V3AimWorld.c.o
[ 11%] Building C object tools/CMakeFiles/v3_ec_simulator.dir/__/firmware/gimbal_ec_v3/App/Src/V3AimControl.c.o
[ 12%] Linking CXX executable ../v3_ec_simulator
[ 12%] Built target v3_ec_simulator
[ 13%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/armor_packet.cpp.o
[ 14%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/ec_uart_protocol.cpp.o
[ 15%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/ec_uart_stream_parser.cpp.o
[ 15%] Building CXX object protocol/CMakeFiles/sf2_protocol.dir/gimbal_v3.cpp.o
[ 16%] Linking CXX static library libsf2_protocol.a
[ 16%] Built target sf2_protocol
[ 17%] Building CXX object vision/CMakeFiles/sf2_vision.dir/yolo_detector.cpp.o
[ 18%] Building CXX object vision/CMakeFiles/sf2_vision.dir/tensorrt_runner.cpp.o
In file included from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimeCommon.h:34,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:22,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:27,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:22,
                 from /home/ubuntu22/Astra/Autoaim_workv3/vision/tensorrt_runner.cpp:12:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: In member function ‘virtual int32_t nvinfer1::IPluginV2Ext::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:639:75: warning: ‘nvinfer1::PluginVersion::kV2_EXT’ is deprecated [-Wdeprecated-declarations]
  639 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_EXT) << 24U)
      |                                                                           ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:99:5: note: declared here
   99 |     kV2_EXT TRT_DEPRECATED_ENUM = 1,
      |     ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:639:75: warning: ‘nvinfer1::PluginVersion::kV2_EXT’ is deprecated [-Wdeprecated-declarations]
  639 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_EXT) << 24U)
      |                                                                           ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:99:5: note: declared here
   99 |     kV2_EXT TRT_DEPRECATED_ENUM = 1,
      |     ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: In member function ‘virtual int32_t nvinfer1::IPluginV2IOExt::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:758:75: warning: ‘nvinfer1::PluginVersion::kV2_IOEXT’ is deprecated [-Wdeprecated-declarations]
  758 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_IOEXT) << 24U)
      |                                                                           ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:101:5: note: declared here
  101 |     kV2_IOEXT TRT_DEPRECATED_ENUM = 2,
      |     ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:758:75: warning: ‘nvinfer1::PluginVersion::kV2_IOEXT’ is deprecated [-Wdeprecated-declarations]
  758 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_IOEXT) << 24U)
      |                                                                           ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:101:5: note: declared here
  101 |     kV2_IOEXT TRT_DEPRECATED_ENUM = 2,
      |     ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:840:104: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  840 |     virtual IPluginV2* createPlugin(AsciiChar const* name, PluginFieldCollection const* fc) noexcept = 0;
      |                                                                                                        ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:858:11: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  858 |         = 0;
      |           ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:921:31: warning: ‘IPluginCreator’ is deprecated [-Wdeprecated-declarations]
  921 | using IPluginCreator = v_1_0::IPluginCreator;
      |                               ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:784:22: note: declared here
  784 | class TRT_DEPRECATED IPluginCreator : public IPluginCreatorInterface
      |                      ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:921:45: warning: ‘IPluginCreator’ is deprecated [-Wdeprecated-declarations]
  921 | using IPluginCreator = v_1_0::IPluginCreator;
      |                                             ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:784:22: note: declared here
  784 | class TRT_DEPRECATED IPluginCreator : public IPluginCreatorInterface
      |                      ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:666:47: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  666 |     virtual IPluginV2& getPlugin() noexcept = 0;
      |                                               ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1176:113: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
 1176 |     virtual IPluginV2Layer* addPluginV2(ITensor* const* inputs, int32_t nbInputs, IPluginV2& plugin) noexcept = 0;
      |                                                                                                                 ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual int32_t nvinfer1::IPluginV2DynamicExt::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:553:53: warning: ‘nvinfer1::PluginVersion::kV2_DYNAMICEXT’ is deprecated [-Wdeprecated-declarations]
  553 |         return (static_cast<int32_t>(PluginVersion::kV2_DYNAMICEXT) << 24 | (NV_TENSORRT_VERSION & 0xFFFFFF));
      |                                                     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:103:5: note: declared here
  103 |     kV2_DYNAMICEXT TRT_DEPRECATED_ENUM = 3,
      |     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:553:53: warning: ‘nvinfer1::PluginVersion::kV2_DYNAMICEXT’ is deprecated [-Wdeprecated-declarations]
  553 |         return (static_cast<int32_t>(PluginVersion::kV2_DYNAMICEXT) << 24 | (NV_TENSORRT_VERSION & 0xFFFFFF));
      |                                                     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:103:5: note: declared here
  103 |     kV2_DYNAMICEXT TRT_DEPRECATED_ENUM = 3,
      |     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:689:30: warning: ‘IStreamReader’ is deprecated [-Wdeprecated-declarations]
  689 | using IStreamReader = v_1_0::IStreamReader;
      |                              ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:607:22: note: declared here
  607 | class TRT_DEPRECATED IStreamReader : public IVersionedInterface
      |                      ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:689:43: warning: ‘IStreamReader’ is deprecated [-Wdeprecated-declarations]
  689 | using IStreamReader = v_1_0::IStreamReader;
      |                                           ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:607:22: note: declared here
  607 | class TRT_DEPRECATED IStreamReader : public IVersionedInterface
      |                      ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual void* nvinfer1::v_1_0::IGpuAllocator::allocateAsync(uint64_t, uint64_t, nvinfer1::AllocatorFlags, cudaStream_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1777:24: warning: ‘virtual void* nvinfer1::v_1_0::IGpuAllocator::allocate(uint64_t, uint64_t, nvinfer1::AllocatorFlags)’ is deprecated [-Wdeprecated-declarations]
 1777 |         return allocate(size, alignment, flags);
      |                ~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1678:34: note: declared here
 1678 |     TRT_DEPRECATED virtual void* allocate(
      |                                  ^~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual bool nvinfer1::v_1_0::IGpuAllocator::deallocateAsync(void*, cudaStream_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1809:26: warning: ‘virtual bool nvinfer1::v_1_0::IGpuAllocator::deallocate(void*)’ is deprecated [-Wdeprecated-declarations]
 1809 |         return deallocate(memory);
      |                ~~~~~~~~~~^~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1744:33: note: declared here
 1744 |     TRT_DEPRECATED virtual bool deallocate(void* const memory) noexcept = 0;
      |                                 ^~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual void* nvinfer1::v_1_0::IOutputAllocator::reallocateOutputAsync(const char*, void*, uint64_t, uint64_t, cudaStream_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:3881:32: warning: ‘virtual void* nvinfer1::v_1_0::IOutputAllocator::reallocateOutput(const char*, void*, uint64_t, uint64_t)’ is deprecated [-Wdeprecated-declarations]
 3881 |         return reallocateOutput(tensorName, currentMemory, size, alignment);
      |                ~~~~~~~~~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:3849:34: note: declared here
 3849 |     TRT_DEPRECATED virtual void* reallocateOutput(
      |                                  ^~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:2550:28: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
 2550 |     IPluginV2& getPlugin() noexcept
      |                            ^~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘void nvinfer1::IDynamicQuantizeLayer::setAxis(int32_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5749:23: warning: ‘virtual void nvinfer1::apiv::VDynamicQuantizeLayer::setAxis(int32_t)’ is deprecated [-Wdeprecated-declarations]
 5749 |         mImpl->setAxis(axis);
      |         ~~~~~~~~~~~~~~^~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1000:33: note: declared here
 1000 |     TRT_DEPRECATED virtual void setAxis(int32_t axis) noexcept = 0;
      |                                 ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘int32_t nvinfer1::IDynamicQuantizeLayer::getAxis() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5759:30: warning: ‘virtual int32_t nvinfer1::apiv::VDynamicQuantizeLayer::getAxis() const’ is deprecated [-Wdeprecated-declarations]
 5759 |         return mImpl->getAxis();
      |                ~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:999:36: note: declared here
  999 |     TRT_DEPRECATED virtual int32_t getAxis() const noexcept = 0;
      |                                    ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘void nvinfer1::IDynamicQuantizeLayer::setBlockSize(int32_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5772:28: warning: ‘virtual void nvinfer1::apiv::VDynamicQuantizeLayer::setBlockSize(int32_t)’ is deprecated [-Wdeprecated-declarations]
 5772 |         mImpl->setBlockSize(size);
      |         ~~~~~~~~~~~~~~~~~~~^~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1002:33: note: declared here
 1002 |     TRT_DEPRECATED virtual void setBlockSize(int32_t axis) noexcept = 0;
      |                                 ^~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘int32_t nvinfer1::IDynamicQuantizeLayer::getBlockSize() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5782:35: warning: ‘virtual int32_t nvinfer1::apiv::VDynamicQuantizeLayer::getBlockSize() const’ is deprecated [-Wdeprecated-declarations]
 5782 |         return mImpl->getBlockSize();
      |                ~~~~~~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1001:36: note: declared here
 1001 |     TRT_DEPRECATED virtual int32_t getBlockSize() const noexcept = 0;
      |                                    ^~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘bool nvinfer1::IAttention::setCausal(bool)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:7028:32: warning: ‘virtual bool nvinfer1::apiv::VAttention::setCausal(bool)’ is deprecated [-Wdeprecated-declarations]
 7028 |         return mImpl->setCausal(isCausal);
      |                ~~~~~~~~~~~~~~~~^~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:917:33: note: declared here
  917 |     TRT_DEPRECATED virtual bool setCausal(bool isCausal) noexcept = 0;
      |                                 ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘bool nvinfer1::IAttention::getCausal() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:7042:32: warning: ‘virtual bool nvinfer1::apiv::VAttention::getCausal() const’ is deprecated [-Wdeprecated-declarations]
 7042 |         return mImpl->getCausal();
      |                ~~~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:918:33: note: declared here
  918 |     TRT_DEPRECATED virtual bool getCausal() const noexcept = 0;
      |                                 ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘nvinfer1::IAttention* nvinfer1::INetworkDefinition::addAttention(nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::AttentionNormalizationOp, bool)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:9635:35: warning: ‘virtual nvinfer1::IAttention* nvinfer1::apiv::VNetworkDefinition::addAttention(nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::AttentionNormalizationOp, bool)’ is deprecated [-Wdeprecated-declarations]
 9635 |         return mImpl->addAttention(query, key, value, normOp, causal);
      |                ~~~~~~~~~~~~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1241:40: note: declared here
 1241 |     TRT_DEPRECATED virtual IAttention* addAttention(
      |                                        ^~~~~~~~~~~~
[ 19%] Linking CXX static library libsf2_tools.a
[ 19%] Linking CXX static library libsf2_vision.a
[ 19%] Built target sf2_vision
[ 20%] Building CXX object src/CMakeFiles/sf2_trt_probe.dir/trt_probe.cpp.o
[ 20%] Built target sf2_tools
[ 21%] Building CXX object tests/CMakeFiles/test_sanity.dir/test_sanity.cpp.o
In file included from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimeCommon.h:34,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:22,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:27,
                 from /home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:22,
                 from /home/ubuntu22/Astra/Autoaim_workv3/src/trt_probe.cpp:10:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: In member function ‘virtual int32_t nvinfer1::IPluginV2Ext::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:639:75: warning: ‘nvinfer1::PluginVersion::kV2_EXT’ is deprecated [-Wdeprecated-declarations]
  639 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_EXT) << 24U)
      |                                                                           ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:99:5: note: declared here
   99 |     kV2_EXT TRT_DEPRECATED_ENUM = 1,
      |     ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:639:75: warning: ‘nvinfer1::PluginVersion::kV2_EXT’ is deprecated [-Wdeprecated-declarations]
  639 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_EXT) << 24U)
      |                                                                           ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:99:5: note: declared here
   99 |     kV2_EXT TRT_DEPRECATED_ENUM = 1,
      |     ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: In member function ‘virtual int32_t nvinfer1::IPluginV2IOExt::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:758:75: warning: ‘nvinfer1::PluginVersion::kV2_IOEXT’ is deprecated [-Wdeprecated-declarations]
  758 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_IOEXT) << 24U)
      |                                                                           ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:101:5: note: declared here
  101 |     kV2_IOEXT TRT_DEPRECATED_ENUM = 2,
      |     ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:758:75: warning: ‘nvinfer1::PluginVersion::kV2_IOEXT’ is deprecated [-Wdeprecated-declarations]
  758 |         return static_cast<int32_t>((static_cast<uint32_t>(PluginVersion::kV2_IOEXT) << 24U)
      |                                                                           ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:101:5: note: declared here
  101 |     kV2_IOEXT TRT_DEPRECATED_ENUM = 2,
      |     ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:840:104: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  840 |     virtual IPluginV2* createPlugin(AsciiChar const* name, PluginFieldCollection const* fc) noexcept = 0;
      |                                                                                                        ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:858:11: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  858 |         = 0;
      |           ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:921:31: warning: ‘IPluginCreator’ is deprecated [-Wdeprecated-declarations]
  921 | using IPluginCreator = v_1_0::IPluginCreator;
      |                               ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:784:22: note: declared here
  784 | class TRT_DEPRECATED IPluginCreator : public IPluginCreatorInterface
      |                      ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:921:45: warning: ‘IPluginCreator’ is deprecated [-Wdeprecated-declarations]
  921 | using IPluginCreator = v_1_0::IPluginCreator;
      |                                             ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:784:22: note: declared here
  784 | class TRT_DEPRECATED IPluginCreator : public IPluginCreatorInterface
      |                      ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:666:47: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
  666 |     virtual IPluginV2& getPlugin() noexcept = 0;
      |                                               ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1176:113: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
 1176 |     virtual IPluginV2Layer* addPluginV2(ITensor* const* inputs, int32_t nbInputs, IPluginV2& plugin) noexcept = 0;
      |                                                                                                                 ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual int32_t nvinfer1::IPluginV2DynamicExt::getTensorRTVersion() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:553:53: warning: ‘nvinfer1::PluginVersion::kV2_DYNAMICEXT’ is deprecated [-Wdeprecated-declarations]
  553 |         return (static_cast<int32_t>(PluginVersion::kV2_DYNAMICEXT) << 24 | (NV_TENSORRT_VERSION & 0xFFFFFF));
      |                                                     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:103:5: note: declared here
  103 |     kV2_DYNAMICEXT TRT_DEPRECATED_ENUM = 3,
      |     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:553:53: warning: ‘nvinfer1::PluginVersion::kV2_DYNAMICEXT’ is deprecated [-Wdeprecated-declarations]
  553 |         return (static_cast<int32_t>(PluginVersion::kV2_DYNAMICEXT) << 24 | (NV_TENSORRT_VERSION & 0xFFFFFF));
      |                                                     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:103:5: note: declared here
  103 |     kV2_DYNAMICEXT TRT_DEPRECATED_ENUM = 3,
      |     ^~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:689:30: warning: ‘IStreamReader’ is deprecated [-Wdeprecated-declarations]
  689 | using IStreamReader = v_1_0::IStreamReader;
      |                              ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:607:22: note: declared here
  607 | class TRT_DEPRECATED IStreamReader : public IVersionedInterface
      |                      ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:689:43: warning: ‘IStreamReader’ is deprecated [-Wdeprecated-declarations]
  689 | using IStreamReader = v_1_0::IStreamReader;
      |                                           ^
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:607:22: note: declared here
  607 | class TRT_DEPRECATED IStreamReader : public IVersionedInterface
      |                      ^~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual void* nvinfer1::v_1_0::IGpuAllocator::allocateAsync(uint64_t, uint64_t, nvinfer1::AllocatorFlags, cudaStream_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1777:24: warning: ‘virtual void* nvinfer1::v_1_0::IGpuAllocator::allocate(uint64_t, uint64_t, nvinfer1::AllocatorFlags)’ is deprecated [-Wdeprecated-declarations]
 1777 |         return allocate(size, alignment, flags);
      |                ~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1678:34: note: declared here
 1678 |     TRT_DEPRECATED virtual void* allocate(
      |                                  ^~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual bool nvinfer1::v_1_0::IGpuAllocator::deallocateAsync(void*, cudaStream_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1809:26: warning: ‘virtual bool nvinfer1::v_1_0::IGpuAllocator::deallocate(void*)’ is deprecated [-Wdeprecated-declarations]
 1809 |         return deallocate(memory);
      |                ~~~~~~~~~~^~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:1744:33: note: declared here
 1744 |     TRT_DEPRECATED virtual bool deallocate(void* const memory) noexcept = 0;
      |                                 ^~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h: In member function ‘virtual void* nvinfer1::v_1_0::IOutputAllocator::reallocateOutputAsync(const char*, void*, uint64_t, uint64_t, cudaStream_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:3881:32: warning: ‘virtual void* nvinfer1::v_1_0::IOutputAllocator::reallocateOutput(const char*, void*, uint64_t, uint64_t)’ is deprecated [-Wdeprecated-declarations]
 3881 |         return reallocateOutput(tensorName, currentMemory, size, alignment);
      |                ~~~~~~~~~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntime.h:3849:34: note: declared here
 3849 |     TRT_DEPRECATED virtual void* reallocateOutput(
      |                                  ^~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: At global scope:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:2550:28: warning: ‘IPluginV2’ is deprecated [-Wdeprecated-declarations]
 2550 |     IPluginV2& getPlugin() noexcept
      |                            ^~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferRuntimePlugin.h:138:22: note: declared here
  138 | class TRT_DEPRECATED IPluginV2
      |                      ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘void nvinfer1::IDynamicQuantizeLayer::setAxis(int32_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5749:23: warning: ‘virtual void nvinfer1::apiv::VDynamicQuantizeLayer::setAxis(int32_t)’ is deprecated [-Wdeprecated-declarations]
 5749 |         mImpl->setAxis(axis);
      |         ~~~~~~~~~~~~~~^~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1000:33: note: declared here
 1000 |     TRT_DEPRECATED virtual void setAxis(int32_t axis) noexcept = 0;
      |                                 ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘int32_t nvinfer1::IDynamicQuantizeLayer::getAxis() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5759:30: warning: ‘virtual int32_t nvinfer1::apiv::VDynamicQuantizeLayer::getAxis() const’ is deprecated [-Wdeprecated-declarations]
 5759 |         return mImpl->getAxis();
      |                ~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:999:36: note: declared here
  999 |     TRT_DEPRECATED virtual int32_t getAxis() const noexcept = 0;
      |                                    ^~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘void nvinfer1::IDynamicQuantizeLayer::setBlockSize(int32_t)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5772:28: warning: ‘virtual void nvinfer1::apiv::VDynamicQuantizeLayer::setBlockSize(int32_t)’ is deprecated [-Wdeprecated-declarations]
 5772 |         mImpl->setBlockSize(size);
      |         ~~~~~~~~~~~~~~~~~~~^~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1002:33: note: declared here
 1002 |     TRT_DEPRECATED virtual void setBlockSize(int32_t axis) noexcept = 0;
      |                                 ^~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘int32_t nvinfer1::IDynamicQuantizeLayer::getBlockSize() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:5782:35: warning: ‘virtual int32_t nvinfer1::apiv::VDynamicQuantizeLayer::getBlockSize() const’ is deprecated [-Wdeprecated-declarations]
 5782 |         return mImpl->getBlockSize();
      |                ~~~~~~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1001:36: note: declared here
 1001 |     TRT_DEPRECATED virtual int32_t getBlockSize() const noexcept = 0;
      |                                    ^~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘bool nvinfer1::IAttention::setCausal(bool)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:7028:32: warning: ‘virtual bool nvinfer1::apiv::VAttention::setCausal(bool)’ is deprecated [-Wdeprecated-declarations]
 7028 |         return mImpl->setCausal(isCausal);
      |                ~~~~~~~~~~~~~~~~^~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:917:33: note: declared here
  917 |     TRT_DEPRECATED virtual bool setCausal(bool isCausal) noexcept = 0;
      |                                 ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘bool nvinfer1::IAttention::getCausal() const’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:7042:32: warning: ‘virtual bool nvinfer1::apiv::VAttention::getCausal() const’ is deprecated [-Wdeprecated-declarations]
 7042 |         return mImpl->getCausal();
      |                ~~~~~~~~~~~~~~~~^~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:918:33: note: declared here
  918 |     TRT_DEPRECATED virtual bool getCausal() const noexcept = 0;
      |                                 ^~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h: In member function ‘nvinfer1::IAttention* nvinfer1::INetworkDefinition::addAttention(nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::AttentionNormalizationOp, bool)’:
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInfer.h:9635:35: warning: ‘virtual nvinfer1::IAttention* nvinfer1::apiv::VNetworkDefinition::addAttention(nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::ITensor&, nvinfer1::AttentionNormalizationOp, bool)’ is deprecated [-Wdeprecated-declarations]
 9635 |         return mImpl->addAttention(query, key, value, normOp, causal);
      |                ~~~~~~~~~~~~~~~~~~~^~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~~
/home/ubuntu22/Astra/Autoaim_workv3/.local_tensorrt/include/NvInferImpl.h:1241:40: note: declared here
 1241 |     TRT_DEPRECATED virtual IAttention* addAttention(
      |                                        ^~~~~~~~~~~~
[ 22%] Linking CXX executable ../sf2_trt_probe
[ 22%] Built target sf2_trt_probe
[ 23%] Building CXX object tests/CMakeFiles/test_ekf_nis.dir/test_ekf_nis.cpp.o
[ 24%] Linking CXX executable test_sanity
[ 24%] Built target test_sanity
[ 24%] Building CXX object tests/CMakeFiles/test_trajectory.dir/test_trajectory.cpp.o
[ 25%] Linking CXX executable test_trajectory
[ 25%] Built target test_trajectory
[ 26%] Building CXX object tests/CMakeFiles/test_uart_protocol.dir/test_uart_protocol.cpp.o
[ 27%] Linking CXX executable test_uart_protocol
[ 27%] Built target test_uart_protocol
[ 28%] Building CXX object tests/CMakeFiles/test_uart_stream_parser.dir/test_uart_stream_parser.cpp.o
[ 29%] Linking CXX executable test_ekf_nis
[ 29%] Built target test_ekf_nis
[ 30%] Building CXX object tests/CMakeFiles/test_gimbal_v3_wire.dir/test_gimbal_v3_wire.cpp.o
[ 30%] Linking CXX executable test_uart_stream_parser
[ 30%] Built target test_uart_stream_parser
[ 30%] Building CXX object tests/CMakeFiles/test_gimbal_v3_stream_parser.dir/test_gimbal_v3_stream_parser.cpp.o
[ 31%] Linking CXX executable test_gimbal_v3_wire
[ 31%] Built target test_gimbal_v3_wire
[ 32%] Building CXX object tests/CMakeFiles/test_gimbal_v3_cpp.dir/test_gimbal_v3_cpp.cpp.o
[ 33%] Linking CXX executable test_gimbal_v3_stream_parser
[ 33%] Built target test_gimbal_v3_stream_parser
[ 34%] Building CXX object tests/CMakeFiles/test_v3_end_to_end_pty.dir/test_v3_end_to_end_pty.cpp.o
[ 35%] Linking CXX executable test_gimbal_v3_cpp
[ 35%] Built target test_gimbal_v3_cpp
[ 36%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/armor.cpp.o
[ 37%] Linking CXX executable test_v3_end_to_end_pty
[ 37%] Built target test_v3_end_to_end_pty
[ 38%] Building CXX object io/CMakeFiles/sf2_io.dir/clock_sync_estimator.cpp.o
[ 39%] Building CXX object io/CMakeFiles/sf2_io.dir/daheng_camera.cpp.o
[ 40%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/solver.cpp.o
[ 41%] Building CXX object io/CMakeFiles/sf2_io.dir/gimbal_v3_link.cpp.o
[ 42%] Building CXX object io/CMakeFiles/sf2_io.dir/uart_link.cpp.o
[ 43%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/target.cpp.o
[ 44%] Linking CXX static library libsf2_io.a
[ 44%] Built target sf2_io
[ 45%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/tracker.cpp.o
[ 46%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/aimer.cpp.o
[ 46%] Building CXX object tasks/auto_aim/CMakeFiles/sf2_auto_aim.dir/outpost_direction_estimator.cpp.o
[ 47%] Building CXX object src/CMakeFiles/sf2_ec_probe.dir/ec_probe.cpp.o
[ 47%] Linking CXX executable ../sf2_ec_probe
[ 47%] Built target sf2_ec_probe
[ 48%] Building CXX object src/CMakeFiles/sf2_calib_capture.dir/calib_capture.cpp.o
[ 49%] Linking CXX static library libsf2_auto_aim.a
[ 49%] Built target sf2_auto_aim
[ 50%] Building CXX object tests/CMakeFiles/test_clock_sync_estimator.dir/test_clock_sync_estimator.cpp.o
[ 51%] Linking CXX executable ../sf2_calib_capture
[ 51%] Linking CXX executable test_clock_sync_estimator
[ 51%] Built target test_clock_sync_estimator
[ 52%] Building CXX object tests/CMakeFiles/test_gimbal_v3_link_pty.dir/test_gimbal_v3_link_pty.cpp.o
[ 52%] Built target sf2_calib_capture
[ 52%] Building CXX object tests/CMakeFiles/test_uart_link_pty.dir/test_uart_link_pty.cpp.o
[ 53%] Linking CXX executable test_gimbal_v3_link_pty
[ 53%] Built target test_gimbal_v3_link_pty
[ 53%] Building CXX object tests/CMakeFiles/test_gimbal_frame_ekf.dir/test_gimbal_frame_ekf.cpp.o
[ 54%] Linking CXX executable test_uart_link_pty
[ 54%] Built target test_uart_link_pty
[ 55%] Building CXX object tests/CMakeFiles/test_aim_world_ekf.dir/test_aim_world_ekf.cpp.o
[ 56%] Linking CXX executable test_aim_world_ekf
[ 56%] Built target test_aim_world_ekf
[ 56%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/absolute_aim_reference.cpp.o
[ 57%] Linking CXX executable test_gimbal_frame_ekf
[ 57%] Built target test_gimbal_frame_ekf
[ 58%] Building CXX object tests/CMakeFiles/test_outpost_direction.dir/test_outpost_direction.cpp.o
[ 59%] Linking CXX executable test_outpost_direction
[ 59%] Built target test_outpost_direction
[ 60%] Building CXX object tests/CMakeFiles/test_outpost_target.dir/test_outpost_target.cpp.o
[ 61%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/auto_aim_bridge.cpp.o
[ 62%] Linking CXX executable test_outpost_target
[ 62%] Built target test_outpost_target
[ 63%] Building CXX object tests/CMakeFiles/test_outpost_tracker_lock.dir/test_outpost_tracker_lock.cpp.o
[ 64%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/bridge_config.cpp.o
[ 65%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/detection_adapter.cpp.o
[ 65%] Linking CXX executable test_outpost_tracker_lock
[ 65%] Built target test_outpost_tracker_lock
[ 66%] Building CXX object tests/CMakeFiles/test_armor_association.dir/test_armor_association.cpp.o
[ 67%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/fire_controller.cpp.o
[ 67%] Building CXX object tracking/CMakeFiles/sf2_tracking.dir/polygon_utils.cpp.o
[ 67%] Linking CXX executable test_armor_association
[ 67%] Built target test_armor_association
[ 68%] Building CXX object tests/CMakeFiles/test_sequential_update.dir/test_sequential_update.cpp.o
[ 69%] Linking CXX static library libsf2_tracking.a
[ 69%] Built target sf2_tracking
[ 70%] Building CXX object app/CMakeFiles/sf2_app.dir/yaw_continuity.cpp.o
[ 71%] Building CXX object app/CMakeFiles/sf2_app.dir/runtime.cpp.o
[ 72%] Linking CXX executable test_sequential_update
[ 72%] Built target test_sequential_update
[ 73%] Building CXX object tests/CMakeFiles/test_outpost_config.dir/test_outpost_config.cpp.o
[ 74%] Building CXX object app/CMakeFiles/sf2_app.dir/v3_command_publisher.cpp.o
[ 74%] Linking CXX executable test_outpost_config
[ 74%] Built target test_outpost_config
[ 75%] Building CXX object tests/CMakeFiles/test_ballistic_config.dir/test_ballistic_config.cpp.o
[ 76%] Building CXX object app/CMakeFiles/sf2_app.dir/uart_command_policy.cpp.o
[ 77%] Building CXX object app/CMakeFiles/sf2_app.dir/uart_diagnostics.cpp.o
[ 78%] Linking CXX executable test_ballistic_config
[ 78%] Built target test_ballistic_config
[ 79%] Building CXX object tests/CMakeFiles/test_bridge_pose_lifecycle.dir/test_bridge_pose_lifecycle.cpp.o
[ 79%] Building CXX object app/CMakeFiles/sf2_app.dir/frame_trace.cpp.o
[ 80%] Linking CXX executable test_bridge_pose_lifecycle
[ 81%] Building CXX object app/CMakeFiles/sf2_app.dir/session_recorder.cpp.o
[ 81%] Built target test_bridge_pose_lifecycle
[ 81%] Building CXX object tests/CMakeFiles/test_aim_pixel_center.dir/test_aim_pixel_center.cpp.o
[ 82%] Building CXX object app/CMakeFiles/sf2_app.dir/display.cpp.o
[ 83%] Linking CXX executable test_aim_pixel_center
[ 83%] Built target test_aim_pixel_center
[ 84%] Building CXX object tests/CMakeFiles/test_absolute_aim_reference.dir/test_absolute_aim_reference.cpp.o
[ 85%] Building CXX object app/CMakeFiles/sf2_app.dir/latency_plot.cpp.o
[ 86%] Building CXX object app/CMakeFiles/sf2_app.dir/profiler.cpp.o
[ 86%] Linking CXX static library libsf2_app.a
[ 86%] Built target sf2_app
[ 87%] Building CXX object tests/CMakeFiles/test_absolute_aim_trajectory.dir/test_absolute_aim_trajectory.cpp.o
[ 88%] Linking CXX executable test_absolute_aim_reference
[ 88%] Built target test_absolute_aim_reference
[ 89%] Building CXX object tests/CMakeFiles/test_fire_controller.dir/test_fire_controller.cpp.o
[ 90%] Building C object tests/CMakeFiles/test_absolute_aim_trajectory.dir/__/firmware/gimbal_ec_v3/App/Src/V3AimControl.c.o
[ 91%] Linking CXX executable test_absolute_aim_trajectory
[ 91%] Built target test_absolute_aim_trajectory
[ 92%] Building CXX object tests/CMakeFiles/test_v3_config.dir/test_v3_config.cpp.o
[ 93%] Linking CXX executable test_v3_config
[ 93%] Built target test_v3_config
[ 94%] Building CXX object tests/CMakeFiles/test_v3_runtime_policy.dir/test_v3_runtime_policy.cpp.o
[ 95%] Linking CXX executable test_fire_controller
[ 95%] Built target test_fire_controller
[ 95%] Building CXX object src/CMakeFiles/sf2_main.dir/main.cpp.o
[ 96%] Linking CXX executable ../sf2_main
[ 96%] Built target sf2_main
[ 97%] Building CXX object tests/CMakeFiles/test_uart_command_policy.dir/test_uart_command_policy.cpp.o
[ 98%] Linking CXX executable test_uart_command_policy
[ 98%] Built target test_uart_command_policy
[ 99%] Building CXX object tests/CMakeFiles/test_uart_diagnostics.dir/test_uart_diagnostics.cpp.o
[ 99%] Linking CXX executable test_v3_runtime_policy
[ 99%] Built target test_v3_runtime_policy
[100%] Linking CXX executable test_uart_diagnostics
[100%] Built target test_uart_diagnostics
```

### Full visual CTest

```text
Internal ctest changing into directory: /home/ubuntu22/Astra/Autoaim_workv3/build-final
Test project /home/ubuntu22/Astra/Autoaim_workv3/build-final
      Start  1: test_sanity
 1/30 Test  #1: test_sanity ......................   Passed    0.00 sec
      Start  2: test_outpost_direction
 2/30 Test  #2: test_outpost_direction ...........   Passed    0.00 sec
      Start  3: test_outpost_config
 3/30 Test  #3: test_outpost_config ..............   Passed    0.01 sec
      Start  4: test_outpost_target
 4/30 Test  #4: test_outpost_target ..............   Passed    0.04 sec
      Start  5: test_outpost_tracker_lock
 5/30 Test  #5: test_outpost_tracker_lock ........   Passed    0.01 sec
      Start  6: test_ekf_nis
 6/30 Test  #6: test_ekf_nis .....................   Passed    0.21 sec
      Start  7: test_trajectory
 7/30 Test  #7: test_trajectory ..................   Passed    0.37 sec
      Start  8: test_ballistic_config
 8/30 Test  #8: test_ballistic_config ............   Passed    0.01 sec
      Start  9: test_armor_association
 9/30 Test  #9: test_armor_association ...........   Passed    0.50 sec
      Start 10: test_sequential_update
10/30 Test #10: test_sequential_update ...........   Passed    0.57 sec
      Start 11: test_uart_protocol
11/30 Test #11: test_uart_protocol ...............   Passed    0.00 sec
      Start 12: test_uart_stream_parser
12/30 Test #12: test_uart_stream_parser ..........   Passed    0.00 sec
      Start 13: test_gimbal_v3_wire
13/30 Test #13: test_gimbal_v3_wire ..............   Passed    0.00 sec
      Start 14: test_gimbal_v3_stream_parser
14/30 Test #14: test_gimbal_v3_stream_parser .....   Passed    0.00 sec
      Start 15: test_gimbal_v3_cpp
15/30 Test #15: test_gimbal_v3_cpp ...............   Passed    0.00 sec
      Start 16: test_clock_sync_estimator
16/30 Test #16: test_clock_sync_estimator ........   Passed    0.00 sec
      Start 17: test_gimbal_v3_link_pty
17/30 Test #17: test_gimbal_v3_link_pty ..........   Passed    4.49 sec
      Start 18: test_uart_link_pty
18/30 Test #18: test_uart_link_pty ...............   Passed    2.60 sec
      Start 19: test_uart_command_policy
19/30 Test #19: test_uart_command_policy .........   Passed    0.00 sec
      Start 20: test_uart_diagnostics
20/30 Test #20: test_uart_diagnostics ............   Passed    0.00 sec
      Start 21: test_gimbal_frame_ekf
21/30 Test #21: test_gimbal_frame_ekf ............   Passed    0.01 sec
      Start 22: test_aim_world_ekf
22/30 Test #22: test_aim_world_ekf ...............   Passed    0.00 sec
      Start 23: test_bridge_pose_lifecycle
23/30 Test #23: test_bridge_pose_lifecycle .......   Passed    0.02 sec
      Start 24: test_aim_pixel_center
24/30 Test #24: test_aim_pixel_center ............   Passed    0.19 sec
      Start 25: test_absolute_aim_reference
25/30 Test #25: test_absolute_aim_reference ......   Passed    0.03 sec
      Start 26: test_absolute_aim_trajectory
26/30 Test #26: test_absolute_aim_trajectory .....   Passed    0.00 sec
      Start 27: test_fire_controller
27/30 Test #27: test_fire_controller .............   Passed    0.00 sec
      Start 28: test_v3_config
28/30 Test #28: test_v3_config ...................   Passed    0.01 sec
      Start 29: test_v3_runtime_policy
29/30 Test #29: test_v3_runtime_policy ...........   Passed    7.86 sec
      Start 30: test_v3_end_to_end_pty
30/30 Test #30: test_v3_end_to_end_pty ...........   Passed   12.47 sec

100% tests passed, 0 tests failed out of 30

Total Test time (real) =  29.43 sec
```

### Firmware host configure

```text
-- The C compiler identification is GNU 12.3.0
-- The CXX compiler identification is GNU 12.3.0
-- Detecting C compiler ABI info
-- Detecting C compiler ABI info - done
-- Check for working C compiler: /usr/bin/cc - skipped
-- Detecting C compile features
-- Detecting C compile features - done
-- Detecting CXX compiler ABI info
-- Detecting CXX compiler ABI info - done
-- Check for working CXX compiler: /usr/bin/c++ - skipped
-- Detecting CXX compile features
-- Detecting CXX compile features - done
-- Found GTest: /home/ubuntu22/miniconda3/lib/cmake/GTest/GTestConfig.cmake (found version "1.11.0")
-- Configuring done
-- Generating done
-- Build files have been written to: /home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/tests/host/build-final
```

### Firmware host build

```text
[  5%] Building CXX object CMakeFiles/test_v3_aim_world.dir/test_v3_aim_world.cpp.o
[ 11%] Building C object CMakeFiles/v3_protocol_host.dir/home/ubuntu22/Astra/Autoaim_workv3/shared/gimbal_protocol/gimbal_v3_wire.c.o
[ 16%] Building C object CMakeFiles/v3_protocol_host.dir/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/App/Src/V3CommandMailbox.c.o
[ 22%] Linking C static library libv3_protocol_host.a
[ 22%] Built target v3_protocol_host
[ 27%] Building CXX object CMakeFiles/test_v3_aim_control.dir/test_v3_aim_control.cpp.o
[ 33%] Building C object CMakeFiles/test_v3_aim_world.dir/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/App/Src/V3AimWorld.c.o
[ 38%] Building C object CMakeFiles/test_v3_aim_world.dir/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/App/Src/V3McuTime.c.o
[ 44%] Linking CXX executable test_v3_aim_world
[ 44%] Built target test_v3_aim_world
[ 50%] Building CXX object CMakeFiles/test_v3_scheduler.dir/test_v3_scheduler.cpp.o
[ 55%] Building C object CMakeFiles/test_v3_aim_control.dir/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/App/Src/V3AimControl.c.o
[ 61%] Linking CXX executable test_v3_aim_control
[ 61%] Built target test_v3_aim_control
[ 66%] Building CXX object CMakeFiles/test_v3_protocol.dir/test_v3_protocol.cpp.o
[ 72%] Linking CXX executable test_v3_protocol
[ 72%] Built target test_v3_protocol
[ 77%] Building C object CMakeFiles/test_v3_scheduler.dir/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/App/Src/V3GimbalOwnership.c.o
[ 83%] Building CXX object CMakeFiles/test_v3_mailbox.dir/test_v3_mailbox.cpp.o
[ 88%] Building C object CMakeFiles/test_v3_scheduler.dir/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/Library/Src/UART_miniPC.c.o
[ 94%] Linking CXX executable test_v3_scheduler
[ 94%] Built target test_v3_scheduler
[100%] Linking CXX executable test_v3_mailbox
[100%] Built target test_v3_mailbox
```

### Firmware host CTest

```text
Internal ctest changing into directory: /home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/tests/host/build-final
Test project /home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3/tests/host/build-final
      Start  1: V3FirmwareProtocol.DecodesApprovedReferenceGoldenVector
 1/64 Test  #1: V3FirmwareProtocol.DecodesApprovedReferenceGoldenVector .....................................   Passed    0.00 sec
      Start  2: V3FirmwareProtocol.DecodesValidatedEnvelopeFromWireBytes
 2/64 Test  #2: V3FirmwareProtocol.DecodesValidatedEnvelopeFromWireBytes ....................................   Passed    0.00 sec
      Start  3: V3CommandMailbox.PublishesValidAndRejectsDuplicateOlderSequenceAndOldEpoch
 3/64 Test  #3: V3CommandMailbox.PublishesValidAndRejectsDuplicateOlderSequenceAndOldEpoch ..................   Passed    0.00 sec
      Start  4: V3CommandMailbox.AcceptsModularSequenceWrapFrom65535ToZero
 4/64 Test  #4: V3CommandMailbox.AcceptsModularSequenceWrapFrom65535ToZero ..................................   Passed    0.00 sec
      Start  5: V3CommandMailbox.RejectsTypeFlagsAndCrcWithoutMutatingAcceptedSnapshot
 5/64 Test  #5: V3CommandMailbox.RejectsTypeFlagsAndCrcWithoutMutatingAcceptedSnapshot ......................   Passed    0.00 sec
      Start  6: V3CommandMailbox.EpochChangeInvalidatesSnapshotAndStartsNewSequence
 6/64 Test  #6: V3CommandMailbox.EpochChangeInvalidatesSnapshotAndStartsNewSequence .........................   Passed    0.00 sec
      Start  7: V3CommandMailbox.RejectsReplayWhoseOnlyNewSequenceIsUntrustedMetadata
 7/64 Test  #7: V3CommandMailbox.RejectsReplayWhoseOnlyNewSequenceIsUntrustedMetadata .......................   Passed    0.00 sec
      Start  8: V3CommandMailbox.UsesOwnedWireSnapshotInsteadOfMutableFrameMetadata
 8/64 Test  #8: V3CommandMailbox.UsesOwnedWireSnapshotInsteadOfMutableFrameMetadata .........................   Passed    0.00 sec
      Start  9: V3CommandMailbox.SettingCurrentEpochPreservesSnapshotAndReplayState
 9/64 Test  #9: V3CommandMailbox.SettingCurrentEpochPreservesSnapshotAndReplayState .........................   Passed    0.00 sec
      Start 10: V3CommandMailbox.RejectsReentrantPublisherContractViolation
10/64 Test #10: V3CommandMailbox.RejectsReentrantPublisherContractViolation .................................   Passed    0.00 sec
      Start 11: v3_aim_world.V3AimWorld.PublishesIdentityAndYawFromGunForwardVector
11/64 Test #11: v3_aim_world.V3AimWorld.PublishesIdentityAndYawFromGunForwardVector .........................   Passed    0.00 sec
      Start 12: v3_aim_world.V3AimWorld.UsesDownPositivePitchFromGunForwardVector
12/64 Test #12: v3_aim_world.V3AimWorld.UsesDownPositivePitchFromGunForwardVector ...........................   Passed    0.00 sec
      Start 13: v3_aim_world.V3AimWorld.RezeroRebasesLocallyAndIncrementsEpoch
13/64 Test #13: v3_aim_world.V3AimWorld.RezeroRebasesLocallyAndIncrementsEpoch ..............................   Passed    0.00 sec
      Start 14: v3_aim_world.V3AimWorld.AppliesSensorFromGimbalMountingBeforeLocalRebase
14/64 Test #14: v3_aim_world.V3AimWorld.AppliesSensorFromGimbalMountingBeforeLocalRebase ....................   Passed    0.00 sec
      Start 15: v3_aim_world.V3AimWorld.ConvertsBodyGyroToZyxYawAndPitchRates
15/64 Test #15: v3_aim_world.V3AimWorld.ConvertsBodyGyroToZyxYawAndPitchRates ...............................   Passed    0.00 sec
      Start 16: v3_aim_world.V3AimWorld.RejectsExactEulerSingularityWithoutReplacingAttitude
16/64 Test #16: v3_aim_world.V3AimWorld.RejectsExactEulerSingularityWithoutReplacingAttitude ................   Passed    0.00 sec
      Start 17: v3_aim_world.V3AimWorld.RejectsNearEulerSingularityWithoutPublishingHugeRate
17/64 Test #17: v3_aim_world.V3AimWorld.RejectsNearEulerSingularityWithoutPublishingHugeRate ................   Passed    0.00 sec
      Start 18: v3_aim_world.V3AimWorld.RotatesSensorGyroThroughMountingCalibration
18/64 Test #18: v3_aim_world.V3AimWorld.RotatesSensorGyroThroughMountingCalibration .........................   Passed    0.00 sec
      Start 19: v3_aim_world.V3AimWorld.NormalizesNearUnitQuaternionAndRejectsBadSamples
19/64 Test #19: v3_aim_world.V3AimWorld.NormalizesNearUnitQuaternionAndRejectsBadSamples ....................   Passed    0.00 sec
      Start 20: v3_aim_world.V3AimWorld.MarksDuplicateOrOlderSampleStaleUntilFreshUpdate
20/64 Test #20: v3_aim_world.V3AimWorld.MarksDuplicateOrOlderSampleStaleUntilFreshUpdate ....................   Passed    0.00 sec
      Start 21: v3_aim_world.V3AimWorld.AcceptsMcuTimestampWrapAsFresh
21/64 Test #21: v3_aim_world.V3AimWorld.AcceptsMcuTimestampWrapAsFresh ......................................   Passed    0.00 sec
      Start 22: v3_aim_world.V3McuTime.ResolvesDistinctSubMillisecondSamplesAndPendingTick
22/64 Test #22: v3_aim_world.V3McuTime.ResolvesDistinctSubMillisecondSamplesAndPendingTick ..................   Passed    0.00 sec
      Start 23: v3_aim_world.V3McuTime.RemainsMonotonicAcrossZeroReloadAndHandledTick
23/64 Test #23: v3_aim_world.V3McuTime.RemainsMonotonicAcrossZeroReloadAndHandledTick .......................   Passed    0.00 sec
      Start 24: v3_aim_world.V3McuTime.RetriesWhenPendingChangesAroundCounterRead
24/64 Test #24: v3_aim_world.V3McuTime.RetriesWhenPendingChangesAroundCounterRead ...........................   Passed    0.00 sec
      Start 25: v3_aim_world.V3McuTime.PreservesUint32MicrosecondWrapAndRejectsInvalidCounter
25/64 Test #25: v3_aim_world.V3McuTime.PreservesUint32MicrosecondWrapAndRejectsInvalidCounter ...............   Passed    0.00 sec
      Start 26: v3_aim_control.V3AimControlTest.SelectsManualHoldTrackAndEpochMismatchModes
26/64 Test #26: v3_aim_control.V3AimControlTest.SelectsManualHoldTrackAndEpochMismatchModes .................   Passed    0.00 sec
      Start 27: v3_aim_control.V3AimControlTest.ReceiveAgeDrivesBothWatchdogThresholds
27/64 Test #27: v3_aim_control.V3AimControlTest.ReceiveAgeDrivesBothWatchdogThresholds ......................   Passed    0.00 sec
      Start 28: v3_aim_control.V3AimControlTest.FirstTargetLossLatchesMeasuredAnglesNotZeroSentinel
28/64 Test #28: v3_aim_control.V3AimControlTest.FirstTargetLossLatchesMeasuredAnglesNotZeroSentinel .........   Passed    0.00 sec
      Start 29: v3_aim_control.V3AimControlTest.SameModeHoldReasonChangesRelatchMeasuredAttitude
29/64 Test #29: v3_aim_control.V3AimControlTest.SameModeHoldReasonChangesRelatchMeasuredAttitude ............   Passed    0.00 sec
      Start 30: v3_aim_control.V3AimControlTest.PositiveYawErrorProducesPositiveRateAndCurrent
30/64 Test #30: v3_aim_control.V3AimControlTest.PositiveYawErrorProducesPositiveRateAndCurrent ..............   Passed    0.00 sec
      Start 31: v3_aim_control.V3AimControlTest.ZeroErrorAndFeedforwardProduceZeroOutputs
31/64 Test #31: v3_aim_control.V3AimControlTest.ZeroErrorAndFeedforwardProduceZeroOutputs ...................   Passed    0.00 sec
      Start 32: v3_aim_control.V3AimControlTest.DefaultPitchGravityGainAddsNoConstantTorque
32/64 Test #32: v3_aim_control.V3AimControlTest.DefaultPitchGravityGainAddsNoConstantTorque .................   Passed    0.00 sec
      Start 33: v3_aim_control.V3AimControlTest.YawWrapUsesPositiveTwoDegreeShortestPath
33/64 Test #33: v3_aim_control.V3AimControlTest.YawWrapUsesPositiveTwoDegreeShortestPath ....................   Passed    0.00 sec
      Start 34: v3_aim_control.V3AimControlTest.SaturationClampsOutputSetsFlagAndPreventsWindup
34/64 Test #34: v3_aim_control.V3AimControlTest.SaturationClampsOutputSetsFlagAndPreventsWindup .............   Passed    0.00 sec
      Start 35: v3_aim_control.V3AimControlTest.ClampsReferenceToConfiguredAxisSafetyBounds
35/64 Test #35: v3_aim_control.V3AimControlTest.ClampsReferenceToConfiguredAxisSafetyBounds .................   Passed    0.00 sec
      Start 36: v3_aim_control.V3AimControlTest.ModeEpochAndWatchdogTransitionsResetIntegrators
36/64 Test #36: v3_aim_control.V3AimControlTest.ModeEpochAndWatchdogTransitionsResetIntegrators .............   Passed    0.00 sec
      Start 37: v3_aim_control.V3AimControlTest.DerivativeUsesMeasuredDt
37/64 Test #37: v3_aim_control.V3AimControlTest.DerivativeUsesMeasuredDt ....................................   Passed    0.00 sec
      Start 38: v3_aim_control.V3AimControlTest.RejectsTinyNonfiniteAndOutOfRangeMeasuredDt
38/64 Test #38: v3_aim_control.V3AimControlTest.RejectsTinyNonfiniteAndOutOfRangeMeasuredDt .................   Passed    0.00 sec
      Start 39: v3_aim_control.V3AimControlTest.RejectsNonfiniteAttitudeConfigLimitsAndIntermediate
39/64 Test #39: v3_aim_control.V3AimControlTest.RejectsNonfiniteAttitudeConfigLimitsAndIntermediate .........   Passed    0.00 sec
      Start 40: v3_aim_control.V3AimControlTest.NumericFaultResetsPoisonedPidAndRecoversCleanly
40/64 Test #40: v3_aim_control.V3AimControlTest.NumericFaultResetsPoisonedPidAndRecoversCleanly .............   Passed    0.00 sec
      Start 41: v3_aim_control.V3AimControlTest.NullRequiredInputResetsStateBeforeValidRecovery
41/64 Test #41: v3_aim_control.V3AimControlTest.NullRequiredInputResetsStateBeforeValidRecovery .............   Passed    0.00 sec
      Start 42: v3_aim_control.V3AimControlTest.SynchronizedReferenceExtrapolatesAngleRateAndAcceleration
42/64 Test #42: v3_aim_control.V3AimControlTest.SynchronizedReferenceExtrapolatesAngleRateAndAcceleration ...   Passed    0.00 sec
      Start 43: v3_aim_control.V3AimControlTest.AngleOnlyYawUsesShortestPathAcrossPlusMinus180
43/64 Test #43: v3_aim_control.V3AimControlTest.AngleOnlyYawUsesShortestPathAcrossPlusMinus180 ..............   Passed    0.00 sec
      Start 44: v3_aim_control.V3AimControlTest.ReferenceTimestampFaultIsIndependentOfReceiveAge
44/64 Test #44: v3_aim_control.V3AimControlTest.ReferenceTimestampFaultIsIndependentOfReceiveAge ............   Passed    0.00 sec
      Start 45: v3_aim_control.V3AimControlTest.UnsynchronizedReferenceSkipsExtrapolationAndDisablesFire
45/64 Test #45: v3_aim_control.V3AimControlTest.UnsynchronizedReferenceSkipsExtrapolationAndDisablesFire ....   Passed    0.00 sec
      Start 46: v3_aim_control.V3AimControlTest.MechanicalLimitAndInvalidTimingFailSafeFire
46/64 Test #46: v3_aim_control.V3AimControlTest.MechanicalLimitAndInvalidTimingFailSafeFire .................   Passed    0.00 sec
      Start 47: v3_aim_control.V3AimControlTest.MechanicalLimitResetsAxisPidAndHasNoReleaseKick
47/64 Test #47: v3_aim_control.V3AimControlTest.MechanicalLimitResetsAxisPidAndHasNoReleaseKick .............   Passed    0.00 sec
      Start 48: v3_aim_control.V3AimControlTest.EveryMechanicalLimitSetTransitionRelatchesHold
48/64 Test #48: v3_aim_control.V3AimControlTest.EveryMechanicalLimitSetTransitionRelatchesHold ..............   Passed    0.00 sec
      Start 49: v3_aim_control.V3AimControlTest.EveryMechanicalLimitSetReleaseHasNoPidKick
49/64 Test #49: v3_aim_control.V3AimControlTest.EveryMechanicalLimitSetReleaseHasNoPidKick ..................   Passed    0.00 sec
      Start 50: v3_aim_control.V3AimControlTest.FireOutputRequiresEverySafetyGate
50/64 Test #50: v3_aim_control.V3AimControlTest.FireOutputRequiresEverySafetyGate ...........................   Passed    0.00 sec
      Start 51: v3_aim_control.V3AimControlTest.ConvertsCoherentMailboxSnapshotIntoSiReference
51/64 Test #51: v3_aim_control.V3AimControlTest.ConvertsCoherentMailboxSnapshotIntoSiReference ..............   Passed    0.00 sec
      Start 52: v3_aim_control.V3AimControlTest.ProducesExactWireTelemetryAndPidTerms
52/64 Test #52: v3_aim_control.V3AimControlTest.ProducesExactWireTelemetryAndPidTerms .......................   Passed    0.00 sec
      Start 53: v3_aim_control.V3AimControlTest.TakesAndResetsTelemetryDtMaximumWindow
53/64 Test #53: v3_aim_control.V3AimControlTest.TakesAndResetsTelemetryDtMaximumWindow ......................   Passed    0.00 sec
      Start 54: v3_aim_control.V3AimControlConversions.KeepMotorUnitsAtNamedIntegrationBoundaries
54/64 Test #54: v3_aim_control.V3AimControlConversions.KeepMotorUnitsAtNamedIntegrationBoundaries ...........   Passed    0.00 sec
      Start 55: v3_scheduler.V3FirmwareScheduler.FeedsOneReferenceAcrossDmaChunks
55/64 Test #55: v3_scheduler.V3FirmwareScheduler.FeedsOneReferenceAcrossDmaChunks ...........................   Passed    0.00 sec
      Start 56: v3_scheduler.V3FirmwareScheduler.RecoversFromNoiseAndPublishesTwoFramesInOneChunk
56/64 Test #56: v3_scheduler.V3FirmwareScheduler.RecoversFromNoiseAndPublishesTwoFramesInOneChunk ...........   Passed    0.00 sec
      Start 57: v3_scheduler.V3FirmwareScheduler.InactiveProtocolCannotPublishControlReference
57/64 Test #57: v3_scheduler.V3FirmwareScheduler.InactiveProtocolCannotPublishControlReference ..............   Passed    0.00 sec
      Start 58: v3_scheduler.V3FirmwareScheduler.CarriesIdleReceiveTimestampIntoSyncQueue
58/64 Test #58: v3_scheduler.V3FirmwareScheduler.CarriesIdleReceiveTimestampIntoSyncQueue ...................   Passed    0.00 sec
      Start 59: v3_scheduler.V3FirmwareScheduler.CapturesPendingIdleBeforeGenericIrqSideEffects
59/64 Test #59: v3_scheduler.V3FirmwareScheduler.CapturesPendingIdleBeforeGenericIrqSideEffects .............   Passed    0.00 sec
      Start 60: v3_scheduler.V3FirmwareScheduler.SustainsRatesUnderActual115200WireOccupancy
60/64 Test #60: v3_scheduler.V3FirmwareScheduler.SustainsRatesUnderActual115200WireOccupancy ................   Passed    0.00 sec
      Start 61: v3_scheduler.V3FirmwareScheduler.KeepsPendingWorkUntilDmaAcceptsIt
61/64 Test #61: v3_scheduler.V3FirmwareScheduler.KeepsPendingWorkUntilDmaAcceptsIt ..........................   Passed    0.00 sec
      Start 62: v3_scheduler.V3FirmwareScheduler.CoalescesAndCountsMissedTelemetry
62/64 Test #62: v3_scheduler.V3FirmwareScheduler.CoalescesAndCountsMissedTelemetry ..........................   Passed    0.00 sec
      Start 63: v3_scheduler.V3FirmwareScheduler.LegacyParserIgnoresValidFrameInStaleTail
63/64 Test #63: v3_scheduler.V3FirmwareScheduler.LegacyParserIgnoresValidFrameInStaleTail ...................   Passed    0.00 sec
      Start 64: v3_scheduler.V3GimbalOwnership.EnforcesEveryVehicleOwnershipGate
64/64 Test #64: v3_scheduler.V3GimbalOwnership.EnforcesEveryVehicleOwnershipGate ............................   Passed    0.00 sec

100% tests passed, 0 tests failed out of 64

Total Test time (real) =   0.18 sec
```

### ARM clean

```text
make: Entering directory '/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3'
rm -fR build
make: Leaving directory '/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3'
```

### ARM V3 build

```text
make: Entering directory '/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3'
mkdir build
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/gimbal_v3_wire.d" -Wa,-a,-ad,-alms=build/gimbal_v3_wire.lst ../../shared/gimbal_protocol/gimbal_v3_wire.c -o build/gimbal_v3_wire.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/V3CommandMailbox.d" -Wa,-a,-ad,-alms=build/V3CommandMailbox.lst App/Src/V3CommandMailbox.c -o build/V3CommandMailbox.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/V3AimWorld.d" -Wa,-a,-ad,-alms=build/V3AimWorld.lst App/Src/V3AimWorld.c -o build/V3AimWorld.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/V3AimControl.d" -Wa,-a,-ad,-alms=build/V3AimControl.lst App/Src/V3AimControl.c -o build/V3AimControl.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/V3GimbalOwnership.d" -Wa,-a,-ad,-alms=build/V3GimbalOwnership.lst App/Src/V3GimbalOwnership.c -o build/V3GimbalOwnership.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/V3McuTime.d" -Wa,-a,-ad,-alms=build/V3McuTime.lst App/Src/V3McuTime.c -o build/V3McuTime.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/main.d" -Wa,-a,-ad,-alms=build/main.lst Core/Src/main.c -o build/main.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/gpio.d" -Wa,-a,-ad,-alms=build/gpio.lst Core/Src/gpio.c -o build/gpio.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_it.d" -Wa,-a,-ad,-alms=build/stm32f4xx_it.lst Core/Src/stm32f4xx_it.c -o build/stm32f4xx_it.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_msp.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_msp.lst Core/Src/stm32f4xx_hal_msp.c -o build/stm32f4xx_hal_msp.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/system_stm32f4xx.d" -Wa,-a,-ad,-alms=build/system_stm32f4xx.lst Core/Src/system_stm32f4xx.c -o build/system_stm32f4xx.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/tim.d" -Wa,-a,-ad,-alms=build/tim.lst Core/Src/tim.c -o build/tim.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/freertos.d" -Wa,-a,-ad,-alms=build/freertos.lst Core/Src/freertos.c -o build/freertos.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/i2c.d" -Wa,-a,-ad,-alms=build/i2c.lst Core/Src/i2c.c -o build/i2c.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/dma.d" -Wa,-a,-ad,-alms=build/dma.lst Core/Src/dma.c -o build/dma.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/usart.d" -Wa,-a,-ad,-alms=build/usart.lst Core/Src/usart.c -o build/usart.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/can.d" -Wa,-a,-ad,-alms=build/can.lst Core/Src/can.c -o build/can.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/spi.d" -Wa,-a,-ad,-alms=build/spi.lst Core/Src/spi.c -o build/spi.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/led.d" -Wa,-a,-ad,-alms=build/led.lst Library/Src/led.c -o build/led.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/BMI088.d" -Wa,-a,-ad,-alms=build/BMI088.lst Library/Src/BMI088.c -o build/BMI088.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/IST8310.d" -Wa,-a,-ad,-alms=build/IST8310.lst Library/Src/IST8310.c -o build/IST8310.o
Library/Src/IST8310.c: In function 'IST8310_data_read':
Library/Src/IST8310.c:46:108: warning: passing argument 5 of 'HAL_I2C_Mem_Read' from incompatible pointer type [-Wincompatible-pointer-types]
   46 |     HAL_I2C_Mem_Read(&hi2c3 , IST8310_IIC_ADDRESS <<1 , IST8310_REG_PITCH_ADDRESS , I2C_MEMADD_SIZE_8BIT , &ist8310_data_uint8 , 6 , 100);
      |                                                                                                            ^~~~~~~~~~~~~~~~~~~
      |                                                                                                            |
      |                                                                                                            uint8_t (*)[6] {aka unsigned char (*)[6]}
In file included from Core/Inc/stm32f4xx_hal_conf.h:358,
                 from Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal.h:29,
                 from Core/Inc/main.h:30,
                 from Library/Inc/IST8310.h:3,
                 from Library/Src/IST8310.c:1:
Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_i2c.h:571:133: note: expected 'uint8_t *' {aka 'unsigned char *'} but argument is of type 'uint8_t (*)[6]' {aka 'unsigned char (*)[6]'}
  571 | HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t *pData, uint16_t Size, uint32_t Timeout);
      |                                                                                                                            ~~~~~~~~~^~~~~
Library/Src/IST8310.c:53:107: warning: passing argument 5 of 'HAL_I2C_Mem_Read' from incompatible pointer type [-Wincompatible-pointer-types]
   53 |     HAL_I2C_Mem_Read(&hi2c3 , IST8310_IIC_ADDRESS <<1 , IST8310_REG_TEMP_ADDRESS , I2C_MEMADD_SIZE_8BIT , &ist8310_temp_uint8 , 2 , 100);
      |                                                                                                           ^~~~~~~~~~~~~~~~~~~
      |                                                                                                           |
      |                                                                                                           uint8_t (*)[2] {aka unsigned char (*)[2]}
In file included from Core/Inc/stm32f4xx_hal_conf.h:358,
                 from Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal.h:29,
                 from Core/Inc/main.h:30,
                 from Library/Inc/IST8310.h:3,
                 from Library/Src/IST8310.c:1:
Drivers/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_i2c.h:571:133: note: expected 'uint8_t *' {aka 'unsigned char *'} but argument is of type 'uint8_t (*)[2]' {aka 'unsigned char (*)[2]'}
  571 | HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t DevAddress, uint16_t MemAddress, uint16_t MemAddSize, uint8_t *pData, uint16_t Size, uint32_t Timeout);
      |                                                                                                                            ~~~~~~~~~^~~~~
Library/Src/BMI088.c:9:57: warning: backslash and newline separated by space
    9 |         HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 0);      \
      |
Library/Src/BMI088.c:11:57: warning: backslash and newline separated by space
   11 |         HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, 1);        \
      |
Library/Src/BMI088.c:15:57: warning: backslash and newline separated by space
   15 |         HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 0);      \
      |
Library/Src/BMI088.c:19:57: warning: backslash and newline separated by space
   19 |         HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 1);      \
      |
Library/Src/BMI088.c:23:57: warning: backslash and newline separated by space
   23 |         HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 0);      \
      |
Library/Src/BMI088.c:26:57: warning: backslash and newline separated by space
   26 |         HAL_GPIO_WritePin(GPIOA , GPIO_PIN_4 , 1);      \
      |
Library/Src/BMI088.c:30:57: warning: backslash and newline separated by space
   30 |         HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 0);      \
      |
Library/Src/BMI088.c:32:57: warning: backslash and newline separated by space
   32 |         HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 1);      \
      |
Library/Src/BMI088.c:36:57: warning: backslash and newline separated by space
   36 |         HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 0);      \
      |
Library/Src/BMI088.c:38:57: warning: backslash and newline separated by space
   38 |         HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 1);      \
      |
Library/Src/BMI088.c:44:57: warning: backslash and newline separated by space
   44 |         HAL_GPIO_WritePin(GPIOB , GPIO_PIN_0 , 1);      \
      |
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/dm_imu.d" -Wa,-a,-ad,-alms=build/dm_imu.lst Library/Src/dm_imu.c -o build/dm_imu.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/motor.d" -Wa,-a,-ad,-alms=build/motor.lst Library/Src/motor.c -o build/motor.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/PID.d" -Wa,-a,-ad,-alms=build/PID.lst Library/Src/PID.c -o build/PID.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/MahonyAHRS.d" -Wa,-a,-ad,-alms=build/MahonyAHRS.lst Library/Src/MahonyAHRS.c -o build/MahonyAHRS.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/CAN_receive.d" -Wa,-a,-ad,-alms=build/CAN_receive.lst Library/Src/CAN_receive.c -o build/CAN_receive.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/c2c.d" -Wa,-a,-ad,-alms=build/c2c.lst Library/Src/c2c.c -o build/c2c.o
In file included from App/Inc/Gimbal.h:5,
                 from Library/Inc/CAN_receive.h:4,
                 from Library/Src/CAN_receive.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
In file included from App/Inc/Gimbal.h:7,
                 from Library/Inc/CAN_receive.h:4,
                 from Library/Src/CAN_receive.c:1:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/UART_miniPC.d" -Wa,-a,-ad,-alms=build/UART_miniPC.lst Library/Src/UART_miniPC.c -o build/UART_miniPC.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/chain_debug.d" -Wa,-a,-ad,-alms=build/chain_debug.lst ../chain_debug_nx/stm32/chain_debug.c -o build/chain_debug.o
In file included from App/Inc/Ammo.h:5,
                 from ../chain_debug_nx/stm32/chain_debug.c:8:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
In file included from App/Inc/Ammo.h:7,
                 from ../chain_debug_nx/stm32/chain_debug.c:8:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/chain_crc.d" -Wa,-a,-ad,-alms=build/chain_crc.lst ../chain_debug_nx/protocol/chain_crc.c -o build/chain_crc.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/chain_codec.d" -Wa,-a,-ad,-alms=build/chain_codec.lst ../chain_debug_nx/protocol/chain_codec.c -o build/chain_codec.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/fifo.d" -Wa,-a,-ad,-alms=build/fifo.lst Library/Src/fifo.c -o build/fifo.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/remote_control.d" -Wa,-a,-ad,-alms=build/remote_control.lst Library/Src/remote_control.c -o build/remote_control.o
In file included from Library/Src/remote_control.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
In file included from App/Inc/Data.h:6,
                 from Library/Src/remote_control.c:2:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/referee.d" -Wa,-a,-ad,-alms=build/referee.lst Library/Src/referee.c -o build/referee.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/crc_ref.d" -Wa,-a,-ad,-alms=build/crc_ref.lst Library/Src/crc_ref.c -o build/crc_ref.o
Library/Src/referee.c: In function 'USART6_IRQHandler':
Library/Src/referee.c:108:29: warning: unused variable 'res' [-Wunused-variable]
  108 |     static volatile uint8_t res;
      |                             ^~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/Gimbal.d" -Wa,-a,-ad,-alms=build/Gimbal.lst App/Src/Gimbal.c -o build/Gimbal.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/Data.d" -Wa,-a,-ad,-alms=build/Data.lst App/Src/Data.c -o build/Data.o
In file included from App/Inc/Gimbal.h:5,
                 from App/Src/Gimbal.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
In file included from App/Inc/Gimbal.h:7,
                 from App/Src/Gimbal.c:1:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
In file included from App/Inc/Data.h:4,
                 from App/Src/Data.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
App/Src/Data.c: In function 'Data_Task':
App/Src/Data.c:65:24: warning: assignment discards 'const' qualifier from pointer target type [-Wdiscarded-qualifiers]
   65 |         data_rc.RC_ctrl=get_remote_control_point();
      |                        ^
In file included from App/Inc/Data.h:6,
                 from App/Src/Data.c:1:
App/Src/Data.c: At top level:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/INS.d" -Wa,-a,-ad,-alms=build/INS.lst App/Src/INS.c -o build/INS.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/Status.d" -Wa,-a,-ad,-alms=build/Status.lst App/Src/Status.c -o build/Status.o
App/Src/INS.c:20:42: warning: backslash and newline separated by space
   20 | #define BMI088_BOARD_INSTALL_SPIN_MATRIX \
      |
App/Src/INS.c:21:42: warning: backslash and newline separated by space
   21 |     {0.0f, 1.0f, 0.0f},                  \
      |
App/Src/INS.c:22:42: warning: backslash and newline separated by space
   22 |     {-1.0f, 0.0f, 0.0f},                 \
      |
App/Src/INS.c:23:42: warning: backslash and newline separated by space
   23 |     {0.0f, 0.0f, 1.0f}                   \
      |
App/Src/INS.c:26:42: warning: backslash and newline separated by space
   26 | #define IST8310_BOARD_INSTALL_SPIN_MATRIX\
      |
App/Src/INS.c:27:42: warning: backslash and newline separated by space
   27 |     {1.0f, 0.0f, 0.0f},                  \
      |
App/Src/INS.c:28:42: warning: backslash and newline separated by space
   28 |     {0.0f, 1.0f, 0.0f},                  \
      |
In file included from App/Inc/Status.h:4,
                 from App/Src/Status.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
In file included from App/Inc/Status.h:6,
                 from App/Src/Status.c:1:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/Ammo.d" -Wa,-a,-ad,-alms=build/Ammo.lst App/Src/Ammo.c -o build/Ammo.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/Chassis.d" -Wa,-a,-ad,-alms=build/Chassis.lst App/Src/Chassis.c -o build/Chassis.o
In file included from App/Inc/Ammo.h:5,
                 from App/Src/Ammo.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
In file included from App/Inc/Ammo.h:7,
                 from App/Src/Ammo.c:1:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
In file included from App/Inc/Chassis.h:5,
                 from App/Src/Chassis.c:1:
Library/Inc/remote_control.h:53:1: warning: 'packed' attribute ignored [-Wattributes]
   53 | } RC_ctrl_t;
      | ^
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_tim.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_tim.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c -o build/stm32f4xx_hal_tim.o
In file included from App/Inc/Chassis.h:7,
                 from App/Src/Chassis.c:1:
App/Inc/INS.h:64:13: warning: 'imu_cmd_spi_dma' declared 'static' but never defined [-Wunused-function]
   64 | static void imu_cmd_spi_dma(void);
      |             ^~~~~~~~~~~~~~~
App/Inc/INS.h:65:13: warning: 'imu_cali_slove' declared 'static' but never defined [-Wunused-function]
   65 | static void imu_cali_slove(float gyro[3], float accel[3], float mag[3], data_ins_t data_ins);
      |             ^~~~~~~~~~~~~~
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_tim_ex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_tim_ex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim_ex.c -o build/stm32f4xx_hal_tim_ex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_rcc.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_rcc.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c -o build/stm32f4xx_hal_rcc.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_rcc_ex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_rcc_ex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc_ex.c -o build/stm32f4xx_hal_rcc_ex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_flash.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_flash.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash.c -o build/stm32f4xx_hal_flash.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_flash_ex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_flash_ex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ex.c -o build/stm32f4xx_hal_flash_ex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_flash_ramfunc.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_flash_ramfunc.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_flash_ramfunc.c -o build/stm32f4xx_hal_flash_ramfunc.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_gpio.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_gpio.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_gpio.c -o build/stm32f4xx_hal_gpio.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_dma_ex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_dma_ex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma_ex.c -o build/stm32f4xx_hal_dma_ex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_dma.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_dma.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_dma.c -o build/stm32f4xx_hal_dma.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_pwr.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_pwr.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr.c -o build/stm32f4xx_hal_pwr.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_pwr_ex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_pwr_ex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_pwr_ex.c -o build/stm32f4xx_hal_pwr_ex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_cortex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_cortex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_cortex.c -o build/stm32f4xx_hal_cortex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c -o build/stm32f4xx_hal.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_exti.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_exti.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_exti.c -o build/stm32f4xx_hal_exti.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/croutine.d" -Wa,-a,-ad,-alms=build/croutine.lst Middlewares/Third_Party/FreeRTOS/Source/croutine.c -o build/croutine.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/event_groups.d" -Wa,-a,-ad,-alms=build/event_groups.lst Middlewares/Third_Party/FreeRTOS/Source/event_groups.c -o build/event_groups.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/list.d" -Wa,-a,-ad,-alms=build/list.lst Middlewares/Third_Party/FreeRTOS/Source/list.c -o build/list.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/queue.d" -Wa,-a,-ad,-alms=build/queue.lst Middlewares/Third_Party/FreeRTOS/Source/queue.c -o build/queue.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stream_buffer.d" -Wa,-a,-ad,-alms=build/stream_buffer.lst Middlewares/Third_Party/FreeRTOS/Source/stream_buffer.c -o build/stream_buffer.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/tasks.d" -Wa,-a,-ad,-alms=build/tasks.lst Middlewares/Third_Party/FreeRTOS/Source/tasks.c -o build/tasks.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/timers.d" -Wa,-a,-ad,-alms=build/timers.lst Middlewares/Third_Party/FreeRTOS/Source/timers.c -o build/timers.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/cmsis_os.d" -Wa,-a,-ad,-alms=build/cmsis_os.lst Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS/cmsis_os.c -o build/cmsis_os.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/heap_4.d" -Wa,-a,-ad,-alms=build/heap_4.lst Middlewares/Third_Party/FreeRTOS/Source/portable/MemMang/heap_4.c -o build/heap_4.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/port.d" -Wa,-a,-ad,-alms=build/port.lst Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c -o build/port.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_i2c.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_i2c.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c.c -o build/stm32f4xx_hal_i2c.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_i2c_ex.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_i2c_ex.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_i2c_ex.c -o build/stm32f4xx_hal_i2c_ex.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_spi.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_spi.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_spi.c -o build/stm32f4xx_hal_spi.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_uart.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_uart.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_uart.c -o build/stm32f4xx_hal_uart.o
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/stm32f4xx_hal_can.d" -Wa,-a,-ad,-alms=build/stm32f4xx_hal_can.lst Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c -o build/stm32f4xx_hal_can.o
arm-none-eabi-gcc -x assembler-with-cpp -c -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -DUSE_HAL_DRIVER -DSTM32F407xx -DCHAIN_DEBUG_ENABLED=0 -DAIM_PROTOCOL_V3=1 -ICore/Inc -ILibrary/Inc -IApp/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy -IDrivers/CMSIS/Device/ST/STM32F4xx/Include -IDrivers/CMSIS/Include -IMiddlewares/Third_Party/FreeRTOS/Source/include -IMiddlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS -IMiddlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F -I../chain_debug_nx -I../chain_debug_nx/stm32 -I../chain_debug_nx/protocol -I../../shared/gimbal_protocol -Og -Wall -fdata-sections -ffunction-sections -g -gdwarf-2 -MMD -MP -MF"build/startup_stm32f407xx.d" startup_stm32f407xx.s -o build/startup_stm32f407xx.o
arm-none-eabi-gcc build/gimbal_v3_wire.o build/V3CommandMailbox.o build/V3AimWorld.o build/V3AimControl.o build/V3GimbalOwnership.o build/V3McuTime.o build/main.o build/gpio.o build/stm32f4xx_it.o build/stm32f4xx_hal_msp.o build/system_stm32f4xx.o build/tim.o build/freertos.o build/i2c.o build/dma.o build/usart.o build/can.o build/spi.o build/led.o build/BMI088.o build/IST8310.o build/dm_imu.o build/motor.o build/PID.o build/MahonyAHRS.o build/CAN_receive.o build/c2c.o build/UART_miniPC.o build/chain_debug.o build/chain_crc.o build/chain_codec.o build/fifo.o build/remote_control.o build/referee.o build/crc_ref.o build/Gimbal.o build/Data.o build/INS.o build/Status.o build/Ammo.o build/Chassis.o build/stm32f4xx_hal_tim.o build/stm32f4xx_hal_tim_ex.o build/stm32f4xx_hal_rcc.o build/stm32f4xx_hal_rcc_ex.o build/stm32f4xx_hal_flash.o build/stm32f4xx_hal_flash_ex.o build/stm32f4xx_hal_flash_ramfunc.o build/stm32f4xx_hal_gpio.o build/stm32f4xx_hal_dma_ex.o build/stm32f4xx_hal_dma.o build/stm32f4xx_hal_pwr.o build/stm32f4xx_hal_pwr_ex.o build/stm32f4xx_hal_cortex.o build/stm32f4xx_hal.o build/stm32f4xx_hal_exti.o build/croutine.o build/event_groups.o build/list.o build/queue.o build/stream_buffer.o build/tasks.o build/timers.o build/cmsis_os.o build/heap_4.o build/port.o build/stm32f4xx_hal_i2c.o build/stm32f4xx_hal_i2c_ex.o build/stm32f4xx_hal_spi.o build/stm32f4xx_hal_uart.o build/stm32f4xx_hal_can.o build/startup_stm32f407xx.o -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -specs=nano.specs -TSTM32F407IGHx_FLASH.ld  -lc -lm -lnosys  -Wl,-Map=build/shaobing_gimbalchangeul2.map,--cref -Wl,--gc-sections -o build/shaobing_gimbalchangeul2.elf
arm-none-eabi-size build/shaobing_gimbalchangeul2.elf
   text	   data	    bss	    dec	    hex	filename
  72252	    280	  32944	 105476	  19c04	build/shaobing_gimbalchangeul2.elf
arm-none-eabi-objcopy -O ihex build/shaobing_gimbalchangeul2.elf build/shaobing_gimbalchangeul2.hex
arm-none-eabi-objcopy -O binary -S build/shaobing_gimbalchangeul2.elf build/shaobing_gimbalchangeul2.bin
make: Leaving directory '/home/ubuntu22/Astra/Autoaim_workv3/firmware/gimbal_ec_v3'
```

### Required Python suites

```text
........................................................................ [ 38%]
........................................................................ [ 77%]
.........................................                                [100%]
185 passed in 153.26s (0:02:33)
```

### Remaining Python suites

```text
........                                                                 [100%]
8 passed in 0.03s
```

### Final safe-profile audit

```text
 M README.md
 M app/debug_frame_state.hpp
 M app/frame_trace.cpp
 M app/frame_trace.hpp
 M app/runtime.cpp
 M app/v3_command_publisher.cpp
 M app/v3_command_publisher.hpp
 M tests/test_absolute_aim_reference.cpp
 M tests/test_v3_runtime_policy.cpp
 M tracking/auto_aim_bridge.cpp
 M tracking/auto_aim_bridge.hpp
?? docs/v3-operation-and-tuning.md
?? firmware/gimbal_ec_v3/tests/host/build-final/
?? tests/test_analyze_v3_tracking.py
?? tools/analyze_v3_tracking.py
Running main() from /croot/yaml-cpp-split_1714510678659/work/test/gtest-1.11.0/googletest/src/gtest_main.cc
Note: Google Test filter = V3MigrationConfig.ProductionProfileIsSafeAngleOnlyV3WithoutLegacyServoControls
[==========] Running 1 test from 1 test suite.
[----------] Global test environment set-up.
[----------] 1 test from V3MigrationConfig
[ RUN      ] V3MigrationConfig.ProductionProfileIsSafeAngleOnlyV3WithoutLegacyServoControls
[       OK ] V3MigrationConfig.ProductionProfileIsSafeAngleOnlyV3WithoutLegacyServoControls (0 ms)
[----------] 1 test from V3MigrationConfig (0 ms total)

[----------] Global test environment tear-down
[==========] 1 test from 1 test suite ran. (0 ms total)
[  PASSED  ] 1 test.
```

### Missing horizontal trace command

```text
tracking analysis failed: cannot open trace: [Errno 2] No such file or directory: 'build/v3_horizontal_trace.csv'
```
