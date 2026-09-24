# V3 hardware shadow acceptance checklist

This gate validates the v3 parser, state, telemetry, and timing path without
authorizing motor or fire output. It does **not** authorize Task 16 or setting
`serial.v3_control_enable: true`.

## Acceptance calculations

`tools/analyze_v3_shadow.py` uses only one-shot v3 transaction rows
(`v3_event_new=1`):

- Distinct state samples are identified by their 16-bit state sequence.
  Identical repeats are deduplicated; changed duplicates, any unexplained
  sequence gap or reorder, and non-increasing receive timestamps reject the
  file. A skipped state could have carried FIRE_OUTPUT or epoch mismatch.
  The link also traces cumulative duplicate, reordered, and decoder-invalid
  state counts, including rejected wire frames that never enter pose history.
  Any nonzero count fails the gate, even if accepted sequences are contiguous.
  Decoded states rejected for lack of clock mapping before the first accepted
  state are permitted only during initial synchronization; after that first
  acceptance, any such rejection increments the post-lock unsynced counter
  and fails the gate. Separately, any rejected state carrying FIRE_OUTPUT or
  POSE_EPOCH_MISMATCH increments an unsafe-rejected counter and fails even
  during initial synchronization.
- Telemetry samples carry their own 16-bit sequence and host receive time.
  Identical repeats are deduplicated; changed repeats, sequence gaps or
  reorders reject the file. Distinct telemetry must average 18–22 Hz over
  the state span, have no gap of 150 ms or more, and reach both ends of the
  state span within 150 ms. Counter deltas use distinct packets only.
  Every 10-second window advanced at 1-second steps must also contain at least
  180 distinct telemetry packets; a prolonged low-rate stretch cannot be
  compensated by a later burst. This is a packet-count window, not a
  millisecond-exact interpacket scheduling requirement.
- The clean-shutdown row carries final link receive counts. The analyzer
  requires every accepted state and telemetry packet since link startup to
  appear as a distinct trace sample; a packet hidden before the first visible
  sequence or after the last publisher event fails the count audit.
  At shutdown the runtime stops publisher TX, joins the receive thread, then
  writes one no-transmit final audit transaction from the frozen latest state,
  telemetry, and counters before the terminal marker. The final transaction
  may report a canceled send; it must not send a new reference.
- Transaction sequences must start at 1 and remain contiguous, and the
  publisher's dropped-event count must stay zero. An incomplete event stream
  cannot certify a soak even if the visible state samples look continuous.
- `duration_s = (last_state_time_ns - first_state_time_ns) / 1e9`.
- `state_rate_hz = (distinct_state_count - 1) / duration_s`.
- `max_state_gap_ms = max(adjacent_state_time_ns differences) / 1e6`.
- EC CRC and drop deltas sum each consecutive 16-bit modular counter increment,
  so a counter reset cannot hide earlier growth. CRC growth also includes the
  vision receiver's parser CRC error count since link startup.
- Quaternion invalid means either the normalized attitude components or the
  decoded wire quaternion's pre-normalization norm differs from 1 by more
  than 0.001. The raw norm is recorded separately because the runtime
  normalizes accepted state quaternions before using them. The link also
  counts every received wire quaternion whose norm is outside tolerance,
  including samples rejected by the decoder. The report uses that count if
  it exceeds the invalid distinct samples visible in the trace.
- Warm-up is exactly the first 30.0 seconds after the first distinct state
  sample. Clock offset jitter is the peak-to-peak range
  `(max(offset_us) - min(offset_us)) / 1000` over samples at or after that
  boundary. Clock sync must be valid for every post-warm-up event with a
  state sample, so an unsynchronized zero offset cannot pass as low jitter.
- `shadow_fire_output_count` counts transaction rows with any unsafe shadow
  output: sent `CONTROL_ENABLE=1`, sent `FIRE_REQUEST=1`, or EC
  `FIRE_OUTPUT=1`.
- Mixed epochs reject the file. Epoch mismatch count includes a sent
  reference/state epoch mismatch or EC `POSE_EPOCH_MISMATCH`.
- `drop_delta` is reported but is deliberately **not** a pass criterion because
  the binding Task 15 criteria do not define a zero-drop threshold. Do not
  silently treat a nonzero value as accepted operational quality; record it
  and investigate before later control enablement.

Pass requires duration at least 600 s, rate 95–105 Hz inclusive, maximum gap
strictly below 30 ms, zero CRC growth, zero epoch mismatch, zero invalid
quaternions, post-warm-up jitter strictly below 1 ms, zero unsafe shadow
outputs, one epoch throughout, and at least one successfully sent reference.
Missing columns/values, empty input, malformed numbers, NaN/Inf, or ambiguous
ordering fail closed. Every CSV row must have the full header width, including
non-event rows; ordinary non-event rows must carry the expected empty v3
transaction/identity/counter fields and `v3_status_flags=0`. This zero is an
empty-row sentinel, not a fresh EC status sample; any nonzero value rejects
the trace, including FIRE_OUTPUT or POSE_EPOCH_MISMATCH. A normal v3 shutdown
writes one terminal
`status=SHUTDOWN_COMPLETE, v3_trace_complete=1` CSV row after draining the
publisher. This must be the last row; a missing, malformed, or followed marker
fails closed. The marker is a clean-exit assertion, not a cryptographic
authenticator: cross-check the CSV against raw UART, hashes, and signed
operator log. Do not manually append a marker to an interrupted capture.

## 1. Software preflight

Run from the repository root:

```bash
git status --short --branch
cmake --build build-v3 -j2
ctest --test-dir build-v3 --output-on-failure
PATH=/usr/bin:$PATH python3 -m pytest tests/test_analyze_v3_shadow.py -q
./build-v3/tests/test_v3_config \
  --gtest_filter=V3MigrationConfig.ProductionProfileIsSafeAngleOnlyV3WithoutLegacyServoControls
```

- [ ] All commands exit 0.
- [ ] The checked-out commit is recorded in the test log:
  `git rev-parse HEAD`.
- [ ] `configs/live_mer139_v3.yaml` visibly contains
  `serial.v3_control_enable: false`.
- [ ] The same YAML visibly contains `fire.enabled: false`.
- [ ] The trace is enabled and points to
  `build/live_mer139_v3_trace.csv`.
- [ ] No previous trace or report will be mistaken for this run:

```bash
mkdir -p build/v3-shadow-archive
test ! -e build/live_mer139_v3_trace.csv || \
  mv build/live_mer139_v3_trace.csv \
     "build/v3-shadow-archive/live_mer139_v3_trace.$(date -u +%Y%m%dT%H%M%SZ).csv"
test ! -e build/live_mer139_v3_shadow_report.json || \
  mv build/live_mer139_v3_shadow_report.json \
     "build/v3-shadow-archive/live_mer139_v3_shadow_report.$(date -u +%Y%m%dT%H%M%SZ).json"
```

## 2. Build and identify the firmware

```bash
make -C firmware/gimbal_ec_v3 clean
make -C firmware/gimbal_ec_v3 AIM_PROTOCOL=v3 -j2
sha256sum \
  firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.elf \
  firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.hex \
  firmware/gimbal_ec_v3/build/shaobing_gimbalchangeul2.bin
```

- [ ] Build exits 0 and the three artifacts exist.
- [ ] Artifact SHA-256 values are copied into the operator log.
- [ ] Flash exactly that `.hex` or `.bin` with the team's approved STM32
  procedure. Do not substitute an unreviewed flash command.
- [ ] Record programmer, programmer version, target board identity, artifact
  filename/hash, verification result, operator, and UTC time.
- [ ] Power-cycle the controller after a verified flash.

## 3. Physical safety gate

Two people perform and sign this section before starting the visual process.

- [ ] Motor/actuator power is disabled for initial boot and the projectile/feed
  mechanism is physically incapable of firing.
- [ ] Drive wheels are lifted clear of the floor.
- [ ] The gimbal is mechanically secured against unexpected motion without
  obstructing electronics cooling.
- [ ] Remote control is present, linked, and outside auto mode.
- [ ] Emergency power removal is reachable by the safety observer.
- [ ] UART is wired full-duplex at 115200 8N1 with a common ground.
- [ ] A two-channel logic analyzer is connected non-intrusively to both UART
  directions and configured for raw binary capture at 115200 8N1.
- [ ] Re-open the exact YAML and independently confirm both software gates:

```bash
python3 - <<'PY'
from pathlib import Path
text = Path("configs/live_mer139_v3.yaml").read_text(encoding="utf-8")
assert "v3_control_enable: false" in text
assert "enabled: false" in text[text.index("fire:"):text.index("trace:")]
print("confirmed: CONTROL_ENABLE=0 and fire.enabled=false")
PY
```

If any item is false, stop. Do not start the application.

## 4. Ten-minute shadow capture

1. Start the logic-analyzer capture before the application.
2. Start the application:

   ```bash
   date -u +%Y-%m-%dT%H:%M:%SZ | tee build/v3_shadow_started_utc.txt
   ./build-v3/sf2_main configs/live_mer139_v3.yaml
   ```

3. Leave the remote outside auto mode. Observe only; do not release the
   mechanical restraint or enable actuator/fire power.
4. Run continuously for at least 610 wall-clock seconds so the state-sample
   span can exceed 600 seconds. Then press `q` in the application window for a
   clean shutdown.
5. Stop the logic-analyzer capture only after the application exits. Export
   unmodified binary channels as:
   - `build/v3_shadow_raw_vision_to_ec.bin`
   - `build/v3_shadow_raw_ec_to_vision.bin`
6. Record end time and hashes:

   ```bash
   date -u +%Y-%m-%dT%H:%M:%SZ | tee build/v3_shadow_ended_utc.txt
   sha256sum build/live_mer139_v3_trace.csv \
     build/v3_shadow_raw_vision_to_ec.bin \
     build/v3_shadow_raw_ec_to_vision.bin \
     | tee build/v3_shadow_capture.sha256
   ```

Abort immediately and remove power if there is any motor motion, fire/feed
output, unexpected reset, smoke/heat, UART wiring fault, safety-observer
request, or loss of remote/emergency-stop readiness. An aborted run is not a
pass and must not be concatenated with another run.

## 5. Analyze and decide

```bash
python3 tools/analyze_v3_shadow.py \
  --trace build/live_mer139_v3_trace.csv \
  --output build/live_mer139_v3_shadow_report.json
cat build/live_mer139_v3_shadow_report.json
```

- [ ] Analyzer exits 0.
- [ ] JSON contains exactly the documented ten keys and `"pass": true`.
- [ ] `drop_delta` and any operational observation are copied into the test
  log even though drop delta is not a Task 15 pass predicate.
- [ ] Raw-capture files and their hashes exist and are archived with the trace,
  JSON report, firmware hashes, commit, operator log, and signed safety gate.

If the analyzer exits 1, a criterion failed. If it exits 2, input was malformed
or incomplete. In either case, keep `v3_control_enable: false`, do not proceed
to Task 16/control enablement, preserve all evidence, and return to the
responsible protocol/time task.

## Hardware gate record

The gate remains **PENDING** until every physical checkbox, flash record,
uninterrupted ten-minute capture, raw UART artifact, and analyzer decision above
has real operator evidence. Software tests or synthetic traces cannot mark this
section passed.
