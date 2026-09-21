# Task 4 Report: V3 domain wrapper and clock mapping

## Status

Implemented the C++ SI-domain wrapper over the shared C11 V3 codec and the four-timestamp vision-to-EC clock estimator. The wrapper does not serialize frames itself: every encode/decode path delegates to `gimbal_v3_wire`.

## Implementation

- `protocol/gimbal_v3.hpp/.cpp`
  - Adds `GimbalReference`, `GimbalState`, `ControlTelemetry`, `SyncRequest`, and `SyncResponse` with explicitly named SI fields. Yaw remains left-positive; all pitch fields are named `pitch_down_*`.
  - Converts radians to integer microradians with `llround`, rejects non-finite and out-of-range inputs, and normalizes reference yaw to `(-pi, pi]`.
  - Decodes state Q14 `[w,x,y,z]`, rejects missing `ATTITUDE_VALID` and quaternion norm error over `0.1`, then returns a normalized `Eigen::Quaterniond`.
- `io/clock_sync_estimator.hpp/.cpp`
  - Uses signed 32-bit modular deltas for the four timestamps.
  - Rejects negative/over-20 ms RTTs; retains only the lowest-delay eight samples; uses their medians for offset and RTT.
  - Clears the old window before accepting an offset jump over 5 ms and expires mappings at 2 seconds.

## Tests and TDD evidence

### RED

Added and registered the two real behavior test targets before either production header existed, then ran:

```bash
cmake -S . -B build-v3
cmake --build build-v3 --target test_gimbal_v3_cpp test_clock_sync_estimator -j2
```

Observed the expected missing-symbol compilation failure:

```text
fatal error: protocol/gimbal_v3.hpp: No such file or directory
```

### GREEN

Implemented the minimal codec-backed domain conversion and estimator, then reran the required focused checks:

```bash
cmake --build build-v3 --target test_gimbal_v3_cpp test_clock_sync_estimator -j2
ctest --test-dir build-v3 -R 'gimbal_v3_cpp|clock_sync_estimator' --output-on-failure
```

Result: both targets build; 2/2 CTest targets pass (12 behavior tests total).

Coverage includes SI/sign round trips, yaw normalization, nearest-microradian quantization, non-finite/range rejection, Q14 validation/normalization, all sync fields, known +3000 us offset, >20 ms rejection, best-eight median robustness, uint32 wrap, >5 ms epoch reset, and two-second expiry.

## Files

- Added: `protocol/gimbal_v3.hpp`, `protocol/gimbal_v3.cpp`
- Added: `io/clock_sync_estimator.hpp`, `io/clock_sync_estimator.cpp`
- Added: `tests/test_gimbal_v3_cpp.cpp`, `tests/test_clock_sync_estimator.cpp`
- Updated: `protocol/CMakeLists.txt`, `io/CMakeLists.txt`, `tests/CMakeLists.txt`

## Self-check

- The C++ layer calls only the shared C codec for byte-frame serialization/deserialization.
- No legacy transport fallback or v2/EC source changes were made.
- Integer range checks occur before narrowing; timestamp math is explicitly modular.
- Domain fields carry their units in names, and the requested world/sign convention is preserved.

## Concerns

- `vision_to_ec()` deliberately requires the requested vision timestamp to be within the current two-second validity window; callers should convert references while they are current, rather than replay stale timestamps.

## Fix round 1/5

### Findings addressed

1. `vision_to_ec()` no longer asks `valid(vision_time_us)`. `valid(vision_now_us)` remains the caller-facing freshness decision, while mapping is available whenever an estimate exists. This permits a sync response received after the image timestamp to map that image correctly.
2. Candidate selection now retains a FIFO window of the most recent 32 accepted exchanges and selects the lowest-RTT eight only when calculating medians. A >2 s gap between accepted response timestamps clears the candidate history before accepting the new exchange; the existing >5 ms offset-jump clear remains.
3. Domain-wrapper tests now cross the boundary with the shared C codec rather than using wrapper round trips as their principal oracle. They assert raw reference fields/flags, independently supplied reference/state/telemetry frames, state metadata, all Q14 components in `[w,x,y,z]` order after normalization, and telemetry SI conversion.

### TDD evidence

Added the clock behavior tests before changing production code, then ran:

```bash
cmake --build build-v3 --target test_clock_sync_estimator -j2
./build-v3/tests/test_clock_sync_estimator
```

RED result: 3 expected failures:

```text
MapsImageCapturedBeforeSyncResponseArrives: vision_to_ec(99000) returned no value
RollingCandidateWindowEventuallyReplacesOldLowDelaySamples: offset remained 3000, expected 4000
NewExchangeAfterExpiryDoesNotReuseOldEpochSamples: offset was 3500, expected 4000
```

After the estimator change, the old expiry assertion was updated to its corrected API contract: `valid(2101100)` is false while the retained estimate can still map that delayed timestamp.

### Verification

```bash
cmake --build build-v3 --target test_gimbal_v3_cpp test_clock_sync_estimator -j2
ctest --test-dir build-v3 -R 'gimbal_v3_cpp|clock_sync_estimator' --output-on-failure
```

Output: both focused targets built; CTest reported **2/2 passed**. The clock suite now has 9 behavior tests, and the wrapper suite has 9 cross-codec behavior tests.

### Remaining concern update

The prior concern that `vision_to_ec()` rejects stale timestamps is resolved. Callers must still invoke `valid(vision_now_us)` before declaring clock synchronization fresh for outbound control; mapping itself deliberately remains usable for delayed in-flight image timestamps while an estimate is retained.
