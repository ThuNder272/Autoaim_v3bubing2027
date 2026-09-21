# Task 5 Report: V3 Serial Link, State History, and PTY Integration

## Status

Task 5 is implemented and focused verification is green. The implementation owns a non-blocking
POSIX serial FD, a single reader thread and shared V3 parser, periodically synchronizes clocks,
maps EC state timestamps into the vision clock domain, maintains a bounded coherent state history,
and sends rate-limited reference frames through the shared codec.

The repository-wide all-target build still stops at the inherited GDAL/netCDF versus libcurl ABI
link failure in `sf2_calib_capture`. The Task 5 target builds, and all requested `gimbal_v3|uart`
CTest targets pass.

## Takeover state

The task was taken over at baseline `f311cde31bc6d24b5e86d99f92f113a6709c14ed` with these
uncommitted files left by the interrupted implementer:

- `io/gimbal_v3_link.hpp`
- `io/gimbal_v3_link.cpp`
- `tests/test_gimbal_v3_link_pty.cpp`
- `io/CMakeLists.txt`
- `tests/CMakeLists.txt`

They were treated as untrusted partial work and reviewed line by line. At takeover, the target was
already present, so the brief's original “class absent” compile RED could no longer be reproduced
truthfully:

```text
$ cmake --build build-v3 --target test_gimbal_v3_link_pty -j2
[100%] Built target test_gimbal_v3_link_pty
```

The inherited test binary also passed its three existing tests, and the initial focused CTest run
passed 9/9. Additional behavior-first tests were therefore added to expose gaps before changing
production code.

## Implementation

### Serial ownership and I/O

- Opens exactly one owned slave/device FD with `O_NONBLOCK`, configures raw termios, and starts one
  reader thread.
- Uses a construction-time FD guard, so every constructor exception (including thread creation
  failure) closes the opened device; the destructor stops and joins the reader before closing it.
- Serializes reference and sync writes through one TX mutex.
- Completes partial/non-blocking writes until a 100 ms deadline, retrying `EINTR` and waiting with
  `poll(POLLOUT)` after `EAGAIN/EWOULDBLOCK`.
- Records bytes only after a full successful write. Failed writes do not increment the reference
  sequence or replace the last successful byte log.
- Recognizes `POLLERR`, `POLLHUP`, and `POLLNVAL`, records one read-side disconnect, and exits the
  reader instead of spinning on a dead FD.
- Feeds all received bytes into the allocation-free shared C parser; no local framing or legacy
  fallback exists.

### Clock synchronization

- Sends ten initial sync requests at a 100 ms cadence, then uses a one-second steady cadence.
- Tracks bounded pending `(sync_id, t1)` pairs and rejects unmatched/duplicate responses.
- Supplies the matched four timestamps to `ClockSyncEstimator`.
- Keeps freshness and mapping separate: `valid(vision_now_us)` controls `TIME_SYNC_VALID`, while
  `vision_to_ec(image_time)` maps the actual (possibly earlier) image sample.

### State history and telemetry

- Decodes state and telemetry through `protocol/gimbal_v3`, which delegates wire handling to the
  shared codec.
- Applies modular 16-bit sequence ordering. CRC-invalid, duplicate, and stale/reordered state
  frames change counters only and cannot update state history.
- Converts state header `sender_time_us` from EC to vision time using the inverse signed offset,
  preserving uint32 modular behavior for positive and negative offsets.
- Stores decoded quaternion, yaw, pitch-down, rates, epoch, mapped sample time, and receive time in
  one state sample, with a bounded 256-sample history.
- Refuses pose lookup when the latest valid state receive time is 100 ms old, when the query is not
  bracketed, or when the bracket crosses `pose_epoch`.
- Uses quaternion SLERP, linear pitch/rate interpolation, and shortest-arc yaw interpolation with
  final principal-range normalization.
- Publishes coherent `latest_state`, `latest_telemetry`, `state_fresh`, clock validity, and parser/
  transport counters under their corresponding mutexes.

### Reference transmission

- Enforces a 10 ms minimum interval (100 Hz maximum).
- Recomputes `TIME_SYNC_VALID` and the EC reference timestamp at send time.
- Preserves caller-provided velocity and acceleration validity bits; non-zero derivative values do
  not create validity.
- Uses independent reference and sync sequence counters.
- Saves the exact encoded bytes and sequence only after the entire reference frame reaches the FD.

## TDD and takeover RED evidence

The inherited tests were first run unchanged and passed, so each missing behavior below received a
new real-PTY test and an observed RED before its production fix.

### RED 1: stale state history remained queryable

```text
GimbalV3LinkPtyTest.RejectsPoseLookupAfterStateHistoryExpires
Value of: link_->pose_at(query_time).has_value()
  Actual: true
Expected: false
```

Root cause: `state_fresh()` had a receive-age gate, but `pose_at()` never applied it. The minimal
fix applies the same 100 ms gate while holding the state mutex.

### RED 2: yaw interpolation escaped the principal range

```text
GimbalV3LinkPtyTest.NormalizesYawWhileInterpolatingAcrossPiBoundary
pose->yaw_rad evaluates to 3.1473868937070435
expected -3.1358 (difference 6.2831868937070432)
```

Root cause: the delta selected the correct shortest arc, but the interpolated result was not
normalized. The fix applies a final `remainder(..., 2*pi)`.

### RED 3: invalid baud leaked the opened PTY FD

```text
GimbalV3LinkResourceTest.UnsupportedBaudDoesNotLeakOpenedDevice
open_fd_count() = 7
before = 6
```

Root cause: baud validation happened after `open()`. Validation now precedes the open, and a scoped
construction guard protects every later exception path.

### RED 4: peer hangup caused an unreported busy poll loop

```text
GimbalV3LinkPtyTest.FailedWriteDoesNotAdvanceReferenceLogOrSequence
wait_until([&] { return link_->counters().read_errors == 1; }, 100ms)
  Actual: false
Expected: true
```

Root cause: the reader checked only `POLLIN`. It now records and exits on
`POLLERR|POLLHUP|POLLNVAL` while leaving FD closure to the owner.

After every fix, its focused test and then the full PTY binary were rerun before continuing.

## GREEN verification

### PTY target and behavior suite

```text
$ cmake --build build-v3 --target test_gimbal_v3_link_pty -j2
[100%] Built target test_gimbal_v3_link_pty

$ ./build-v3/tests/test_gimbal_v3_link_pty --gtest_color=no
[==========] Running 14 tests from 2 test suites.
[  PASSED  ] 14 tests.
```

The tests use real `openpty(3)` endpoints and cover reference/sync/state end-to-end traffic,
fragmented reads, 10-request initial sync cadence, fresh delayed-image mapping, positive and
negative offsets, sequence wrap, duplicate/reordered/CRC rejection, epoch boundaries, state
expiry, SLERP/yaw interpolation, telemetry, 100 Hz rate limiting, exact successful TX logging,
kernel PTY backpressure (`EAGAIN -> poll -> full write`), hangup handling, and FD closure.

### Required focused regression

```text
$ ctest --test-dir build-v3 -R 'gimbal_v3|uart' --output-on-failure
100% tests passed, 0 tests failed out of 9
Total Test time (real) = 4.74 sec
```

### Required all-target build

```text
$ cmake --build build-v3 -j2
[ 63%] Built target test_gimbal_v3_link_pty
...
/usr/bin/ld: /lib/libgdal.so.30: undefined reference to `curl_easy_getinfo@CURL_OPENSSL_4'
/usr/bin/ld: /lib/x86_64-linux-gnu/libnetcdf.so.19: undefined reference to
`curl_global_init@CURL_OPENSSL_4'
collect2: error: ld returned 1 exit status
gmake[2]: *** [src/CMakeFiles/sf2_calib_capture.dir/build.make:112: sf2_calib_capture] Error 1
```

This is the pre-existing host GDAL/netCDF versus Conda libcurl ABI conflict already recorded during
Task 1. It is unrelated to Task 5 and was not hidden or modified.

## Files

- Added `io/gimbal_v3_link.hpp`
- Added `io/gimbal_v3_link.cpp`
- Added `tests/test_gimbal_v3_link_pty.cpp`
- Updated `io/CMakeLists.txt`
- Updated `tests/CMakeLists.txt`
- Added this report

No v2 or firmware files were changed.

## Self-review

- Re-read the task brief and checked every produced interface and required cadence/sequence/history
  behavior against the implementation and PTY assertions.
- Confirmed wire framing is exclusively in the shared codec/parser and that no legacy fallback or
  silent protocol selection exists.
- Checked lock order: no path acquires another functional mutex while holding `counters_mutex_`,
  and the reader's state/sync nesting has no inverse path.
- Checked that invalid frames and failed writes cannot advance the corresponding accepted state or
  reference sequence.
- Checked constructor, normal destructor, write backpressure, peer hangup, and failed-write FD
  paths with real PTYs.
- `git diff --check` is clean.

## Concerns

- The all-target visual build remains blocked by the inherited GDAL/netCDF/libcurl ABI mismatch;
  focused Task 5 and UART regression targets are green.
- A peer hangup stops the reader permanently. The current class has no reconnect contract, so the
  owner must destroy and recreate the link after a device disconnect.
- Hardware UART timing and disconnect behavior still require later bench/live acceptance tasks;
  this task intentionally verifies the POSIX transport boundary with PTYs.

## Fix round 1/5

### Important findings addressed

1. Reference rate limiting now samples `steady_clock` only after acquiring the TX mutex and updates
   `last_reference_tx_` at the successful full-write completion time. A write delayed by PTY
   backpressure can no longer make the next immediate call appear more than 10 ms old.
2. `write_full_locked()` now uses one absolute 100 ms deadline for the complete write operation.
   Every write retry checks that deadline. The `poll(POLLOUT)` loop recomputes a ceiling-rounded
   remaining timeout against the same deadline after every `EINTR`, retries interrupted polls,
   and rejects `POLLERR`, `POLLHUP`, and `POLLNVAL` before attempting another write.

No production-only cleanup, signal, or syscall-injection API was added. EINTR is exercised at the
real POSIX boundary by filling a PTY output queue and directing a non-restarting signal specifically
to the thread blocked inside `send()`.

### TDD RED: completion-relative rate limit

The existing real-PTY backpressure test was first extended to send again immediately after the
blocked first frame completed. Before the production change:

```text
GimbalV3LinkPtyTest.CompletesNonBlockingWriteAfterPtyBackpressureClears
Value of: link_->send(reference, vision_now_us())
  Actual: true
Expected: false
reference_frames: 2, expected 1
rate_limited_references: 0, expected 1
```

After moving the check under the TX lock and storing the full-write completion timestamp, the same
focused test passed in 30 ms.

### TDD RED: poll EINTR recovery and bounded deadline

Two tests were added before changing `write_full_locked()`:

```text
GimbalV3LinkPtyTest.RetriesPollInterruptedBySignalAndCompletesWrite
Value of: sent
  Actual: false
Expected: true

GimbalV3LinkPtyTest.RepeatedPollInterruptionsDoNotExtendWriteDeadline
Expected: elapsed >= 70ms
Actual: 2316422ns
```

The first test sends one `SIGUSR1`, then drains the PTY and requires the reference frame to complete.
The second sends `SIGUSR1` every 2 ms without draining and requires failure near the original 100 ms
deadline rather than either immediate failure or unbounded retries.

After the fix:

```text
[ RUN      ] GimbalV3LinkPtyTest.RetriesPollInterruptedBySignalAndCompletesWrite
[       OK ] ... (30 ms)
[ RUN      ] GimbalV3LinkPtyTest.RepeatedPollInterruptionsDoNotExtendWriteDeadline
[       OK ] ... (101 ms)
[  PASSED  ] 2 tests.
```

### Fix-round GREEN verification

```text
$ cmake --build build-v3 --target test_gimbal_v3_link_pty -j2
[100%] Built target test_gimbal_v3_link_pty

$ ./build-v3/tests/test_gimbal_v3_link_pty --gtest_color=no
[==========] Running 16 tests from 2 test suites.
[  PASSED  ] 16 tests.

$ ctest --test-dir build-v3 -R 'gimbal_v3|uart' --output-on-failure
100% tests passed, 0 tests failed out of 9
Total Test time (real) = 4.87 sec
```

The previously recorded all-target GDAL/netCDF/libcurl ABI concern is unchanged.

### Final-verification race corrected

The first commit-gate CTest run exposed an existing weak wait condition in the end-to-end test:

```text
test_gimbal_v3_link_pty: 15/16 passed
TransmitsReferenceThenInterpolatesSynchronizedState:
Value of: pose.has_value()
  Actual: false
Expected: true
CTest: 8/9 passed
```

The test waited only for `latest_state()`, which becomes true after the first state frame, then
queried interpolation before the second bracketing frame was necessarily processed. The wait now
observes the actual completion condition, `pose_at(image_time).has_value()`. This is separate from
the deferred coalesced-tail helper and non-identity SLERP review minors; neither deferred item was
changed in this fix round.

Fresh evidence after the condition-based wait change:

```text
$ ./build-v3/tests/test_gimbal_v3_link_pty \
    --gtest_filter=GimbalV3LinkPtyTest.TransmitsReferenceThenInterpolatesSynchronizedState \
    --gtest_repeat=10 --gtest_color=no
[  PASSED  ] 1 test.  # each of 10 iterations

$ ./build-v3/tests/test_gimbal_v3_link_pty --gtest_color=no
[  PASSED  ] 16 tests.

$ ctest --test-dir build-v3 -R 'gimbal_v3|uart' --output-on-failure
100% tests passed, 0 tests failed out of 9
Total Test time (real) = 4.87 sec
```
