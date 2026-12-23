# CAAPP — Phase 1: Tracking Telemetry and Recording

**Date:** 2026-12-23<br>
**Source baseline:** `72b33f84fe6d625a867eecb95d1e7d94348cf753` on `research/context-aware-arm-pose-predictor-phase0`<br>
**Scope:** Opt-in telemetry and offline inspection for the PVR tracking path. No predictor or pose transformation was implemented.

## 1. Summary

Phase 1.1 hardens the opt-in recorder around the PVR session and Dream Air tracking paths. It adds producer admission/shutdown synchronization, version-2 input-query results while retaining version-1 reader compatibility, tracking-eligibility-aware analytics, defensive parsing, and explicit PVR worker joining. The original PVR HMD/hand snapshots and outgoing SteamVR pose fields remain recorded without transformation.

The tracking validity logic and all submitted pose/input/haptic values remain unchanged. The recorder is disabled unless `CAAPP_TELEMETRY` is enabled before the PVR session is created.

## 2. Source files

- `CustomHeadsetOpenVR/src/Telemetry/TelemetryRecorder.h` — packed versioned payload definitions and recorder API.
- `CustomHeadsetOpenVR/src/Telemetry/TelemetryRecorder.cpp` — opt-in session file, bounded queue, writer thread, dropped counters, QPC timing, pose copy helpers.
- `CustomHeadsetOpenVR/src/Driver/DeviceProvider.cpp` — stops and joins the PVR worker during provider cleanup.
- `CustomHeadsetOpenVR/src/Helpers/PimaxCommon.cpp` — PVR session start/termination events and recorder activation/shutdown.
- `CustomHeadsetOpenVR/src/Helpers/PimaxCommon.h` — declares explicit PVR worker shutdown and thread-shutdown hooks.
- `CustomHeadsetOpenVR/src/Headsets/PimaxSlam.cpp` — query/lock timing, PVR HMD/controller snapshots, outgoing `DriverPose_t` capture, controller/input/lifecycle samples.
- `CustomHeadsetOpenVR/src/Headsets/PimaxSlam.h` — tracks the controller tracking thread for synchronized shutdown.
- `CustomHeadsetOpenVR/CustomHeadsetOpenVR.vcxproj` — adds the recorder source/header to the driver project.
- `research/context-aware-arm-pose-predictor/tools/inspect_caapp_recording.py` — streaming v1/v2 reader, JSON metrics, tracking and input CSV export.
- `research/context-aware-arm-pose-predictor/tests/test_inspect_caapp_recording.py` — synthetic reader/layout, timing, association, truncation, and CSV tests.
- `research/context-aware-arm-pose-predictor/tests/TelemetryRecorderStressTest.cpp` — standalone deterministic concurrency, shutdown, queue, and serialization stress harness; not part of the driver build.

`PHASE-0-ARCHITECTURE-AUDIT.md` was retained with only local profile paths redacted for external review; its findings are unchanged.

## 3. Recording architecture and threading

- Recording is opt-in. If `CAAPP_TELEMETRY` is unset, empty, `0`, or otherwise false, no file or worker thread is created. Accepted true values are `1`, `true`, `yes`, and `on` (case-insensitive). The environment is read when a PVR session is created; restart the driver/runtime to change it.
- The preallocated queue has 8,192 fixed-size slots (about 10 MB). Producer submission uses `try_lock`, fixed-size copying, QPC timing, and a wake event; it never waits for the writer or performs disk I/O. Queue contention/full conditions drop the record and increment the corresponding tracking-sample or other-record counter.
- Tracking, PVR background/input, and lifecycle producers share the queue safely. A monotonically increasing record sequence reflects accepted enqueue order; tracking sample IDs are allocated for each telemetry-enabled tracking sample before queue submission, so dropped samples consume IDs and leave visible gaps.
- One worker drains records and writes the file. Stop closes producer admission and waits for every previously admitted submission and its accounting to complete before signaling the writer to drain, write the footer/counters, and mark the header complete. A crash or interrupted final record leaves the header incomplete; the reader preserves complete records preceding a partial tail and reports it as truncated.
- No camera images are recorded. No synchronous formatting, dynamic queue growth, or disk writes occur on the high-frequency tracking thread.

## 4. Binary format and compatibility

Files use the `.caapp` extension and little-endian encoding. The 96-byte header contains the `CAAPPTLM` magic, format/version and endian markers, header/record sizes, session identifier, QPC frequency/start, UTC start time, completion state, record count, and drop counters. Each 24-byte record header has a type, total record size, accepted-record sequence, and QPC timestamp.

Record payloads are fixed-layout and compiler-checked with `static_assert`:

| Record | Payload bytes | Contents |
|---|---:|---|
| Tracking | 1,228 | Sample ID; QPC/PVR query timing and result; HMD and left/right PVR pose data; outgoing SteamVR pose, validity/result, transforms, device indices/roles and connection/registration states. |
| Input | v1: 56; v2: 60 | Separate QPC and PVR timestamps, role/device index, trigger, grip, joystick, raw button/touch masks; v2 appends the input-query result. |
| Lifecycle | 32 | Event ID, role/device index, result/status bits, and PVR timestamp where available. |
| Footer | 24 | Written-record count and tracking/other drop counts. |

PVR quaternion values are stored as `x,y,z,w`; SteamVR quaternion values are stored as `w,x,y,z`. PVR pose data includes position, orientation, linear/angular velocity and acceleration, original `TimeInSeconds`, and the complete unmasked `StatusFlags`. SteamVR data includes the actual submitted pose’s position, orientation, velocities/accelerations, `poseTimeOffset`, `poseIsValid`, `result`, drift/head-model flags, connection state, and world-from-driver/driver-from-head transforms.

## 5. Timestamp and SDK findings

- The pinned PVR header documents `pvr_getTimeSeconds` as current time in seconds. `pvrPoseStatef.TimeInSeconds` is the absolute PVR time the pose refers to, and `pvr_getTrackingState` takes an absolute PVR time and returns a `pvrResult`.
- The PVR status bits defined in the pinned headers are orientation tracked (`0x0001`) and position tracked (`0x0002`). Both are recorded raw for every pose. The HMD lifecycle transition uses both bits together only to label full tracking; it does not affect pose submission or validity.
- The tracking sample’s QPC timestamp is the QPC query-start time. QPC frequency is stored in each tracking/input sample and in the file header. Lock wait, query start/completion/duration, and query-start-to-query-start update interval are recorded in QPC ticks.
- PVR `TimeInSeconds`, input `TimeInSeconds`, QPC, and OpenVR timestamps are kept as separate clock domains. No conversion or synchronization is assumed; paired query-time values are available for offline alignment. Input samples originate from the separate PVR background path and are not represented as synchronized to tracking queries.
- The OpenVR header defines `poseTimeOffset` relative to the `TrackedDevicePoseUpdated` call. It is recorded unchanged along with the actual outgoing pose fields.
- No raw controller IMU measurement API or tracking-confidence field was found in the pinned PVR headers. The `Imu` tracking-style enum is metadata, not a sensor sample API. Rendering-layer `SensorSampleTime` fields do not provide controller IMU measurements. Runtime-specific extensions remain unknown.

## 6. Non-transforming guarantee and lifecycle coverage

The PVR query result is captured only when recording is active; when disabled the original query call remains in its existing path. When enabled, telemetry copies the PVR state and the completed `DriverPose_t` immediately before the existing host submissions. It does not write into either pose. Controller latched `isConnected` behavior, `poseIsValid`, `result`, pose timestamps, HMD behavior, input component updates, and haptics were not changed.

Recorded lifecycle events include recorder start/stop, PVR session create/terminate, controller registration result, controller connected/disconnected/reconnected state, first controller tracking acquisition, HMD full-tracking loss/regain transitions, and recentering. Controller connection events reflect the PVR controller-type presence; per-sample SteamVR connection/validity is recorded separately.

## 7. Offline inspection

Run the reader after a recording is complete:

```text
python research\context-aware-arm-pose-predictor\tools\inspect_caapp_recording.py <recording.caapp> --csv <tracking.csv> --inputs-csv <inputs.csv>
```

The JSON summary reports overall and per-device update intervals/frequency/jitter, connected-controller intervals, PVR and SteamVR timestamp offsets, PVR-to-SteamVR position/rotation differences, PVR status changes, outgoing invalid-pose counts, query duration, PVR-lock wait, recorder queue submission time, lifecycle events, dropped samples/records, completion, and partial-tail state. The tracking CSV contains HMD/left/right pose series and the input CSV remains separate.

## 8. Enablement and output location

Set `CAAPP_TELEMETRY=1` in the environment inherited by the process that loads the driver, before its PVR session is created. Optionally set `CAAPP_TELEMETRY_DIR` to choose an output directory. By default, completed and incomplete recordings are written to:

```text
%LOCALAPPDATA%\CustomHeadsetOpenVR\CAAPPRecordings
```

The driver logs the chosen file path when recording starts. No sample recording is included: producing one would require running the modified driver against the PVR runtime, which was not done.

## 9. Original Phase 1 build and tests (historical)

- Release x64 solution build succeeded with Visual Studio MSBuild 18.12.3 using `/p:SkipPostBuild=true`; the driver DLL was produced in the repository’s `output` tree. The final incremental build had no warnings/errors; an earlier compile reported three C4244 warnings in existing, unrelated `PimaxCommon.cpp` wide/narrow string conversions. The post-build SteamVR copy/install step was skipped; no active Pimax/SteamVR installation was modified.
- Compile-time assertions validated the v1 C++ structure sizes during the successful build.
- The standalone recorder stress harness compiled and passed without loading the driver or SteamVR. Eight producers attempted 100,000 tracking records; 7,829 were written and 92,171 were dropped without blocking/corrupting the recording. The harness validated strict accepted-record sequence ordering, record sizes, clean completion, and matching header/footer counts, then removed its temporary recording. Recorded queue-submission timing averaged `0.454 µs`, with a `174.5 µs` maximum under synthetic contention; these are not live tracking-thread measurements. Drops can be due to producer lock contention or queue capacity, and the capacity-full path was not isolated from contention in this run.
- Python synthetic tests were added but could not be executed: `python` and `python3` resolve to Microsoft Store aliases and exit 9009; no `py` launcher or executable was found in the inspected Python 3.14 or project locations. No dependency was installed.
- No live driver/session was started, so no actual PVR tracking-loop frequency/timing or headset-derived recording was measured. The Python offline reader tests and round-trip through that reader remain unverified in this environment; the standalone harness validated the C++ writer/file contract.

## 10. Pre-implementation check limitation

The requested baseline build was not run before the first source edit. An earlier progress note incorrectly described a baseline compilation and post-build `XCOPY` failure; that statement was inaccurate. The successful build above validates the final modified source only and is not evidence of a separate pristine pre-change baseline build. This ordering requirement remains unverified.

The CAAPP worktree remains based on the authorized `main` commit; the independent pose-stabilization feature was not merged, cherry-picked, or used as a prerequisite. No Phase 2 work was started.

## 11. Phase 1.1 integrity hardening

### Producer admission and shutdown

The recorder retains the fixed-capacity queue, non-blocking producer `try_lock`, and dedicated writer. Submission state is a single 64-bit atomic word: bit 63 closes admission, bits 32–62 hold a monotonically increasing session generation, and bits 0–31 count in-flight submissions. `CaptureSessionToken` snapshots the active generation; a producer enters only through a compare/exchange that observes an open gate with the same generation. Generation exhaustion disables a later recording rather than reusing a token.

After entry, a submission has one outcome. Under the queue mutex it either publishes one complete slot and receives the next FIFO record sequence, or increments exactly one appropriate drop counter (including failed try-lock and full/oversized cases). Drop-counter updates happen before the submission guard releases its in-flight count. The writer copies queue slots under the same mutex, so it cannot observe or modify an incompletely published payload.

Stop atomically closes admission, waits until the in-flight count reaches zero, then appends the internal stop lifecycle record (or accounts for its capacity drop), requests writer shutdown, and joins the writer. Only after the writer drains and finalizes does Stop release the file/queue state. Start/Stop calls are serialized, and Start resets counters/generation state only after the prior writer has joined. A stale token used after shutdown or after a later Start is rejected without touching either session's records or counters. Submissions that never enter the active session are intentionally not counted in that session's drop totals. The release/acquire gate handoff makes each admitted producer's final accounting visible before the writer snapshots counters.

### Format versions and input results

The writer now emits format version 2. Tracking, lifecycle, record-header, file-header, and footer layouts are unchanged. The packed v2 input payload is 60 bytes: it appends the original signed 32-bit `pvr_getInputState` result after the unchanged 56-byte v1 input layout. C++ compile-time assertions cover the v2 input and footer sizes. The Python reader selects the exact input size from the file version; v1 input results decode as unknown (`None`), never assumed successful. Both versions use the same fixed 1,252-byte maximum record size.

### Analytics eligibility and parser validation

`pvr_success` from the pinned SDK is the success value (zero). A failed tracking query is excluded from pose-difference and timestamp-offset statistics, but still contributes to QPC update/query/lock/recorder timing. Position and orientation are independently eligible only when the query succeeded and the corresponding PVR status bit is present. The pose-difference metrics additionally require outgoing SteamVR `poseIsValid`; PVR discovery connection, driver connection, SteamVR `deviceIsConnected`, and SteamVR tracking result remain separate reported fields/counters and are not collapsed into the PVR tracking flags. PVR timestamp offsets require a successful query and finite PVR pose/query timestamps and calculated offset; SteamVR offset statistics require a successful query, outgoing `poseIsValid`, and finite raw/converted offsets. Raw pose timestamps and SteamVR offsets remain available in CSV, while unavailable derived values are blank. `RunningStats` rejects non-finite values and exposes an `invalid_value_count`; position comparisons validate input/delta coordinates and use `math.hypot` for overflow-resistant magnitudes.

Before reading a payload, the parser validates the version, completion byte, exact version-1 maximum size, known record type, and exact type/version-specific record size. Tracking/input QPC frequencies must be positive and equal the file frequency; guaranteed QPC endpoints/durations and record timestamps are checked. Record sequences must start at zero and be contiguous; the footer sequence/count must match data records. Finalized header/footer record and drop counters must agree. An incomplete file with a valid footer and an unfinalized initial header remains accepted for crash recovery. PVR timestamps and OpenVR offsets are not compared to QPC or each other without a documented clock mapping.

### Worker lifetime and disconnect contract

The PVR worker is a stored joinable thread with an atomic stop request. OpenVR documents that provider `Cleanup()` runs after `Deactivate()` has been called on every registered device. The project's `ShimTrackedDeviceDriver::Deactivate()` forwards to `BaseHeadsetShim::PosTrackedDeviceDeactivate()`, which sets the device inactive and calls `SubDeactivate()`; `PimaxSlamDriver::SubDeactivate()` joins the tracking and eye-tracking threads. `CustomHeadsetDeviceProvider::Cleanup()` then requests worker termination and joins it. The shared idempotent resource-shutdown path also stops dependent threads, acquires the exclusive PVR lock, records `PvrSessionTerminated` while the session and recorder are available, finalizes telemetry, destroys the session if present, shuts down the environment if present, and clears global handles/PVR connection state. The same path handles PVR session loss and the PVR thread's non-Pimax exit; provider cleanup may safely invoke it again. Tracking and eye-tracking starts are serialized against shutdown so neither can restart after the shutdown gate closes. Forced process termination remains outside this guarantee. No tracking validity or pose transformation behavior was changed.

Lifecycle records represent connection/disconnection transitions; they do not promise to capture every individual `TrackedDevicePoseUpdated` call. The tracking-loop PVR sample and corresponding outgoing SteamVR pose are sampled together. The separate default invalid pose submitted during controller disconnection is not separately serialized.

### Phase 1.1 verification

- Release x64 solution build: **passed** with MSBuild `18.12.3.55912`, `/p:SkipPostBuild=true`. The final solution build completed without errors; it emitted three existing C4244 conversions at `PimaxCommon.cpp:272,279,329` and three narrowing-conversion warnings at `HidModifier.cpp:455,510,520`. The driver was not installed or copied to an active runtime.
- Standalone x64 `TelemetryRecorderStressTest`: **compiled and passed**. Eight producers attempted 40,000 tracking samples; the final run accepted 7,484 and counted 32,516 drops. Mean accepted queue-submission time was `0.418185 µs`, with a `16.4 µs` maximum under synthetic contention. Deterministic cases verified queue saturation, shutdown accounting, producer admission barrier, stale-session rejection, v2 input result `5`, and the sample-ID gap after a dropped tracking sample. These contention measurements are not representative live tracking benchmarks.
- Complete Python unittest suite: **not run**. `python.exe` resolves to the Microsoft Store alias and exits `9009`; no `py` launcher is available, and the local `Python314` directory contains only `Lib` with no interpreter executable. No runtime or dependencies were installed. The tests cover v1/v2 input, failed queries, partial tracking flags, invalid SteamVR poses, malformed files/frequencies/counters, non-finite timestamps/positions, extreme finite coordinates, and CSV/JSON eligibility, but their results remain unverified.
- `git diff --check`: passed. No live PVR session or headset recording was produced; shutdown was verified by source inspection and build/stress validation, not a loaded-driver lifecycle run.

### Remaining limitations and readiness

- PVR/QPC/OpenVR clock mapping and `poseTimeOffset` semantics across clock domains remain unresolved; Phase 2 must not treat them as one synchronized timeline without calibration/documentation.
- The concurrent producer/drop rate above is synthetic contention and does not establish a real-world tracking-path bottleneck. A single tracking producer and realistic input/lifecycle benchmark remains outstanding.
- Stop joins the writer and can therefore wait on slow or stalled filesystem I/O; this wait is off the tracking producer path. The stress harness tests queue/writer ordering with a deterministic pause hook, not a real filesystem stall.
- No live PVR timing or recording is available. Do not treat Phase 2 data-readiness as fully verified until runtime data is inspected.
- The independent pose-stabilization branch remains uninvolved; no Phase 2 prediction or tracking-behavior changes were made.