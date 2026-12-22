# CAAPP — Phase 1: Tracking Telemetry and Recording

**Date:** 2026-12-22<br>
**Source baseline:** `72b33f84fe6d625a867eecb95d1e7d94348cf753` on `research/context-aware-arm-pose-predictor-phase0`<br>
**Scope:** Opt-in telemetry and offline inspection for the PVR tracking path. No predictor or pose transformation was implemented.

## 1. Summary

Added an opt-in recorder around the PVR session and Dream Air tracking paths. It captures the PVR HMD/hand state and the actual outgoing SteamVR pose fields, plus separate input and lifecycle records. Samples are enqueued to a fixed-size bounded queue; a worker thread performs file I/O.

The tracking validity logic and all submitted pose/input/haptic values remain unchanged. The recorder is disabled unless `CAAPP_TELEMETRY` is enabled before the PVR session is created.

## 2. Source files

- `CustomHeadsetOpenVR/src/Telemetry/TelemetryRecorder.h` — packed versioned payload definitions and recorder API.
- `CustomHeadsetOpenVR/src/Telemetry/TelemetryRecorder.cpp` — opt-in session file, bounded queue, writer thread, dropped counters, QPC timing, pose copy helpers.
- `CustomHeadsetOpenVR/src/Helpers/PimaxCommon.cpp` — PVR session start/termination events and recorder activation/shutdown.
- `CustomHeadsetOpenVR/src/Headsets/PimaxSlam.cpp` — query/lock timing, PVR HMD/controller snapshots, outgoing `DriverPose_t` capture, controller/input/lifecycle samples.
- `CustomHeadsetOpenVR/CustomHeadsetOpenVR.vcxproj` — adds the recorder source/header to the driver project.
- `research/context-aware-arm-pose-predictor/tools/inspect_caapp_recording.py` — streaming v1 reader, JSON metrics, tracking and input CSV export.
- `research/context-aware-arm-pose-predictor/tests/test_inspect_caapp_recording.py` — synthetic reader/layout, timing, association, truncation, and CSV tests.
- `research/context-aware-arm-pose-predictor/tests/TelemetryRecorderStressTest.cpp` — standalone concurrent-producer/file-writer stress harness; not part of the driver build.

`PHASE-0-ARCHITECTURE-AUDIT.md` was retained with only local profile paths redacted for external review; its findings are unchanged.

## 3. Recording architecture and threading

- Recording is opt-in. If `CAAPP_TELEMETRY` is unset, empty, `0`, or otherwise false, no file or worker thread is created. Accepted true values are `1`, `true`, `yes`, and `on` (case-insensitive). The environment is read when a PVR session is created; restart the driver/runtime to change it.
- The preallocated queue has 8,192 fixed-size slots (about 10 MB). Producer submission uses `try_lock`, fixed-size copying, QPC timing, and a wake event; it never waits for the writer or performs disk I/O. Queue contention/full conditions drop the record and increment the corresponding tracking-sample or other-record counter.
- Tracking, PVR background/input, and lifecycle producers share the queue safely. A monotonically increasing record sequence reflects accepted enqueue order; tracking samples also have a producer-local sequential sample ID. Dropped tracking samples therefore appear as gaps in sample IDs.
- One worker drains records and writes the file. On orderly PVR-session termination it drains the queue, writes a footer/counters, and marks the header complete. A crash or interrupted final record leaves the header incomplete; the reader preserves complete records preceding a partial tail and reports it as truncated.
- No camera images are recorded. No synchronous formatting, dynamic queue growth, or disk writes occur on the high-frequency tracking thread.

## 4. Binary format v1

Files use the `.caapp` extension and little-endian encoding. The 96-byte header contains the `CAAPPTLM` magic, format/version and endian markers, header/record sizes, session identifier, QPC frequency/start, UTC start time, completion state, record count, and drop counters. Each 24-byte record header has a type, total record size, accepted-record sequence, and QPC timestamp.

Record payloads are fixed-layout and compiler-checked with `static_assert`:

| Record | Payload bytes | Contents |
|---|---:|---|
| Tracking | 1,228 | Sample ID; QPC/PVR query timing and result; HMD and left/right PVR pose data; outgoing SteamVR pose, validity/result, transforms, device indices/roles and connection/registration states. |
| Input | 56 | Separate QPC and PVR timestamps, role/device index, trigger, grip, joystick, and raw button/touch masks. |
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

## 9. Build and tests

- Release x64 solution build succeeded with Visual Studio MSBuild 18.12.3 using `/p:SkipPostBuild=true`; the driver DLL was produced in the repository’s `output` tree. The final incremental build had no warnings/errors; an earlier compile reported three C4244 warnings in existing, unrelated `PimaxCommon.cpp` wide/narrow string conversions. The post-build SteamVR copy/install step was skipped; no active Pimax/SteamVR installation was modified.
- Compile-time assertions validated the v1 C++ structure sizes during the successful build.
- The standalone recorder stress harness compiled and passed without loading the driver or SteamVR. Eight producers attempted 100,000 tracking records; 7,829 were written and 92,171 were dropped without blocking/corrupting the recording. The harness validated strict accepted-record sequence ordering, record sizes, clean completion, and matching header/footer counts, then removed its temporary recording. Recorded queue-submission timing averaged `0.454 µs`, with a `174.5 µs` maximum under synthetic contention; these are not live tracking-thread measurements. Drops can be due to producer lock contention or queue capacity, and the capacity-full path was not isolated from contention in this run.
- Python synthetic tests were added but could not be executed: no Python runtime is installed (`python` resolves to the Microsoft Store alias and exits 9009). No dependency was installed.
- No live driver/session was started, so no actual PVR tracking-loop frequency/timing or headset-derived recording was measured. The Python offline reader tests and round-trip through that reader remain unverified in this environment; the standalone harness validated the C++ writer/file contract.

## 10. Pre-implementation check limitation

The requested baseline build was not run before the first source edit. An earlier progress note incorrectly described a baseline compilation and post-build `XCOPY` failure; that statement was inaccurate. The successful build above validates the final modified source only and is not evidence of a separate pristine pre-change baseline build. This ordering requirement remains unverified.

The CAAPP worktree remains based on the authorized `main` commit; the independent pose-stabilization feature was not merged, cherry-picked, or used as a prerequisite. No Phase 2 work was started.