# Context-Aware Arm Pose Predictor (CAAPP)
## Phase 0 — Architecture Audit

**Audit date:** 2026-12-22<br>
**Audited source baseline:** `72b33f84fe6d625a867eecb95d1e7d94348cf753`<br>
**Scope:** Static source/interface audit only. No tracking implementation, build, driver install, or commit was performed.

## 1. Worktree and Git baseline

| Item | Result |
|---|---|
| Repository root | `<original checkout path redacted>` |
| Original branch / HEAD | `main` / `72b33f84fe6d625a867eecb95d1e7d94348cf753` |
| Original tracked status | No tracked modifications detected. Existing untracked paths were `.idea/`, `CustomHeadsetGUI/tests/`, and `package-lock.json`; they were not altered or migrated. |
| Proposed branch conflict | None found: `research/context-aware-arm-pose-predictor-phase0` did not exist. |
| Proposed directory conflict | None found: `<CAAPP worktree path redacted>` did not exist. |
| New worktree | `<CAAPP worktree path redacted>` on `research/context-aware-arm-pose-predictor-phase0`, created from the original committed HEAD. |
| Other worktrees | Pre-existing investigation, candidate, integration, and scratch worktrees were left unchanged. |
| Rider window | Not opened. IDE command discovery was rejected, so no attempt was made to open or alter a Rider project window. |

At audit completion, the intended worktree change is only this report. Final status checks are recorded in Section 13.

## 2. Evidence scope and important limitation

The production project files inspected are from the exact committed baseline above. Unless given as a root-level path, source citations below are relative to `CustomHeadsetOpenVR/src`. The new worktree's submodules are uninitialized (their `git submodule status` entries are prefixed with `-`), including `ThirdParty/pvr` and `ThirdParty/openvr`. The PVR gitlink is pinned at `95c3f84a6ab6d1d7a3858b1dca6f5223c06e91d1`; `.gitmodules` identifies it as `https://github.com/mbucchia/PVR` (`.gitmodules:22-25`). The source conditionally enables PVR support if `PVR.h` is present (`CustomHeadsetOpenVR/src/Config/Config.h:810-817`), includes `PVR.h` and `PVR_API.h` (`CustomHeadsetOpenVR/src/Helpers/PimaxCommon.h:9-12`), and the Visual Studio project adds `ThirdParty\pvr` to its include path (`CustomHeadsetOpenVR/CustomHeadsetOpenVR.vcxproj:149-169`).

Pimax's public Native PC XR SDK documentation was also consulted. It describes `PVR_API.h`, session setup, `pvr_getTrackingState` for head/controller pose at a requested time, and `pvr_getInputState` for controller inputs, but does not document raw controller IMU access, camera capture timestamps, exposure, or tracking-confidence semantics. The pinned SDK's remote tree and `PVR_API.h` were queried, but the available text view truncated the header; the full pinned header was not locally inspectable. Therefore, capabilities not used by this project's source are deliberately classified as **unknown**, not as proven absent from every Pimax runtime/SDK version. See [Pimax Native PC XR SDK](https://developer.pimax.com/document/sdk/native/native-pc-xr-sdk.html).

## 3. Architecture overview

For the Dream Air SLAM path, CustomHeadsetOpenVR is not merely wrapping an already-created Pimax HMD/controller pose source. It creates its own Pimax SLAM HMD device and, when detected, its own left/right controller devices. It obtains their pose and input data from the PVR runtime and publishes pose updates to SteamVR.

```text
Pimax EVO / Pimax Play runtime
  └─ PVR SDK session (PimaxCommon::EnsurePvrSession)
      ├─ PVR tracking thread: pvr_getTrackingState(pvrNow, ...)
      │   ├─ HeadPose ──> HMD DriverPose_t ──> TrackedDevicePoseUpdated
      │   └─ HandPoses[0..1] ──> left/right controller DriverPose_t
      │                              └───────> TrackedDevicePoseUpdated
      ├─ PVR background thread: pvr_getInputState ──> SteamVR input components
      └─ Pimax VST camera API ──> CPU image buffer ──> SteamVR camera block queue

SteamVR IVRServerDriverHost pose hook
  └─ copy submitted DriverPose_t, call HandleDevicePoseUpdated, then forward
     the possibly modified pose to the original host method
```

Device selection/creation is in `CustomHeadsetOpenVR/src/Driver/DeviceProvider.cpp:103-127` and controller setup in `CustomHeadsetOpenVR/src/Headsets/PimaxSlam.cpp:473-510`. Session setup and SLAM-mode checks are in `CustomHeadsetOpenVR/src/Helpers/PimaxCommon.cpp:403-537`.

### Pimax EVO, `driver_aapvr`, and PVR boundaries

- `PimaxCommon` initializes a PVR environment/session and identifies SLAM tracking by the HMD tracking style plus PVR's `no_render`/OpenPort state (`PimaxCommon.cpp:403-465`, `508-517`, `633-646`). This PVR Native PC XR integration is the source used for Dream Air SLAM data.
- `TryPimaxSlamConnect` provides the custom HMD implementation itself through `TrackedDeviceAdded` (`DeviceProvider.cpp:103-127`). The HMD identifies as tracking system `aapvr` (`PimaxSlam.cpp:376-388`). Controllers are separately created by `PimaxCrystalControllerDriver` and use Pimax controller type properties, an Oculus Touch-compatible input profile/components, and `{aapvr}` render-model/icon assets (`PimaxSlam.cpp:21-58`, `88-160`, `480-510`). The controller universe ID is explicitly commented as matching `driver_aapvr` (`PimaxSlam.cpp:18-20`).
- No `driver_aapvr` pose-acquisition implementation or controller-pose API is included in this repository. AAPVR-related code is a Windows loader/blocking workaround: `AAPVRBlocker.h:1-18` explains the behavior; `AAPVRBlocker.cpp:73-99` hooks/block-checks the AAPVR DLL, and `AAPVRShouldBlock` uses PVR `no_render` (`AAPVRBlocker.cpp:249-267`). `DeviceProvider.cpp:81-85` installs those hooks conditionally. This is not a CAAPP data-source interface.
- The separate `PimaxLighthouseShim` modifies properties/components and optionally exposes the Pimax camera component, but leaves the Lighthouse device's underlying pose source external (`CustomHeadsetOpenVR/src/Headsets/PimaxLighthouse.cpp:20-45`, `87-145`). It is not the Dream Air SLAM pose path audited here.
- Pimax's repository README notes that some Dream Air DRM functionality is closed source and discusses the Pimax OpenPort/runtime relationship (`README.md:88-98`). The PVR runtime remains an opaque upstream component from this source audit's perspective.

## 4. Controller pose data-flow and lifecycle

### Pose acquisition and publication

1. `CustomHeadsetDeviceProvider::Init` installs the host hooks and attempts Pimax SLAM device creation (`DeviceProvider.cpp:78-98`). `TryPimaxSlamConnect` checks for a connected/configured SLAM headset and provides `PimaxSlamDriver` as a new HMD (`DeviceProvider.cpp:103-127`).
2. `PimaxSlamDriver::RunFrame` calls `StartPvrTracking` once an active device/session exists (`PimaxSlam.cpp:422-471`, `566-580`).
3. `PvrTrackingThread` uses a waitable timer configured for a 2 ms period (commented as 500 Hz), samples PVR time, and calls `pvr_getTrackingState(GetPvrSession(), pvrNow, &trackingState)` (`PimaxSlam.cpp:582-607`). This is a requested-time tracking-state query, not direct access to camera detections or IMU samples.
4. The same returned `trackingState` supplies `HeadPose` and both entries in `HandPoses`. The HMD is converted to a SteamVR `DriverPose_t` and submitted at `PimaxSlam.cpp:623-652`; the thread then calls `UpdateTrackingState(trackingState.HandPoses[side])` for each existing controller at `PimaxSlam.cpp:654-662`.
5. Controller positions, rotations, velocities, angular velocities, PVR-relative pose timestamp offset, and a coarse tracking result are copied into a SteamVR `DriverPose_t` by `PimaxCrystalControllerDriver::UpdateTrackingState` (`PimaxSlam.cpp:264-306`). The exact controller submission is `VRServerDriverHost()->TrackedDevicePoseUpdated(deviceIndex, pose, sizeof(pose))` at line 306. The same method submits disconnected/out-of-range state at lines 310-316.

### Exact insertion points and SteamVR interception

**Preferred narrow insertion point:** `PimaxCrystalControllerDriver::UpdateTrackingState` in `CustomHeadsetOpenVR/src/Headsets/PimaxSlam.cpp:264-306`, immediately before its line-306 host call. This is where the PVR-produced controller pose becomes the `DriverPose_t` sent to SteamVR. A predictor can retain the original pose and selectively substitute the position/orientation/velocity fields for one role before submission. The HMD has a separate submission block at lines 623-652, so controller-only modification need not touch HMD pose, input components, or haptics.

**Existing common interception point:** `DetourTrackedDevicePoseUpdated005/006` copies the const incoming pose, calls `CustomHeadsetDeviceProvider::HandleDevicePoseUpdated`, then forwards the possibly modified copy to the original host function (`CustomHeadsetOpenVR/src/Driver/Hooking/InterfaceHookInjector.cpp:11-38`). The hooks are installed for `IVRServerDriverHost_005` and `_006` (`InterfaceHookInjector.cpp:63-83`); the callback currently only applies force-tracking settings (`DeviceProvider.cpp:328-336`). This is a real pre-SteamVR modification point, but it is global to all devices. A controller-only filter there must first map device IDs to the custom `PIMAXLEFT`/`PIMAXRIGHT` registrations (`PimaxSlam.cpp:498-500`) and pass all other devices and the HMD through unchanged.

`ITrackedDeviceServerDriver::GetPose()` on the custom controller explicitly says SteamVR does not use it (`PimaxSlam.cpp:176-179`); the operative path is `TrackedDevicePoseUpdated`, not controller `GetPose()`.

### Registration, inputs, haptics, and fallback

- `RunPvrBackground` calls `pvr_getInputState` and checks left/right controller type (`PimaxSlam.cpp:473-510`). When a Pimax Crystal controller type is found, the driver registers its own controller device as `PIMAXLEFT` or `PIMAXRIGHT` (lines 491-500). It maps trigger, grip, joystick, buttons, and touches into SteamVR input components with the PVR input timestamp offset (`PimaxSlam.cpp:204-246`).
- Haptic events are routed back through `pvr_triggerHapticPulse` after matching the event's property container to the controller (`PimaxSlam.cpp:187-201`, `550-558`). The pose-update path is separate from buttons and haptics.
- Original pose fallback is structurally straightforward: keep the unmodified `DriverPose_t` (or its original PVR sample) and submit it when prediction is disabled/unsafe. There is no existing predictor toggle or fallback state yet. A global hook must preserve the untouched pose for every non-target device.

## 5. Existing pose stabilization and prediction

No Dream Air/controller pose-stabilization, smoothing, prediction, or interpolation implementation was found in the inspected tracked driver source. In the PVR tracking path, PVR pose/velocity fields are copied into `DriverPose_t` and submitted (`PimaxSlam.cpp:264-306`, `623-652`); no further CustomHeadsetOpenVR pose filter is applied there. A repository search for stabilization/smoothing/prediction terms found distortion-curve smoothing, not tracking-pose smoothing (`RadialBezierDistortionProfile.cpp:38-56`, `213-219`).

`BaseHeadsetShim::RunFrame` reads raw SteamVR HMD poses for stationary-dimming movement detection (`CustomHeadsetOpenVR/src/Headsets/BaseHeadset.cpp:402-432`); it does not modify HMD or controller poses. `HandleDevicePoseUpdated` only forces tracking validity when configured (`DeviceProvider.cpp:328-336`). Thus there is no in-driver filter to duplicate or chain in this baseline. Any prediction already performed internally by the PVR runtime is upstream and opaque; it must not be mistaken for a CustomHeadsetOpenVR stabilizer.

## 6. Pimax SLAM camera passthrough findings

The passthrough implementation is **not merely a compositor passthrough-layer submission**. `PimaxCamera::TryCreatePassthrough` checks runtime/configuration, VST presence, and permits `pvrVST_FORMAT_NV12` or `pvrVST_FORMAT_RAW8` (`CustomHeadsetOpenVR/src/Helpers/PimaxCamera.cpp:51-75`). `Activate` obtains camera count, resolution, intrinsics, extrinsics, and distortion parameters from PVR (`PimaxCamera.cpp:78-89`), then publishes camera transforms/calibration properties to SteamVR (`PimaxCamera.cpp:104-132`).

| Question | Finding |
|---|---|
| Does it only submit a compositor layer? | No. The driver calls `pvr_getVSTStreamFrame` and copies its `frame.buffer` into CPU-visible buffers (`PimaxCamera.cpp:386-413`). |
| Are individual camera image buffers received? | Yes, in-process in `PimaxCamera::RunFrame`; the PVR frame index is advanced from `frame.frameIdx` (`PimaxCamera.cpp:391-396`). |
| Are grayscale frames CPU-readable? | For `RAW8`, yes: the code copies one byte per pixel into the Y plane and fills the UV plane with neutral 128 (`PimaxCamera.cpp:398-408`). NV12 frames are copied as NV12 (`PimaxCamera.cpp:410-412`). The application code can access the raw PVR `frame.buffer` before/while copying it.
| Can a SteamVR camera-component consumer fetch a frame through `GetVideoStreamFrame()`? | No, not from this implementation: `PimaxCamera::GetVideoStreamFrame()` returns `nullptr` (`PimaxCamera.cpp:274-280`). The driver instead copies the image into the `"/lighthouse/camera/raw_frames"` block queue (`PimaxCamera.cpp:134-153`, `422-450`). |
| Are individual frame timestamps available? | The driver records frame sequence plus QPC-derived monotonic/server ticks and elapsed time at delivery (`PimaxCamera.cpp:415-448`). It does not use a PVR capture timestamp in this code; whether `pvrVSTStreamFrame` or a runtime extension provides one is unknown without the pinned SDK header/runtime contract. Do not equate the QPC delivery timestamp with camera exposure/capture time. |
| Is calibration available? | Yes, through PVR calls for intrinsics, extrinsics, and distortion parameters (`PimaxCamera.cpp:83-89`); values are retained and exposed through SteamVR camera properties and `GetCameraIntrinsics` (`PimaxCamera.cpp:104-132`, `371-383`). |
| Is exposure information/control available? | No exposure value is read. `SetAutoExposure` explicitly returns false as unsupported (`PimaxCamera.cpp:282-285`). Other exposure controls are unknown because the SDK header is not present locally. |

**Conclusion:** the original VST image data is CPU-readable by code inside this driver at the PVR frame acquisition/copy boundary. That is stronger than access to the rendered passthrough image. It is not currently exposed as a `GetVideoStreamFrame()` result to generic camera-component clients, and hardware capture-time semantics are unverified.

## 7. Available tracking data inventory

The table describes what this source path exposes. “Controller” applies to each of `HandPoses[0]` and `[1]` (left/right), not a fused/controller-pair estimate.

| Information | HMD | Each controller | Classification / evidence |
|---|---|---|---|
| Position | `HeadPose.ThePose.Position` copied directly | `HandPoses[side].ThePose.Position` copied directly | Directly accessible (`PimaxSlam.cpp:275-277`, `630-632`). |
| Rotation | `HeadPose.ThePose.Orientation` copied directly | `HandPoses[side].ThePose.Orientation` copied directly | Directly accessible (`PimaxSlam.cpp:278-281`, `633-637`). |
| Linear velocity | `HeadPose.LinearVelocity` copied | `poseState.LinearVelocity` copied | Directly accessible (`PimaxSlam.cpp:283-285`, `638-640`). |
| Angular velocity | `HeadPose.AngularVelocity` copied | `poseState.AngularVelocity` copied | Directly accessible (`PimaxSlam.cpp:286-288`, `642-644`). |
| Linear acceleration | No acceleration field consumed | No acceleration field consumed | Derivable from sampled velocity/position; raw API availability is unknown (PVR headers not populated). |
| Angular acceleration | No acceleration field consumed | No acceleration field consumed | Derivable from sampled angular velocity/orientation; raw API availability is unknown. |
| Tracking validity | Current `StatusFlags` is tested for `pvrStatus_OrientationTracked`; otherwise output remains out-of-range (`PimaxSlam.cpp:627-650`). | `StatusFlags` is used to latch `isConnected` once orientation tracking appears; once latched, current flags are not used to invalidate every subsequent pose (`PimaxSlam.cpp:270-305`). | Coarse validity is indirectly accessible, but the controller mapping is not a reliable per-sample validity signal. Position-tracked semantics are not checked by this code. |
| Tracking quality/confidence | No numeric confidence/quality value is copied | No numeric confidence/quality value is copied | Not exposed in the inspected source. Whether the opaque PVR runtime has a richer metric is unknown. |
| Pose timestamp | `HeadPose.TimeInSeconds - pvrNow` becomes `poseTimeOffset` | `poseState.TimeInSeconds - pvrNow` becomes `poseTimeOffset` | Directly accessible in PVR time domain (`PimaxSlam.cpp:264-266`, `301`, `646`). Capture-time accuracy/meaning should be measured. |
| Controller inputs | HMD system/tap buttons are separately updated (`PimaxSlam.cpp:525-533`) | `pvrInputState` maps trigger/grip/joystick/buttons/touches with `TimeInSeconds` offset (`PimaxSlam.cpp:204-246`) | Directly accessible via a separate input query (`PimaxSlam.cpp:476-479`). |
| Optical observations | No feature/observation-to-pose correspondence exposed | No controller LED/image observations exposed in pose path | Camera image data is accessible separately inside the driver (Section 6); association/synchronization to a particular pose is not implemented. |

### Additional sensor/interface inventory

| Item | Classification | Evidence and qualification |
|---|---|---|
| Raw controller accelerometer | Unknown; no raw sample is read by this source | No accelerometer call/use appears in the driver source. PVR headers are uninitialized locally; cannot prove the full SDK lacks such an API. |
| Raw controller gyroscope | Unknown; no raw sample is read by this source | Same limitation as raw accelerometer. Pose angular velocity is available, but is not equivalent to a raw gyro stream. |
| Controller IMU sample frequency | Unknown | The driver's 2 ms timer is the pose-query/update loop target (`PimaxSlam.cpp:585-589`), not evidence of physical IMU sampling frequency. |
| Raw IMU timestamps | Unknown | No raw IMU stream/timestamp is consumed. Pose `TimeInSeconds` is available as described above. |
| Controller LED/marker geometry | Not exposed by inspected code; SDK-level availability unknown | No marker geometry is referenced in the Pimax SLAM/controller path. Controller render-model origin offsets are not tracking LED calibration (`PimaxSlam.cpp:60-82`, `290-300`). |
| Original camera frames | Directly accessible inside this driver; not through its `GetVideoStreamFrame()` return | PVR frame buffer is CPU-copied at `PimaxCamera.cpp:391-412`; public component accessor returns null at `274-280`. |
| Camera timestamps | Delivery timestamp directly recorded; capture timestamp unknown | QPC capture is at the driver's delivery/copy stage (`PimaxCamera.cpp:415-448`); PVR frame index is used but no acquisition timestamp is read. |
| Camera intrinsics | Directly accessible | `pvr_getVSTCameraIntrinsics` (`PimaxCamera.cpp:83-86`) and SteamVR accessor (`371-383`). |
| Camera extrinsics | Directly accessible | `pvr_getVSTCameraExtrinsics` supplies camera-to-HMD poses (`PimaxCamera.cpp:85-86`), converted/published at `104-114`. |
| Camera distortion | Directly accessible | PVR distortion parameters are fetched at `PimaxCamera.cpp:87-89` and served at `371-383`. |
| Camera exposure | Not exposed by this implementation | `SetAutoExposure` returns false (`PimaxCamera.cpp:282-285`); other exposure controls remain unknown. |
| SLAM tracking confidence | No confidence score exposed in inspected source | Tracking flags and SteamVR tracking result are used; no confidence scalar is propagated (`PimaxSlam.cpp:270-305`, `627-650`). |
| Controller-specific tracking state | Partly accessible | Left/right `HandPoses`, controller-type property, and pose status flags are available (`PimaxSlam.cpp:480-510`, `654-662`); fine-grained optical/prediction state is not represented here. |
| Pimax predicted vs measured pose | Unknown | The driver queries PVR at `pvrNow`, reads pose time and velocities, and forwards the result. No flag labels a pose as measured, extrapolated, degraded, or internally predicted (`PimaxSlam.cpp:600-607`, `623-662`). |

## 8. Threading, timing, coordinates, and lifecycle

### Threads and synchronization

- PVR environment/session management and background calls run from detached `PvrThread`; it runs `RunPvrBackground` for registered instances and sleeps 20 ms after the connected loop (`PimaxCommon.cpp:431-435`, `540-600`). This makes input polling nominally about 50 Hz, subject to runtime work/scheduling; it is not a measured guarantee.
- Pose acquisition/publication is a separate `PvrTrackingThread`, sets `THREAD_PRIORITY_TIME_CRITICAL`, and requests a 2 ms waitable-timer period (`PimaxSlam.cpp:582-607`). This is a target period, not measured delivered frequency.
- `PvrTrackingThread` holds `PimaxCommon::pvrLock` around `pvr_getTrackingState` (`PimaxSlam.cpp:602-606`). Camera acquisition also takes that lock (`PimaxCamera.cpp:393-395`). `RunPvrBackground` calls `pvr_getInputState` at `PimaxSlam.cpp:477-479` without a visible local `pvrLock` guard; this audit does not establish PVR API thread-safety. Controller object creation/state updates are protected by `s_controllerDriverMutex` (`PimaxSlam.cpp:487-490`, `654-661`).
- Pose host callbacks originate from the tracking thread; button/input updates originate from the PVR background thread. Any future history/predictor state must define ownership or synchronization rather than assuming a single SteamVR frame thread.

### Timing and prediction

- `PimaxCommon::GetPvrTime()` uses `pvr_getTimeSeconds` (`PimaxCommon.cpp:639-646`). PVR pose timestamps are converted to `DriverPose_t::poseTimeOffset` relative to that same PVR time (`PimaxSlam.cpp:264-266`, `301`, `646`); this gives a usable common time base for the PVR-produced poses and input state.
- HMD and both controller poses are returned together by one `pvr_getTrackingState` query and then submitted in sequence (`PimaxSlam.cpp:602-607`, `623-662`). They are therefore co-sampled at the query level, although their per-pose `TimeInSeconds` values should be logged/compared before assuming identical capture instants.
- The public Native PC XR documentation describes requesting tracking state for a specified point in time and commonly using predicted display time. This driver passes `pvrNow`, not an explicitly requested predicted-display timestamp. The PVR runtime may still predict/fuse internally; the code cannot distinguish that from a measurement.
- Camera time metadata uses QPC (`PimaxCamera.cpp:415-448`) and is not shown to be synchronized to PVR pose time. Do not fuse camera and pose streams until clock offset, drift, and frame-capture latency are measured.

### Coordinate systems and lifecycle

- HMD and controller `ThePose` vectors/quaternions are copied directly into SteamVR pose fields (`PimaxSlam.cpp:275-288`, `630-644`). The code initializes world-from-driver and driver-from-head transforms to identity for HMD (`626`) and sets a render-model/controller origin offset for controllers (`290-300`). Since poses come from one PVR session, they are expected to share its tracking-world basis; exact handedness, units, origin behavior, and offset composition still require confirmation against the pinned SDK/runtime and hardware.
- If configured, PVR tracking is recentered after two seconds of tracking (`PimaxSlam.cpp:608-620`), so downstream histories must reset/rebase on origin changes. No explicit recenter event is attached to each pose sample.
- HMD lifecycle is registered by the provider. Controller registration occurs when PVR reports a controller type; controller device indices arrive through `Activate`, and disconnection submits an out-of-range pose (`PimaxSlam.cpp:27-35`, `491-505`, `310-316`). A robust global detour should track registration/removal and role instead of assuming stable indices.

## 9. Feasibility assessment

| Architecture | Inputs available / missing | Required changes and risks | Complexity / assessment |
|---|---|---|---|
| **A — Downstream pose prediction** | Available: HMD and both controller poses from one PVR tracking-state query; pose timestamps; linear/angular velocity; coarse status flags; separately timestamped controller inputs. Missing: reliable per-sample controller validity in current mapping, numeric confidence, raw acceleration, verified capture-time semantics, and explicit PVR measured/predicted marker. | Add telemetry/history and a per-controller prediction component immediately before controller pose submission; preserve the unmodified `DriverPose_t` for fallback; gate by each controller's registration/tracking state; keep HMD, input, and haptic paths untouched. Risks: stale/invalid controller data is currently marked valid after initial acquisition; recenter discontinuities, timing jitter, and prediction overshoot must be handled. | **Medium; feasible and recommended.** Existing pose fields and narrow insertion point are sufficient for an initial downstream predictor. Validate timestamps and validity semantics before relying on confidence gating. |
| **B — Enhanced sensor-fusion prediction** | Available: PVR fused poses and velocities. Raw controller accelerometer/gyro samples, their timestamps/rate, and sensor-to-controller calibration are not used by this driver and cannot be verified because the pinned SDK headers are absent. | First inspect the installed/pinned SDK interface and test hardware/API availability without changing runtime behavior. If raw samples are absent, this becomes Architecture A with derived acceleration, not true raw-IMU fusion. If present, add synchronized sampling, calibrated frame transforms, buffering, and fusion. Risks: opaque PVR prediction/fusion, duplicate filters, clock alignment, drift/bias, and runtime/API compatibility. | **High and conditional.** Not currently established as implementable with accessible interfaces; do not design around raw IMU until verified. |
| **C — Independent optical tracking** | Available inside the driver: CPU-readable RAW8/NV12 VST camera buffers, camera intrinsics/extrinsics/distortion, and frame sequence. Missing/unverified: exposure, sensor capture timestamps/synchronization, controller marker/LED geometry and visibility model, raw controller IMU, and PVR SLAM confidence/state. Camera frames are not returned by `GetVideoStreamFrame()`. | Would require a new camera/vision/SLAM pipeline, marker geometry/calibration, world/HMD tracking alignment, latency and dropout handling, and a supported acquisition path. Reconstructing tracking independently while PVR already tracks poses risks conflict with Pimax runtime ownership and accuracy. | **Very high; not feasible as a supported stand-alone subsystem from the currently verified public interfaces.** In-driver experimentation could access image buffers, but critical calibration/timing/sensor inputs remain unverified. |

## 10. Recommended architecture and explicit answers

**Recommendation: Architecture A, downstream prediction inside the Pimax SLAM driver, with raw-pose recording and an always-available passthrough fallback.** Start by instrumenting the PVR sample and exact outgoing `DriverPose_t`; only then add any motion model. Keep the first implementation scoped to the custom left/right controller devices and keep the HMD and controller input/haptics unchanged.

1. **Intercept Pimax controller poses before SteamVR?** Yes. The custom controller pose is assembled in `PimaxCrystalControllerDriver::UpdateTrackingState` and submitted at `PimaxSlam.cpp:306`; alternatively the existing `IVRServerDriverHost` detour sees all `DriverPose_t` submissions before forwarding (`InterfaceHookInjector.cpp:20-38`).
2. **Obtain HMD pose at the same time?** Yes at the query level: `HeadPose` is in the same `pvrTrackingState` obtained at `PimaxSlam.cpp:602-607` as the hands.
3. **Obtain both controller poses at the same time?** Yes at the query level: both `HandPoses` are consumed from that same result (`PimaxSlam.cpp:654-662`).
4. **Are timestamps sufficiently accurate for temporal prediction?** Promising but not yet validated. The PVR clock, pose timestamps, and `poseTimeOffset` are wired through; actual sample-age accuracy, jitter, and predicted-vs-measured semantics require telemetry/hardware measurement. Camera QPC timestamps are delivery times, not established sensor timestamps.
5. **Are all poses in compatible coordinate systems?** HMD and hands come from the same PVR session and are copied into the same SteamVR tracking basis, so they are likely compatible. Exact units/axes, controller model-origin offset, recenter effects, and camera-to-HMD alignment must be confirmed before anatomical constraints are applied.
6. **Can optical/predicted/degraded/invalid states be distinguished?** Only coarsely. Orientation-tracked status is checked, but the controller path latches connected state; no optical-vs-predicted or confidence level is forwarded. Current controller validity needs correction/instrumentation before confidence-aware behavior.
7. **Can a replacement pose be submitted without breaking Pimax integration?** Architecturally yes, at the narrow controller update call, by changing only that controller's outgoing pose fields and preserving the rest. It remains an unimplemented change requiring tests.
8. **Can the original pose be preserved and instantly restored?** Yes in the same update path by retaining the original pose/sample and bypassing prediction. No current fallback toggle exists.
9. **Can the predictor run independently of the SteamVR driver?** The algorithm can be an independent library and run fully offline. Live operation still needs a feed from the PVR-owning driver and a result path back to its pose update; no telemetry IPC/API currently exists. A separate process opening another live PVR session is unverified and should not be assumed safe.
10. **Can tracking data be recorded/replayed offline?** Yes, by recording PVR timestamps, HMD/hand pose and velocity fields, flags, input state, recenter/disconnect events, and outgoing `DriverPose_t` at the insertion point. No such recorder/replayer exists in the audited source.

## 11. Blockers and unresolved questions

1. Populate/inspect the exact pinned PVR and OpenVR headers in a separately authorized dependency-inspection step; they are uninitialized in this Phase 0 worktree. Do not infer API absence from this audit's source search.
2. Determine from the exact PVR SDK/runtime whether raw controller IMU, physical sample-rate/timestamps, LED geometry, exposure metadata, per-device quality/confidence, and measured-vs-predicted pose flags are available.
3. Measure PVR pose timestamp age/jitter and map PVR clock to QPC/SteamVR; independently measure VST frame capture-to-delivery delay and any frame timestamp provided by the SDK.
4. Verify controller `StatusFlags` semantics and fix the current validity assumption in any later implementation: after `isConnected` becomes true, the code copies/marks subsequent poses valid even if the current pose no longer has the orientation-tracked bit (`PimaxSlam.cpp:270-305`).
5. Confirm PVR axes/units, camera extrinsics, controller origin offset, recenter discontinuities, and whether both hand timestamps are identical/near-identical in a real Dream Air session.
6. Determine runtime/API threading guarantees. Pose and camera operations use `pvrLock`; input polling at `PimaxSlam.cpp:477-479` has no visible local guard. Do not add concurrent SDK calls without a documented synchronization strategy.
7. Identify whether SteamVR `IVRServerDriverHost` hooks are reliably installed in every target runtime configuration; prefer the direct controller submission insertion point unless a cross-driver hook is specifically required.
8. Obtain or calibrate controller optical marker geometry before considering independent optical tracking. The render-model origin transform is not evidence of LED geometry.

## 12. Recommended implementation roadmap

The requested sequence is retained with two ordering refinements: validate/record synchronization before predictive features, and create an early non-transforming SteamVR telemetry adapter as part of milestone 1 (the final pose-replacement integration remains gated until offline behavior is validated).

| Milestone | Work and dependency |
|---|---|
| 1. Tracking telemetry and recording | First. Record raw PVR HMD/left/right samples, per-pose time/flags/velocities, input samples, recenter/disconnect events, and exact outgoing SteamVR poses. Capture latency/jitter and fallback baselines. |
| 2. Offline replay and prediction testing | Depends on 1. Replay deterministic logs through the same prediction interface; define error metrics against original PVR output and Quest 2 reference data. |
| 3. Basic motion extrapolation | Depends on 1-2. Begin with PVR-provided linear/angular velocity; clamp prediction horizon and retain the original-pose fallback. Validate separately for translation and rotation. |
| 4. Simplified anatomical arm model | Depends on stable coordinate frame and user calibration; use HMD and paired hand data. |
| 5. Two-segment inverse kinematics | Depends on 4 plus shoulder/elbow/arm-length parameterization and tests for ambiguous elbow configurations. |
| 6. Context-aware movement classification | Depends on recorded/replayable features; use pose/velocity and available controller inputs rather than assuming raw IMU. |
| 7. Confidence-aware prediction | Depends on verified tracking-state semantics and calibration of prediction error by motion class. Current controller-validity latching must be addressed first. |
| 8. Tracking degradation detection | Depends on 7 and telemetry; initially detect stale timestamps, flag loss, and discontinuities, not unexposed optical confidence. |
| 9. Reacquisition and error correction | Depends on 8; return to the original PVR pose when safe and bound correction to avoid jumps. |
| 10. SteamVR integration | First add a capture-only/identity adapter in milestone 1; enable replacement output only after milestones 2-9 pass offline and the per-device fallback path is verified. Use the direct controller insertion point and leave HMD/input/haptics untouched. |
| 11. Real-world testing vs original Pimax output and Quest 2 reference | Depends on stable integration and synchronized recordings; compare position/orientation errors, dropouts, latency, reacquisition, and user-perceived continuity. |

**Architecture-driven adjustment:** Architecture A makes milestones 1-3 possible immediately from already-produced PVR pose/velocity data. Milestones 7-9 need reliable validity semantics not currently provided by the controller mapping. Architecture B should remain an investigation gate, not a roadmap assumption. Architecture C should be deferred unless SDK inspection verifies missing sensor/calibration/timing inputs and a concrete benefit over downstream prediction.

## 13. Verification and scope closure

- New worktree was created from the original HEAD; no commit was made.
- Original checkout began with only the three listed untracked paths and no tracked modifications. It was not edited, switched, cleaned, reset, or used to store the report.
- The only requested file written in the new worktree is `research/context-aware-arm-pose-predictor/PHASE-0-ARCHITECTURE-AUDIT.md`; no production source or existing documentation was modified.
- No build or test was run because this is a read-only architecture audit and the PVR/OpenVR submodules are uninitialized.
- Phase 1 and all prediction/filtering implementation are explicitly out of scope and were not started.