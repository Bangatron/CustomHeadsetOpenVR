# Pimax Dream Air / SBoys3 Tracking Investigation

## Outcome

The source trace confirms a pose-validity defect in the existing PVR-backed `PimaxSlamDriver`, which remains the fallback architecture for this change. The PVR status flags were not consistently applied to the `DriverPose_t` published to SteamVR; the correction and its synthetic regression coverage are described below.

The `driver_aapvr` plus SBoys visual-shim hybrid is **not validated**. The repository has no Dream Air-specific AAPVR ownership/visual bridge, its current registration/blocking paths do not guarantee a single owner, and live Dream Air checks were blocked because Windows reported the Dream Air media device as disabled (Problem Code 22). This does not prove that the hybrid is impossible in every configuration; it means no compatibility or runtime-success claim is justified from the available evidence.

Evidence labels used here:

- **Code-verified**: visible in this repository or confirmed by a source-level build.
- **Synthetic**: exercised with the PVR-independent conversion regression executable.
- **Hardware-tested**: observed on the actual Dream Air. No Dream Air tracking checks were completed in this session.
- **Outstanding**: requires an enabled Dream Air and runtime observation.

## Acquisition-to-SteamVR Path (Code-Verified)

### PVR session and sampling

`PimaxCommon.cpp` owns shared PVR session/time access (`GetPvrSession`, `GetPvrTime`) and serializes PVR calls with `pvrLock`. `DeviceProvider.cpp::TryPimaxSlamConnect` creates a `PimaxSlamDriver` and registers `PimaxSlamCustomHMD` when PVR identifies a SLAM headset and its PVR time has advanced past startup. `PimaxSlamDriver` inherits both `BaseHeadsetShim` and `PimaxCommon`.

`PimaxSlamDriver::PvrTrackingThread` samples `pvr_getTrackingState` at a 2 ms timer interval, using the current PVR time as the query time. It publishes the HMD from `trackingState.HeadPose` and passes `trackingState.HandPoses[0]` and `[1]` to the corresponding controller drivers. The source maps side/index 0 to left and 1 to right; actual runtime side identity remains hardware-unverified.

### Pose fields and validity

The HMD and controller paths copy PVR position and orientation, linear/angular velocity, and use `TimeInSeconds - pvrNow` as `DriverPose_t::poseTimeOffset`. The source applies no additional unit conversion to these pose and velocity fields. Both controller roles use the same conversion code.

Controller model offsets are read from the `{aapvr}/rendermodels/crystal_controller_{left,right}` JSON `components.tip.component_local` transform. The driver inverts that transform and places its translation/rotation in `vecDriverFromHeadTranslation` and `qDriverFromHeadRotation`; the raw PVR pose remains in the normal pose fields.

Each resulting `DriverPose_t` is sent through `VRServerDriverHost()->TrackedDevicePoseUpdated`. Before this fix, the controller code latched `isConnected` after an orientation-tracked sample, then treated every later sample as valid `TrackingResult_Running_OK` and copied its position/velocity without checking that sample's current flags. The HMD checked orientation tracking but likewise published position and linear velocity as a full pose without checking the position bit.

The PVR API defines orientation and position tracking as separate status flags. The corrected PVR-independent `PvrPoseConversion::ConvertPose` now applies the current sample flags:

- Orientation and position valid: valid 6DoF (`Running_OK`), with tracked pose and velocities copied.
- Orientation valid, position invalid: valid rotation-only pose (`Fallback_RotationOnly`); position and linear velocity are zeroed, while orientation/angular velocity and the PVR-relative timestamp are retained.
- Position-only or neither flag valid: invalid pose (`Running_OutOfRange`); no untracked position is published. A controller already connected remains connected while its pose is invalid.

This establishes a source-contract defect and correction. Since live Dream Air samples were unavailable, it does **not** establish that the defect was the sole cause of the reported left-controller wobble.

### Eye tracking and visual components

`PimaxCommon::EyeTrackingThread` samples PVR gaze at approximately 120 Hz via `pvr_getEyeTrackingInfo`, converts PVR tangent gaze values to angles, and submits them to `EyeTrackingOutput`. `PimaxSlamDriver::PosTrackedDeviceActivate` initializes the eye component when PVR reports eye-tracking support; `EyeTrackingOutput::Initialize` attaches that component to tracked-device index 0. These are source-visible code paths, not proof that PVR gaze works concurrently with an AAPVR-owned HMD.

The current PVR SLAM driver also inherits SBoys `BaseHeadsetShim`, so its display/configuration behavior remains on the existing path. The generic shim's implementation is not a Dream Air-specific visual bridge, and `PimaxLighthouseShim::IsDesiredHeadset` requires a Pimax Lighthouse device with tracking-system name `lighthouse`; it is not selected for an AAPVR-name Dream Air HMD. Display, distortion, shader, and visual behavior were not checked on the actual Dream Air during this investigation.

## AAPVR Hybrid and Ownership Findings

The current sources do not provide a complete single-owner AAPVR + PVR-gaze + SBoys-visual architecture:

- `TryPimaxSlamConnect` registers its own HMD independently of AAPVR. `PimaxSlamDriver::RunPvrBackground` registers PVR-backed left/right controllers when PVR reports controller types; there is no AAPVR controller-presence gate.
- `AAPVRShouldBlock` caches whether PVR `no_render` is enabled. When blocking is enabled, `DeviceProvider.cpp::HandleDeviceAdded` wraps newly added tracked devices in `APPVRDeviceBlocker`, rather than identifying a particular AAPVR driver owner. The blocker rejects an index-0 HMD whose tracking-system name is `aapvr`; the custom PVR SLAM HMD also sets that property. Depending on registration order/index, this can conflict with the custom HMD as well as an AAPVR HMD.
- If AAPVR is not blocked, the PVR HMD/controller registration path still runs independently, so duplicate ownership is possible unless an explicit gate is added. The blocker itself does not establish a single publisher for the controllers.
- The repository does not contain the vendor `driver_aapvr` pose implementation, so source inspection cannot prove that it supplies HMD plus both controller pose streams to SteamVR or that the streams traverse this driver's hooked host interface.
- `InterfaceHookInjector.cpp` hooks `IVRServerDriverHost005/006::TrackedDevicePoseUpdated`, copies each incoming pose, calls `HandleDevicePoseUpdated`, and forwards the possibly modified copy. `HandleDevicePoseUpdated` currently changes pose validity only under the existing `forceTracking` settings. This is a potential interception point by code inspection, but reception/modification of AAPVR poses was not demonstrated on Dream Air.
- Eye tracking is initialized on device index 0 by the existing PVR-owned HMD activation path. Concurrent gaze acquisition and a distinct AAPVR owner were not validated.

Consequently, no hybrid ownership or visual-shim path was added. The existing PVR-backed driver remains the selected source fallback, with the noted `no_render`/blocker interaction preserved as an outstanding ownership risk rather than hidden by an untested change.

## Hardware Validation (Outstanding)

On 2026-12-18, the system showed Pimax runtime processes (`PimaxClient`, `pi_server`, `vrserver`, and `vrcompositor`) running and a present/healthy `PimaxSensor`, but Windows reported the `Pimax Dream Air` media device as disabled with Problem Code 22. The device was not enabled or reconfigured as part of this source change. No HMD/controller pose streams, SteamVR device counts, visual output, PVR eye gaze, or hook traffic could therefore be validated.

Required follow-up on an enabled Dream Air:

1. Establish which driver registers the HMD and each controller; verify unique device registration and pose-publication ownership.
2. Observe HMD and both controller poses at the host hook and in SteamVR, including left/right identity and partial/lost-tracking transitions.
3. Check display, distortion, shader/visual behavior and PVR eye tracking with the selected owner.
4. If testing the hybrid, verify the hook receives all three AAPVR pose streams and prove PVR gaze and SBoys visual components remain functional without duplicate devices.
5. Re-test PVR status transitions on Dream Air and determine whether the corrected invalid-sample handling resolves the reported controller symptom.