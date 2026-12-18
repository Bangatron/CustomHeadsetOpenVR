# Dream Air Tracking and Controller Smoothing Integration

## Scope and branch lineage

This integration worktree is `integration/dream-air-tracking-smoothing`, based on `fix/sboys-controller-tracking` commit `7380459cc3d512c0a573d8f9c89707ec916ec1e3`. Its first two integration milestones are `6b4f8da` (native stabilizer/configuration) and `5a862ec` (GUI settings and migration parity); both are descendants of the required tracking-fix base. The AAPVR investigation remains separate at `investigate/dream-air-aapvr-hybrid` and is not part of this integration.

The smoothing source checkpoint is `feature/controller-jitter-controls` at `9a4dae602cc7c7dc854d5935585be1dd057c381f`. The migration-parity branch contains `fd33ecc` and `8edbd13`; its native/GUI inclusive `1e-9` intensity tolerance and boundary tests were included in the GUI/native settings milestone. The completed source branches were not modified.

## Ported and reconciled behavior

- The native filter/configuration port is in `CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp`, `CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.h`, `CustomHeadsetOpenVR/src/Config/PoseSmoothingMigration.h`, `CustomHeadsetOpenVR/src/Config/Config.h`, `CustomHeadsetOpenVR/src/Config/Config.cpp`, and `CustomHeadsetOpenVR/src/Config/ConfigLoader.cpp`. The GUI/settings port is in `CustomHeadsetGUI/src/app/pages/smoothing/`, `CustomHeadsetGUI/src/app/services/JsonFileDefines.ts`, `CustomHeadsetGUI/src/app/services/JsonSettingServiceBase.ts`, and `CustomHeadsetGUI/src/app/services/driver-setting.service.ts`, with routing and GUI/native migration tests registered in their respective projects.
- The final controller-only reconciliation adds `CustomHeadsetOpenVR/src/Tracking/ControllerPoseSmoothing.h` and updates `CustomHeadsetOpenVR/src/Headsets/PimaxSlam.cpp`. `Tests/ControllerPoseSmoothingTests.cpp` and `Tests/ControllerPoseSmoothingTests.vcxproj` exercise the OpenVR bridge; `Tests/PoseStabilizerTests.vcxproj` registers the native filter/migration suite alongside the existing `Tests/PvrPoseConversionTests.vcxproj` in `CustomHeadsetOpenVR.sln`.
- The simplified adaptive position/quaternion filter, independent `PoseFilter` state per controller, shared enable/sensitivity setting, native configuration, legacy migration, and GUI controls were ported in the first two milestones. Correction-era spike rejection/holding, relocation correction, loss prediction, common-mode correction, velocity overrides, diagnostics APIs, and their dormant tests are not included.
- `PimaxSlamDriver::PvrTrackingThread` continues to acquire PVR tracking states and publishes the HMD from the corrected `PvrPoseConversion` path without entering the stabilizer. Controller publication still maps the PVR hand index to its existing left/right role and retains the corrected model-transform inversion.
- `PimaxCrystalControllerDriver::UpdateTrackingState` applies the stabilizer after corrected pose conversion and model-transform assignment, immediately before `TrackedDevicePoseUpdated`. `ControllerPoseSmoothing.h` uses the current converted OpenVR state: position is valid only for a valid `Running_OK` pose; orientation is valid for a valid `Running_OK` or `Fallback_RotationOnly` pose. Invalid channels are not copied into filter samples.
- The bridge changes only valid numerical position/linear-velocity and orientation/angular-velocity fields. It leaves `poseIsValid`, `result`, `deviceIsConnected`, `poseTimeOffset`, world/driver/head transforms, and model transforms untouched. The controller sample time comes from `pvrPoseState.TimeInSeconds`; the corrected PVR-relative `poseTimeOffset` is not replaced.
- Each hand has independent filter history with the same configuration. Activation, deactivation, and controller disconnect queue a role-specific reset consumed on the PVR tracking thread; the corrected `PvrPoseConversion::DisconnectedPose` path remains unchanged. Loss and reacquisition reset only the invalid channel history and do not hold, predict, offset, or otherwise correct poses.
- The filter bridge rejects HMD device index 0, and the disabled path leaves the entire corrected `DriverPose_t` untouched. No AAPVR ownership, registration, or visual-shim changes are made.

## Verification

All results below are synthetic/source-level or build evidence; none are Dream Air runtime evidence.

- Debug x64 `CustomHeadsetOpenVR.sln` build: **passed**.
- Release x64 `CustomHeadsetOpenVR.sln` build: **passed**.
- Debug and Release `PvrPoseConversionTests`: **passed** (`All tracking conversion tests passed`).
- Debug and Release `PoseStabilizerTests`: **203 checks passed, 0 failed**.
- Debug and Release `ControllerPoseSmoothingTests`: **195 checks passed, 0 failed**. Coverage includes HMD and disabled bit-identical passthrough, rotation-only validity, position/orientation loss and recovery, independent controllers, metadata/transform preservation, and disconnect reset.
- GUI command `npm --prefix CustomHeadsetGUI run test:smoothing`: TypeScript check succeeded and **10/10 tests passed**, including native/GUI schema defaults, shared settings, migration anchors, and both sides of the `1e-9` boundary.
- GUI command `npm --prefix CustomHeadsetGUI run build:ng`: **passed** and produced the smoothing lazy chunk.
- Builds emitted non-fatal existing conversion warnings; Debug also emitted `LNK4098`. The existing `easywsclient.cpp` format/type warning and Visual Studio's non-fatal missing `vswhere.exe` lookup warning were reported. Visual Studio's x64 environment initialized successfully.
- Angular production build reports existing bundle/style/optional-chain warnings and missing catalog entries for smoothing-page strings (as well as other existing strings). The new smoothing labels therefore use English fallback in Japanese and Traditional Chinese builds; localization was not added to avoid a whole-catalog line-ending rewrite. GUI behavior and tests are unaffected.

## Outstanding validation and limitations

- No Dream Air headset or Pimax EVO/OpenPort runtime was available for this integration. Actual controller stability, HMD behavior, device counts, eye tracking, SBoys visuals, and the absence of hardware-only regressions remain unverified. The integration does not claim to resolve the reported Dream Air tracking symptom.
- The selected runtime path remains the corrected PVR-backed `PimaxSlamDriver`; the AAPVR/SBoys hybrid findings and Dream Air test requirements remain in `Docs/AAPVR-SBoys-HybridInvestigation.md` in its independent experiment worktree.
- The source-level PVR validity correction and its original evidence are documented in `Docs/TrackingInvestigation.md` and `Docs/WORKLOG-tracking-fix.md`.