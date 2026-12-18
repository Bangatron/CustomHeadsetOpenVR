# Worklog: Pimax Dream Air Tracking Fix

Date: 2026-12-18

## Summary

Corrected PVR pose validity handling in the existing `PimaxSlamDriver` fallback and added a standalone C++ regression target. The AAPVR/SBoys hybrid remains unproven; Dream Air runtime validation was blocked by the disabled HMD media device.

## Change

- Extracted PVR-independent pose classification and field conversion to `PvrPoseConversion.h`, then wired both HMD and controller publication through it.
- Current per-sample orientation and position flags now determine whether the pose is 6DoF, rotation-only, or invalid. The controller's connection latch no longer makes untracked later samples valid.
- Preserved left/right index mapping, copied PVR velocities and PVR-relative timestamps, and used a tested rigid-transform inverse for the controller model offset.
- Added `Tests/PvrPoseConversionTests.vcxproj` and registered it in the solution; no smoothing, pose holding, offsets, or other tracking mitigation was added.

## Evidence

### Code-verified

- PVR status bits independently describe orientation and position tracking. Before correction, controller samples after first connection were copied and marked valid without consulting current sample flags; HMD validity checked orientation but not position.
- PVR acquisition, HMD/controller registration, PVR gaze acquisition, eye-component binding to index 0, pose publication, and host-hook forwarding are described in `Docs/TrackingInvestigation.md`.
- AAPVR/PVR ownership is not coordinated in the current source. `no_render` can add a blocker around new tracked devices, and that blocker matches the `aapvr` tracking-system property also assigned by the custom PVR HMD. This is a source-visible risk; whether it is triggered on a given Dream Air registration order is not hardware-verified.

### Synthetic tests

- Before the correction, the new executable built and reported six expected failures: orientation-only classification, suppression of untracked position/linear velocity, invalidation of position-only samples, and invalidation of zero-flag samples after connection.
- After the correction, all tests passed in Debug and Release. Coverage includes full, orientation-only, position-only and no-tracking samples; temporary loss, disconnect and reconnect; left/right indices; pose and velocity copying; PVR-relative timestamps; and controller-transform inversion.
- These are synthetic conversion tests, not runtime or hardware tracking results.

### Build verification

- `CustomHeadsetOpenVR.sln` built successfully for `Debug|x64` and `Release|x64` with `SkipPostBuild=true` to avoid deploying the driver to SteamVR.
- The standalone `PvrPoseConversionTests` target built and its executable passed in both configurations. PVR/OpenVR SDK headers were present in the worktree for the solution builds.
- The Debug build emitted linker warning LNK4098 (`LIBCMTD` library conflict); Release emitted no warning. Both builds completed without errors; the linker warning was not investigated or classified as tracking-related. The build does not substitute for Dream Air validation.

### Real hardware and outstanding checks

- **Real Dream Air test results:** none in this session.
- **Blocker:** Windows reported the `Pimax Dream Air` media device as disabled (Problem Code 22). `PimaxSensor` was present/healthy and the Pimax/SteamVR runtime processes were running, but no live HMD/controller poses or visual/gaze/hook behavior could be observed. The device was not enabled or reconfigured.
- **Outstanding:** prove AAPVR's HMD and both controller streams, single-owner registration/publication, SBoys display/distortion/shader behavior, PVR eye tracking on the single active HMD, host-hook visibility/modification, and whether the source correction resolves the reported left-controller symptom on Dream Air.

See `Docs/TrackingInvestigation.md` for the detailed pipeline, hybrid ownership findings, source fault, correction, and hardware follow-up checklist.