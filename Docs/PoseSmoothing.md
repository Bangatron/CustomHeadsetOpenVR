# Pose smoothing for Pimax SLAM headsets (Dream Air)

Branch: `feature/dream-air-pose-stabilization`, based on release tag `1.3.1` (commit `858a18f`).

Optional tracking stabilization **inside the existing native driver**, configured from a new **Smoothing** tab in the
existing Tauri/Angular GUI. No new application, process or UI framework.

## 1. How poses flow in 1.3.1 (traced in the source)

`PimaxSlamDriver` (`src/Headsets/PimaxSlam.cpp`) runs one thread, `PvrTrackingThread` (2 ms waitable timer). Each iteration
calls `pvr_getTrackingState` once and then publishes:

* **HMD pose** (inline in the thread). The `DriverPose_t` is filled **only if** `HeadPose.StatusFlags & pvrStatus_OrientationTracked`.
  Otherwise the default pose is published: `poseIsValid=false`, `TrackingResult_Running_OutOfRange`.
  Position is not gated separately: when orientation is tracked the raw position is published even if `PositionTracked` (bit 2,
  which the driver itself uses as its "6dof" indicator for recentering) is clear.
* **Controller poses** (`PimaxCrystalControllerDriver::UpdateTrackingState`). `isConnected` latches on the first sample with
  `OrientationTracked` and **never clears** (except on `Disconnect()`). While `isConnected`, the pose is filled from the PVR sample on
  **every** tick as `poseIsValid=true`, `Running_OK`, **regardless of the status flags**. Before the first orientation-tracked sample
  nothing valid is published.

`CustomHeadsetDeviceProvider::HandleDevicePoseUpdated` (a hook on `TrackedDevicePoseUpdated`) implements only the
`forceTracking` option; it runs after the stabilizer and is unchanged.

Camera hand tracking (`PimaxHandTracking.cpp`) is a separate source (wrist poses from `pvrSkeletalData`); the Crystal controller
driver has no skeleton. Hand-tracking devices are not filtered and no controller/skeleton mismatch can arise.

## 2. Integration (restructured after review)

`PimaxSlam.cpp` now has two functions instead of one:

* `RunPoseStabilizer(device, pvrPoseState, now, out)` **feeds every fresh PVR sample** to the stabilizer, with position and
  orientation validity as independent flags. It never changes the OpenVR pose.
* `ApplyStabilizedPose(device, out, pose)` writes the result into the `DriverPose_t` that the **original code already filled**.

Call sites, and what the original gating means for each:

* **Controllers:** `RunPoseStabilizer` is called inside the `if (isConnected)` block, so, because of the latch above, it receives
  every sample including those with lost position and/or orientation. Original validity semantics are untouched: the pose is
  published valid exactly as before unless prediction is enabled and its grace period has expired (see §4).
* **HMD:** `RunPoseStabilizer` is called **before and outside** the `OrientationTracked` check, so the stabilizer also sees samples
  without orientation tracking (it needs them to know a loss happened). `ApplyStabilizedPose` is called **only inside** the original
  `OrientationTracked` branch, so a headset without orientation is still published invalid exactly like 1.3.1. HMD prediction is not
  offered (`maxPredictionMs` is ignored for the HMD) and the HMD uses `blendAfterLoss = false`: during a loss the stabilizer passes
  the raw values through, and when tracking returns it restarts at the real pose without gliding, i.e. conservative = 1.3.1 behaviour.
* Only `vecPosition`, `qRotation`, `vecVelocity`, `vecAngularVelocity` (and validity after an expired prediction) are written.
  `poseTimeOffset`, the world/driver/head transforms (room calibration, controller grip offset) and `deviceIsConnected` are never touched.
* When smoothing is disabled, or `intensity` is 0, or the device is switched off, `RunPoseStabilizer` returns false immediately and
  the published pose is byte-identical to 1.3.1.

Everything runs on the PVR tracking thread (the only producer of all three poses), so there is no lock on the per-frame path. Config
changes arrive through an atomic generation counter and are copied once into plain-old-data parameters.

## 3. Algorithms (`src/Tracking/PoseStabilizer.{h,cpp}`, no SteamVR dependency)

* **Position:** One Euro filter on the 3D vector with one shared smoothing factor for x/y/z (cutoff = minCutoff + beta·|speed|), so
  direction is not distorted. Variable `dt` everywhere; no fixed 90 Hz assumption.
* **Rotation:** unit quaternions, SLERP towards the sign-aligned (`dot >= 0`) sample, angular speed from the delta rotation.
* **Velocity coherence:** velocities handed to SteamVR use the same adaptive alpha and fade to zero at rest, so SteamVR's own
  forward prediction cannot bring the jitter back.
* **Outlier rejection:** innovation (distance/angle between the raw sample and the motion-model prediction from the last accepted
  sample and its velocity) vs an adaptive threshold `floor(strength) + 0.3·|v|·dt + ½·a_max·dt²` (dt floored at 12 ms because the
  source does not deliver independent measurements at 500 Hz). A violating sample is held out and the output follows the old
  trajectory for at most the confirmation time. If the signal returns it was a spike; if it stays consistent in the new place for
  `outlierPersistMs` it is accepted as a relocation and blended in.
* **Common-mode origin change:** if the HMD is an outlier and a controller is an outlier *consistently with the same rigid
  transform applied to its own prediction*, the tracking space moved: all filter states are rebased and one shared correction
  (identical for all devices) decays to identity, keeping HMD and controllers spatially consistent.
* **Tracking loss (per channel, independent):** position and orientation validity are handled separately. While a channel is invalid
  its input is **ignored** (never fed to the filter or the motion model). With prediction on (controllers only) the last published
  pose is extrapolated with the last published velocity decelerating to zero at `maxPredictionMs` (max drift = v·T/2), then **held**,
  never extrapolated further. With prediction off, the lost channel is the raw input, as in 1.3.1.
* **Reacquisition** (tracking back, persistent jump, gap > 0.5 s): the filter restarts at the real pose, **seeded with its
  steady-state lag** (`raw − v·τ`), and the difference to the last published pose (advanced to the current time) is blended out with a
  smoothstep over `reacquireBlendMs`. Seeding the lag matters: restarting at the raw pose and then blending double-counts the
  filter's lag, and repeated short losses (flicker) accumulated error (found in testing, 9.5 cm → 0.8 cm after the fix). Offsets
  larger than 0.5 m / 60° are **not** glided (a sweep that large would itself be visible); the pose restarts at the real value.
  The speed estimate is seeded with the device velocity, not zero, which would otherwise put the filter in its slowest state.

## 4. PVR validity flags: what is known and what is not

Source inspected: the pinned submodule `ThirdParty/pvr` = mbucchia/PVR commit `95c3f84a6ab6d1d7a3858b1dca6f5223c06e91d1`
(`PVR_Types.h`, `PVR_API.h`).

* **Documented:** `pvrStatus_OrientationTracked = 0x1`, `pvrStatus_PositionTracked = 0x2`, in `StatusFlags` of every
  `pvrPoseStatef` (head and hands). The API comment says to check `StatusFlags` to see whether orientation or position is valid.
* **Not documented:** anything about the *runtime's* behaviour: whether Pimax clears `PositionTracked` for Crystal / Dream Air
  controllers when they are occluded or out of view, whether it clears `OrientationTracked`, whether bits flicker, and what pose
  data is delivered while a bit is clear. The headers are only an interface; the runtime (Pimax Play / PiService) is closed source.
* **How this repository uses them:** `PositionTracked` is used (as the literal `2`) on the **head pose only**; for hands only
  `OrientationTracked` is used, as the connection latch. Nothing in the repository shows that `PositionTracked` is ever set for controllers.

Conclusion: `PositionTracked` is the documented per-sample position-validity indicator, but its **reliability for Dream Air
controllers is unverified**, and I did not invent validity information. Consequences in the implementation:

* HMD: the bit is trusted directly (the driver already depends on it for 6dof detection).
* Controllers: position validity = `PositionTracked` **only after the bit has been observed set at least once since the device
  connected** (`s_positionFlagSeen`, reset on disconnect and on tracking start); before that, position validity follows orientation validity.
  This is sound for the failure it targets: a device that **never** sets the bit can never be treated as having lost position
  tracking, so prediction cannot misfire permanently. It does **not** protect against (a) a bit that is set once and then never
  cleared (prediction then simply never triggers: harmless) or (b) a bit that flickers while tracking is actually fine (this
  would cause short, bounded predictions and reacquisition glides; the flicker test shows the effect stays below 1 cm). It is a
  safeguard, not a validation.
* Diagnostics to settle this on your hardware: the driver log contains `device N reports pvrStatus_PositionTracked` the first time
  the bit is seen, and at shutdown, per device, the number of samples, samples without orientation tracking, and samples without
  position tracking while orientation was tracked. If the second count is 0 after real use with occlusions, the bit is not usable for
  controllers and prediction will not trigger; if it is non-zero it is behaving as a validity indicator.

OpenVR limits: `DriverPose_t` cannot express "valid but predicted". During the grace window the pose is reported as normal
(`poseIsValid=true`, `Running_OK`). After the grace expires, **only when prediction is enabled for that device**: lost orientation
→ `poseIsValid=false`, `TrackingResult_Running_OutOfRange`; lost position only → `TrackingResult_Fallback_RotationOnly`. With
prediction off (default) behaviour equals 1.3.1. No information can be recovered when the cameras lose a controller; prediction
only hides gaps of tens of milliseconds.

## 5. Configuration (`%APPDATA%\CustomHeadset\settings.json`, key `poseSmoothing`)

Everything is optional; missing keys use defaults; existing settings are never changed. Applied live. Defaults are exported to
`info.json` (`defaultSettings.poseSmoothing`) for the GUI.

| key | default | meaning |
|---|---|---|
| `enable` | `false` | master switch; false = completely unfiltered |
| `preset` | `"light"` | informational (`off/light/balanced/strong/custom`) |
| `intensity` | `1.0` | 0–2 multiplier on all cutoffs (2 = twice as strong). **0 = exact passthrough**, identical to turning smoothing off, filter state dropped (nothing stale when raising it again). Values in (0, 0.05) act like 0.05. |
| `mode` | `"adaptive"` | `adaptive` (One Euro) or `fixed` (beta ignored) |
| `commonModeDetection` | `true` | tracking-space-change handling |
| `linkControllers` | `true` | GUI only: mirror left controller settings to right |
| `hmd`, `leftController`, `rightController` | | per device ↓ |

Per device: `enable`, `filterPosition`, `filterRotation`, `positionMinCutoffHz`, `positionBeta`, `rotationMinCutoffHz`, `rotationBeta`,
`derivativeCutoffHz`, `outlierStrength` (0 = off … 1), `outlierPersistMs`, `maxPredictionMs` (controllers only), `reacquireBlendMs`, `filterVelocity`.

Presets (GUI → `smoothing.component.ts`; measured in `Docs/PoseSmoothing-test-results.txt` with synthetic noise 0.5 mm / 0.15°):

| preset | HMD jitter ↓ pos/rot | controller jitter ↓ pos/rot | HMD lag pos/rot | controller lag pos/rot |
|---|---|---|---|---|
| Light (= defaults) | 5.4× / 4.9× | 7.1× / 6.3× | 7.0 / 4.5 ms | 1.5 / 5.0 ms |
| Balanced | 5.9× / 5.9× | 9.9× / 8.4× | 7.5 / 6.0 ms | 2.5 / 7.5 ms |
| Strong | 7.0× / 7.4× | 12.1× / 10.2× | 9.5 / 7.5 ms | 3.5 / 10.0 ms |

Lag = time shift that best aligns the output with the true trajectory during sinusoidal head (0.8/0.7 Hz) and hand (1.5 Hz, 2.9 m/s)
motion. Smoothing is never latency-free. Real SLAM noise and motion will differ from the synthetic data; tune on the headset.

## 6. Build (Windows x64; nothing is installed automatically)

Prerequisites as upstream: Visual Studio 2022 (C++ desktop workload), Node.js, Rust + Tauri prerequisites, Git.

```
git clone --recurse-submodules https://github.com/Bangatron/CustomHeadsetOpenVR.git
cd CustomHeadsetOpenVR
git checkout feature/dream-air-pose-stabilization
git submodule update --init --recursive      # ThirdParty/pvr is required for the SLAM code (PVR_EXISTS)
node build.js
```

`build.js` writes to `output\CustomHeadset-STAGING-<version>-Windows\` and passes `SkipPostBuild=true`, so it never copies into SteamVR.
Do not build from the Visual Studio UI with the default post-build step: it copies into the SteamVR drivers folder.

## 7. Install and roll back (scripts verify, they do not assume)

1. Close SteamVR and anything using the driver.
2. Dry run: `powershell -ExecutionPolicy Bypass -File .\Scripts\Install-PoseSmoothingDriver.ps1 -NewDriverDir "output\...\CustomHeadsetOpenVR" -WhatIf`, then without `-WhatIf`.
   It refuses when SteamVR is running, when the new and installed folders are the same or nested, and for drive roots/very shallow
   paths. It backs up the driver and `settings.json` to `%APPDATA%\CustomHeadset\backups\<timestamp>\` (outside SteamVR's drivers
   folder), **verifies the backup file by file (path, size, SHA-256) before replacing anything**, copies, then verifies the installed
   driver against the new build. If the copy or verification fails it restores the backup **and verifies the restore**; it reports
   "original driver restored and verified" only if that verification passed. If the restore also fails it says so, prints the backup
   directory and manual recovery steps, and exits with code 2. Exit codes: 0 ok, 1 failed (installed driver untouched or verifiably restored), 2 failed and restore failed.
3. Start the Pimax runtime/OpenPort, then SteamVR; GUI → **Smoothing** → choose a preset (it switches smoothing on). Changes are live.
4. **Rollback:** `.\Scripts\Rollback-PoseSmoothingDriver.ps1` (`-BackupDir` for a specific backup, `-KeepSettings` to keep your current
   `settings.json`). It verifies the backup against its manifest first and does not touch the installed driver if the backup is damaged,
   then restores, verifies, and reports failure accurately (exit 2 = driver may be incomplete, 3 = driver restored but settings.json not).
   Or simply turn the master switch off: output is then byte-identical to 1.3.1.

## 8. Verification status (what was and was not done)

Done, and re-run for this revision:

* `Tests/PoseStabilizerTests.cpp`: **177 checks pass** (g++ C++17 `-Wall -Wextra`, also clean with `-pedantic -Wshadow -Wconversion`, and
  under AddressSanitizer + UndefinedBehaviorSanitizer). New: validity transitions (position-only loss, orientation-only loss, both lost
  with prediction expiry and re-validation, prediction disabled, HMD parameters, flicker, long gap), reacquisition against a no-loss
  baseline run, zero intensity with stale-state checks. Common-mode re-checked: 1.2 mm HMD-to-controller relative error with
  detection vs 76 mm without. Spike scenarios, genuine fast motion (no false rejection), relocation, variable and stair-stepped sampling still pass.
* `Tests/DriverScripts.Tests.ps1`: **40 checks pass**, executed with PowerShell 7.4.6 on Linux against a fault-injecting stand-in for
  `robocopy`: success + rollback, same/nested folders, failed backup, silently incomplete backup, corrupted backup, failed copy,
  corrupted copy, failed copy + failed restore (exit 2, no false "restored" claim, backup path printed), damaged backup refused by
  rollback, failed rollback, `-KeepSettings`, SteamVR running, `-WhatIf`, settings restore failure. A mutation check (disabling the
  backup-completeness check) made the tests fail, confirming they can detect regressions.
* Angular GUI builds (development and production) with no missing translations (en, ja, zh-Hant). The production build prints one
  new style-budget warning for the Smoothing page (143 bytes over 2 kB); three existing pages already exceed that budget.
* Native code: `PoseStabilizer.cpp`, `ConfigLoader.cpp`, `Config.cpp` and the pose-bridge section of `PimaxSlam.cpp` were syntax-checked
  with g++ against the real OpenVR and nlohmann/json headers and the **pinned PVR commit** above. The project is C++17, `/permissive-`,
  warning level 3 without warnings-as-errors; I reviewed the new code for MSVC pitfalls (no `min`/`max` use in `PimaxSlam.cpp`,
  `<cstdint>`, atomic array init), but that is a review, not a compile.

**Not done:** no MSVC / Windows build of the driver, no Tauri bundle, no execution of the PowerShell scripts on Windows with the real
`robocopy`, no run in SteamVR, and no hardware testing (PVR flag behaviour, real noise, in-headset feel, whether the Dream Air
controllers ever clear `PositionTracked`). Please build, send me compiler errors if any, and share the driver-log diagnostics from §4.
