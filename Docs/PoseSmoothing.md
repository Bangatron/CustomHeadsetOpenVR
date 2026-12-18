# Controller jitter smoothing

## V4 legacy migration contract

The reduced `poseSmoothing` schema contains only `enable` and `sensitivity` (0–100). This mapping is the contract for native and GUI
migration; correction settings and headset settings are not inputs to the migration.

| Legacy controller level | Legacy One Euro parameters (position min/beta; rotation min/beta) | New slider anchor |
| --- | --- | ---: |
| `light` | `2.5 / 60`; `3.0 / 6` | `0` |
| `medium` | `1.5 / 50`; `2.0 / 5` | `50` |
| `strong` | `0.8 / 30`; `1.0 / 3` | `100` |

The new toggle is migrated on only when the legacy global `enable` is explicitly `true`, both controller objects are present, both
device-level `enable` values are explicitly `true`, and each controller's position and rotation filter switches are known booleans
with at least one of the two switches on. Missing or malformed state, a disabled controller, a global off value, or correction-only
settings migrates to off. HMD configuration is ignored.

When the toggle can be enabled, both controllers' continuous-filter parameters must exactly match one of the three recognized sets
(including both channel switches on) to map sensitivity. Matching levels map to their anchors; if they differ, the lower/less
aggressive level is selected. If either controller is custom, partial, or otherwise unrecognized, sensitivity uses the conservative
`light` anchor (`0`). A persisted new-schema `sensitivity` key takes precedence over all legacy fields; legacy correction settings
are never loaded into runtime parameters.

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

## 2. Integration

`PimaxSlam.cpp` contains four small functions around the pose publication; `PoseStabilizer` and `PoseDiagnostics` are standalone
(no OpenVR/PVR dependency, covered by `Tests/`).

* `RunPoseStabilizer(device, pvrPose, now, out)` feeds **every** fresh PVR sample to the stabilizer with position and orientation
  validity as independent flags. It never changes the OpenVR pose.
* `ApplyStabilizedPose(device, out, pose)` writes the result into the `DriverPose_t` the original code already filled
  (`vecPosition`, `qRotation`, `vecVelocity`, `vecAngularVelocity`; validity only after an expired prediction). `poseTimeOffset`, the
  world/driver/head transforms (room calibration, controller grip offset) and `deviceIsConnected` are never touched.
* `RecordPoseDiagnostics(...)` copies one frame (raw PVR pose + status flags + velocities, stabilizer output, published pose,
  stabilizer events) into an in-memory ring buffer. It runs **also when smoothing is off**.
* `RefreshPoseStabilizerConfig()` picks up config changes through an atomic generation counter.

Call sites: controllers inside the original `if (isConnected)` block (the latch never clears, so lost-tracking samples reach the
stabilizer); the headset *before and outside* the original `OrientationTracked` check (so loss is seen), while the result is only
applied *inside* it (a headset without orientation is still published invalid, exactly like 1.3.1). All three devices are produced on
the one PVR tracking thread, so there is no lock on the per-frame path. When smoothing is off, `intensity` is 0, or a device is
switched off, the published pose is byte-identical to the original driver.

## 3. Algorithms (`src/Tracking/PoseStabilizer.{h,cpp}`)

**Continuous filtering (controllers; headset off by default).** One Euro on the 3D position vector (one shared smoothing factor, no
directional distortion) and quaternion SLERP for rotation (sign-aligned, never Euler). Variable `dt` throughout. The velocities handed to
SteamVR use the same adaptive factor and fade to zero at rest.

*What "unfiltered" means precisely.* With `filterPosition` / `filterRotation` off, that channel has no continuous filter: **when a sample is
accepted, the published position (rotation) is the raw position (rotation)**, so continuous filtering adds no latency (position bit for bit;
rotation numerically identical, the quaternion is only re-normalized). This statement is about **position and rotation**. Three other things
can still make the published pose differ from the raw pose while a filter is off, and they are separate, individually switchable features:

1. *Spike rejection* replaces samples that are being held out as suspects by the held trajectory (that is its purpose);
2. *tracking-loss prediction* (controllers only, off by default);
3. *the velocity*: with `validateVelocity` on, the published **velocity** (not the position or rotation) is replaced by the velocity implied by
   the accepted poses, but only when the reported velocity grossly disagrees with the pose's motion. In ordinary motion the published velocity
   is the raw velocity, bit for bit (tested); with `validateVelocity` off it always is.

**Spike rejection (independent per channel, works with filtering on or off).** The raw sample is compared with the motion-model
prediction made from the last accepted sample of *that channel* and its velocity (innovation). A sample whose innovation exceeds the
threshold is *held out*: the output keeps following the old trajectory (bounded extrapolation) and the filter is kept on that
trajectory, so nothing has to be caught up later. If the signal returns to the old trajectory the episode was a spike and the held
samples never reach the output or the filter. If the signal stays consistently in the new place for the confirmation time
(`outlierPersistMs`) it is accepted as a genuine relocation.

* **Threshold** = `floor(strength) + 0.3·|v|·dt + ½·a_max·dt²` (dt floored at 12 ms and capped at 40/50 ms). Position floor
  `30 cm · 0.1^strength` (0.4 → 11.9 cm, 0.7 → 6.0, 0.8 → 4.8, 0.9 → 3.8, 1.0 → 3.0), rotation floor `40° · 0.1^strength`.
* **The headset uses a_max = 20 m/s², 30 rad/s²; controllers 80 / 60.** A head cannot accelerate like a hand; with the hand value the
  allowance would outgrow a 10 cm spike (4.8 + 6.4 cm) after ~36 ms.
* **The threshold is frozen for the whole episode** at the value it had at the first deviation. Otherwise the allowances that grow with
  the held time eventually exceed the deviation and the spike is silently accepted without confirmation.
* **Each channel has its own prediction clock** (`accPosTime`, `accRotTime`). A shared clock let the always-updating rotation channel
  refresh the position channel's clock, so a held position prediction stopped advancing and the genuine return of the signal looked like
  a new outlier.
* **Velocity validation** (`validateVelocity`): SteamVR extrapolates each published pose with the published velocity. If the reported
  velocity disagrees with the velocity implied by the accepted poses over ~30 ms by more than `1 m/s + 50 %` (angular: `3 rad/s + 50 %`)
  the pose-implied velocity is used. **It only ever replaces the velocity; it never changes the position or rotation** (tested in V1: position
  and rotation stay raw while individual glitching velocity samples are replaced). It also protects the prediction used for spike detection
  when a device reports poor velocities. Turn it off to always publish the device's velocity unchanged.

**Common-mode (tracking-space) events.** The headset's jump is turned into a rigid transform. A controller whose sample matches that
transform better than its own trajectory (even if its own deviation is below its own threshold, because rotating the space moves each
device differently) is **held with the headset**. If the headset returns to its trajectory, the glitch is discarded for all devices. Only
if it persists for the headset's confirmation time *and* a controller moved with it is it accepted by all devices at once (no glide for
the headset; a shared correction otherwise). Previously the shared jump was accepted immediately and glided, which would turn a
transient headset glitch into a slow slide of everything.

**Tracking loss and reacquisition (controllers).** Position and orientation validity are handled independently and the invalid input is
never fed to the filter. Prediction through a loss is **off by default** (`maxPredictionMs = 0`); when on it extrapolates with the last
published velocity decelerating to zero at the end of the grace period (drift ≤ v·T/2) and then holds. Reacquisition restarts the filter at
the real pose, seeded with its steady-state lag, and blends the difference to the last published pose with a smoothstep; an offset that
would need more than 3 m/s (angular 6 rad/s) peak speed, or more than 0.5 m / 60°, is **not** glided but adopted in one step (a sweep that
fast would itself look like the device zipping around).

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
* Diagnostics to settle this on your hardware: the driver log contains `<device> reports pvrStatus_PositionTracked` the first time the
  bit is seen, and at shutdown, per device, the number of samples without orientation tracking, with `PositionTracked` set, and without
  `PositionTracked` while orientation was tracked, and each status change is a diagnostics trigger (see section 5c). If the last count is 0
  after real use with occlusions, the bit is not usable for controllers and prediction will not trigger; if it is non-zero, check that it
  coincides with visible occlusions before enabling prediction. **Prediction stays off by default.**

OpenVR limits: `DriverPose_t` cannot express "valid but predicted". During the grace window the pose is reported as normal
(`poseIsValid=true`, `Running_OK`). After the grace expires, **only when prediction is enabled for that device**: lost orientation
→ `poseIsValid=false`, `TrackingResult_Running_OutOfRange`; lost position only → `TrackingResult_Fallback_RotationOnly`. With
prediction off (default) behaviour equals 1.3.1. No information can be recovered when the cameras lose a controller; prediction
only hides gaps of tens of milliseconds.

## 5. Configuration (`settings.json`, key `poseSmoothing`)

The settings file is in the driver's config folder (`%APPDATA%\CustomHeadset` for the default build, `...\Pimax\CustomHeadset` for the
`VENDOR_PIMAX` build). Everything is optional; missing keys use the defaults; defaults are also exported to `info.json` for the GUI.

Global: `enable` (false), `preset` (`dreamair`; informational), `intensity` (1; **0 = exact passthrough**, values in (0, 0.05) act like
0.05), `mode` (`adaptive`/`fixed`), `commonModeDetection` (true), `linkControllers` (true, GUI only), `diagnostics`
{`enable` true, `maxEvents` 40, `preMs` 400, `postMs` 300}.

Per device (`hmd`, `leftController`, `rightController`): `enable` (**the device-level master switch: when false NOTHING is processed for that device,
see below**), `filterPosition`, `filterRotation`, `positionMinCutoffHz`, `positionBeta`,
`rotationMinCutoffHz`, `rotationBeta`, `derivativeCutoffHz`, `outlierStrength` (position), `rotationOutlierStrength` (−1 = same as position),
`outlierPersistMs`, `maxPredictionMs` (controllers only), `reacquireBlendMs` (controllers only), `filterVelocity` (smooth the published velocity; only
while that channel is being smoothed), `validateVelocity` (replace a grossly inconsistent velocity; see section 3, never touches position or rotation).

| | headset (default) | controllers (default = "Medium") |
|---|---|---|
| continuous smoothing | **off** (position and rotation) | on |
| cutoff / beta, position | (4 Hz / 100, unused while off) | 1.5 Hz / 50 |
| cutoff / beta, rotation | (6 Hz / 8, unused while off) | 2.0 Hz / 5 |
| spike rejection, position / rotation | 0.8 (4.8 cm) / 0.7 (8°) | 0.8 (4.8 cm) / 0.7 (8°) |
| confirmation time | 100 ms | 50 ms |
| prediction through tracking loss | n/a | **off** |

GUI profiles (all keep prediction off; the headset is identical in all of them): **Dream Air** (= defaults: headset Normal, controllers
Medium), **Responsive** (controllers Light: 2.5 Hz/60, 3 Hz/6, strength 0.7/0.6), **Steady** (controllers Strong: 0.8 Hz/30, 1 Hz/3,
strength 0.9/0.8, 150 ms blend). Measured on the synthetic data (0.5 mm / 0.15° noise; `Docs/PoseSmoothing-test-results.txt` section 14):

| profile | controller jitter reduction pos / rot | controller lag pos / rot (2.9 m/s hand motion) | 10 cm / 12 ms spike reaching SteamVR |
|---|---|---|---|
| Responsive | 6.9× / 6.7× | 1.5 / 5.0 ms | 0.02 cm |
| Dream Air | 8.4× / 8.1× | 2.0 / 6.0 ms | 0.02 cm |
| Steady | 11.4× / 11.2× | 3.5 / 10.0 ms | 0.01 cm |
| headset (all) | 1× (none, by design) | 0 ms (accepted position identical to raw) | 0.14 cm |

These numbers describe the filter on simulated sensors. Real PVR noise and motion differ; the profiles are a starting point, not a
tuning for your headset.

**Upgrading from the first version.** The previous defaults (headset: smoothing on, strength 0.4; controllers 2.5 Hz/60, 3 Hz/6, strength 0.5)
were stored in your `settings.json` only where they differed from the then-defaults, so unless you changed those fields the new
defaults apply automatically (headset: no smoothing + spike rejection; controllers: Medium). Fields you did change keep their value. Pick the
**Dream Air** profile once in the GUI (or "Reset all stabilization settings to defaults") to get exactly the recommended values.

## 5b. The Smoothing tab

Default view: *Enable tracking stabilization*, *Profile*, **Headset** (*Reject headset tracking spikes* + *Spike rejection sensitivity* Low / Normal /
High, with the resulting centimetres shown) and **Controllers**. No sliders, cutoffs or betas. **Advanced settings** is one panel, collapsed on
every page load (never persisted), containing every parameter listed above for each device, the global settings, and the diagnostics
settings. The profile shown in the basic view is derived from the actual values, so editing any advanced value turns it into "Custom".

**The two controller controls are independent.** *Controller steadiness* (Off / Light / Medium / Strong) writes only the continuous-filter
parameters (`filterPosition`, `filterRotation`, the two cutoffs, the two betas). *Reject controller tracking glitches* (On / Off) writes only
the spike-rejection strengths. The device-level `enable` flag is derived from the two and is not a third control:

| steadiness | glitch rejection | stored configuration | tracking |
|---|---|---|---|
| Off | Off | `enable = false` | completely original, unfiltered |
| Off | On | `enable = true`, `filterPosition = filterRotation = false`, strengths > 0 | only spike rejection |
| Light / Medium / Strong | Off | `enable = true`, level's filter parameters, both strengths 0 | continuous filtering only |
| Light / Medium / Strong | On | `enable = true`, level's filter parameters, strengths > 0 | both |

**What `enable = false` (Off + Off) means for the advanced settings.** It disables *all* processing for that controller: continuous filtering, spike
rejection, tracking-loss prediction, velocity validation and the reacquisition blend are all inactive, and the published pose is exactly what the
unmodified driver would publish. The other advanced values are **retained in the file but have no effect** while the device is disabled, so the
Advanced panel can show, for example, a tracking-loss prediction of 40 ms or `validateVelocity` on for a disabled controller; those values only
take effect again once the device is enabled (by choosing a steadiness level or switching glitch rejection on). This is tested natively with every
feature configured and the device disabled (test G2: output identical to input, no prediction, no velocity override). The same applies to
the headset's *Reject headset tracking spikes* switch (`hmd.enable`). The Advanced panel's *Process this device* tooltip says so.

Changing one control never changes the other, and never touches prediction, blend, confirmation time or the velocity settings. Specifics:

* **Custom is preserved.** Toggling glitch rejection never touches the filter parameters, so a Custom steadiness stays Custom (it is never
  replaced by Medium). Choosing *Off* only switches the two filters off and keeps the cutoffs; choosing a level overwrites the six filter
  parameters, because that is what the user asked for.
* **A disabled device displays Off / Off.** If `enable` is false the stored filter flags and strengths are stale. Enabling the device for one
  aspect explicitly keeps the other aspect off (enabling glitch rejection sets both filter flags false; choosing a level sets the strengths to
  0), so nothing lights up that the GUI did not show as on.
* **Remembered strengths.** Switching glitch rejection off stores 0 for both strengths and remembers the previous ones for this session;
  switching it on again restores them **exactly**: position-only (e.g. 0.9 / 0), rotation-only (e.g. 0 / 0.55: position rejection stays off) and the
  "rotation same as position" value (−1) are all restored as they were. A remembered set counts only if it describes rejection that was on (position
  above 0, or rotation above 0, where −1 means "same as position"); otherwise the driver defaults are used.
* **Left and right.** Basic edits are applied as an *operation* to each target controller: to both if they are linked, otherwise only to the one
  edited. They are never applied as a copy of left onto right, so each controller keeps its own custom values (a linked pair that currently
  shows different basic states is displayed as two rows with an explanation). Advanced edits of a linked pair set that one value on both. Turning
  *Link* on is the one explicit action that copies the left controller's settings to the right one.
* **The view shows effective state.** A controller with tracking-loss prediction on shows a notice in the basic view.
* **Compatibility.** Missing keys are interpreted like the driver does (`enable` missing = on, `rotationOutlierStrength` missing or negative =
  same as position, `validateVelocity` missing = on); a missing `diagnostics` block falls back to its defaults.

The logic is in `smoothing-profiles.ts` (plain TypeScript) and the real `SmoothingComponent` class is tested by driving the same methods the
template binds (see section 8).

## 5c. Diagnostics (`src/Tracking/PoseDiagnostics.{h,cpp}`)

Per sample and device, a ~450-byte frame is copied into a 1024-frame ring buffer in memory (raw PVR pose, `StatusFlags`, raw
velocities, stabilizer output, published pose and validity, stabilizer event bits, innovation and threshold, timestamps). Nothing is written
per sample. Anomalies detected on the **raw** and on the **published** pose independently of the stabilizer (deviation from the motion model
> 3/4 cm or 5°/8° for headset/controller, velocity inconsistent with the poses, status-flag change, backwards timestamp) and any stabilizer
event (spike held/rejected, relocation, reacquisition, loss, common-mode, velocity override, gap) cut a window (default 400 ms before,
300 ms after) which a background thread writes to `<config folder>/diagnostics/event-NNNN-<device>-<time>.csv`, plus one line in
`summary.csv`. Limits: one event per device per second, 40 per session. Counters (status-flag statistics, timestamp spacing, duplicate and
backwards timestamps, maximum innovations, **raw vs published velocity noise at rest**) are written to the driver log when the tracking
thread stops. Measured cost: see `Docs/PoseSmoothing-test-results.txt` section D6 (a few microseconds per sample).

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

**Simulated verification (synthetic pose sequences; this proves the logic, not the hardware):**

* `Tests/PoseStabilizerTests.cpp`: **295 checks pass** (g++ C++17, also with AddressSanitizer + UndefinedBehaviorSanitizer, ThreadSanitizer for
  the diagnostics writer thread, and `-Wall -Wextra -Wshadow -Wconversion`). Covers: headset spike rejection (10 cm for 2/12/30/80 ms still and
  moving, persistent relocation, genuine fast head motion with clean/noisy/stair-stepped sensors, bit-exact passthrough with filters off,
  independent position/rotation, filters-on-vs-off, velocity glitches, zero reported velocity), the root-cause regression (strength 0.4 passes a
  10 cm jump), controller jitter at rest and while aiming, hold continuity, velocity validation and consistency, 6 m/s whips with zero velocity,
  timestamp anomalies, short tracking losses and reacquisition per channel, sudden jumps, sustained relocations, transient vs persistent
  common-mode changes, the four GUI combinations at the stabilizer level (G1), raw position/rotation passthrough versus velocity override
  (V1), a disabled device ignoring every other setting (G2), zero intensity, and the diagnostics module (trigger classification, capture window, cooldown/cap, async writer).
  Regression R1 fails when the shared clock or the growing threshold is re-introduced (verified by mutation).
* `Tests/DriverScripts.Tests.ps1`: 40 checks for the install/rollback scripts (PowerShell 7 on Linux, fault-injecting `robocopy` stand-in).
* GUI (`npm run test:smoothing`, which also type-checks the app): `tests/smoothing-profiles.test.mjs` (13 tests: threshold formulas, GUI profiles equal
  the driver defaults parsed from `Config.h`, level and device-state detection, collapsed Advanced panel, no low-level controls in the basic
  view, every driver parameter reachable) and `tests/smoothing-component.test.mjs` (27 tests on the **real `SmoothingComponent` class**, bundled for
  Node with esbuild; only Angular Material, the Tauri plugins, the two services and three small UI widgets are stubbed). It checks every
  combination of the two controller controls (all initial states including Custom, partial filtering and a disabled device with stale values;
  every steadiness choice and glitch rejection on and off; linked and unlinked; left and right), the four rows of the behaviour table, custom
  preservation, remembered strengths (position-only, rotation-only, the −1 sentinel, through the disabled-device path and for linked controllers with
  different values), linked-but-different controllers, advanced edits on linked controllers, and older configurations with
  missing keys. Six deliberately re-introduced bugs (including the two reported ones) each make several of these tests fail.
  Not covered: rendering in a browser (there is no browser in the authoring environment); the template itself is only checked structurally.
* The Angular GUI builds in development and production configurations with the new strings translated (en, ja, zh-Hant). The production build
  prints a style-budget warning for the Smoothing page (97 bytes over 2 kB; three existing pages exceed it too).
* The native sources were syntax-checked with g++ (`-Wall -Wextra -pedantic`) against the real OpenVR and nlohmann/json headers and the
  pinned PVR commit `95c3f84`. New code avoids GCC-only constructs and `windows.h` macro conflicts; that is a review, not an MSVC compile.

**Not verified:** an MSVC build of the driver, the Tauri bundle, the PowerShell scripts with the real `robocopy`, any run in SteamVR, and
**everything about the hardware**: whether PVR reports glitches in the raw poses, what the status flags do, the real noise and velocity quality,
whether the controller desync originates in the raw input, and how the result feels in the headset. The three YouTube links could not be
accessed (see the investigation document), so nothing here is derived from them.
