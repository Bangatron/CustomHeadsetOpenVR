# Controller jitter smoothing

## V4 legacy migration contract

The reduced `poseSmoothing` schema contains only `enable` and `sensitivity` (0–100). This mapping is the contract for native and GUI
migration; correction settings and headset settings are not inputs to the migration.

| Legacy controller level | Legacy One Euro parameters (position min/beta; rotation min/beta) | New slider anchor |
| --- | --- | ---: |
| `light` | `2.5 / 60`; `3.0 / 6` | `0` |
| `medium` | `1.5 / 50`; `2.0 / 5` | `50` |
| `strong` | `0.8 / 30`; `1.0 / 3` | `100` |

The new toggle is migrated on only when the legacy global `enable` is explicitly `true`, the old global `intensity` is positive, both
controller objects are present, both device-level `enable` values are explicitly `true`, and each controller's position and rotation
filter switches are known booleans with at least one of the two switches on. Missing/unreliable enable state, a disabled controller,
global off or zero intensity, or correction-only settings migrates to off. Missing legacy intensity/mode use the V4 defaults (`1` and
`adaptive`). HMD configuration is ignored.

When the toggle can be enabled, sensitivity maps only if the legacy mode is adaptive, intensity is `1`, and both controllers' continuous
filter parameters match one of the three recognized sets within `1e-9` (including both channel switches on). Matching levels map to their
anchors; if they differ, the lower/less aggressive level is selected. Fixed mode, non-default intensity, or either controller being
custom, partial, or otherwise unrecognized uses the conservative `light` anchor (`0`). A persisted new-schema `sensitivity` key takes
precedence over all legacy fields; legacy correction settings are never loaded into runtime parameters.

## Runtime routing

`PimaxSlam.cpp` sends only left and right controller samples through `PoseStabilizer`, using separate filter instances and one shared
configuration. Disabled smoothing returns the controller pose and velocities unchanged. Validity checks prevent invalid channels from
updating filter history; there is no deadzone or movement threshold. Filtered velocity follows the same adaptive temporal filter as its
pose channel for SteamVR prediction consistency.

The HMD bypasses `PoseStabilizer` entirely. Its original `DriverPose_t` construction, validity rules, transforms and raw publication call
remain in the pre-existing HMD path and do not depend on either controller setting.

## Retained algorithm

Position uses an adaptive One Euro-style low-pass with one shared factor for the 3D vector. Rotation uses sign-safe quaternion SLERP;
angles are not converted to Euler coordinates. The estimated movement speed raises the cutoff as intentional motion accelerates, reducing
lag during slow movement and fast aiming/reversals. Large moves are accepted by the same continuous filter, not classified as glitches.

The slider ranges from `0` (lowest smoothing) to `100` (highest smoothing), interpolating between the V4 light, medium and strong parameter
anchors. The toggle bypasses filtering when off. No spike holding, relocation detection, tracking-loss prediction/reacquisition,
common-mode correction, or independent velocity validation is used.

## Legacy source cleanup

The compile-disabled correction-based implementation was removed from `PoseStabilizer.cpp`; the active continuous-filter implementation is
unchanged. The former compile-disabled native test runner was also removed; the current `main()` continues to run the migration and
controller-smoothing contract tests.

## Configuration and migration

The current native and GUI schema contains exactly two keys:

```json
{
  "enable": false,
  "sensitivity": 0
}
```

The sensitivity anchors preserve recognized V4 controller continuous-filter settings:

| Legacy level | Position min cutoff / beta | Rotation min cutoff / beta | Sensitivity |
| --- | --- | --- | ---: |
| `light` | `2.5 / 60` | `3.0 / 6` | `0` |
| `medium` | `1.5 / 50` | `2.0 / 5` | `50` |
| `strong` | `0.8 / 30` | `1.0 / 3` | `100` |

Migration enables the shared toggle only when the old global `enable` is explicitly true, both controller objects exist and are enabled,
and both of each controller's position/rotation filter flags are known booleans with at least one filter enabled. Missing or malformed
state, a disabled controller, global off, or correction-only configuration migrates to off. HMD and all correction values are ignored.

Sensitivity is mapped only when both controllers have both continuous filters enabled and all four One Euro values match a recognized
anchor (with a `1e-9` numeric tolerance). If levels differ, the lower/less aggressive anchor is selected. If either side is partial,
custom or unrecognized, sensitivity defaults to the conservative `light` anchor (`0`). A persisted new-schema `sensitivity` key always
takes precedence; malformed values use `0`, and valid values are clamped to `0`–`100`. Settings normalization strips obsolete V4 keys on
the GUI settings boundary and when saving.

## Verification

- Native synthetic suite: MSVC C++17 build of `Tests/PoseStabilizerTests.cpp` with `PoseStabilizer.cpp` and `PoseDiagnostics.cpp`; **215
  checks passed** for passthrough, independent controller state, jitter attenuation, slow motion, reversals, large moves, migration and
  HMD bypass. These are synthetic tests, not hardware tests.
- Native x64 build: `MSBuild.exe CustomHeadsetOpenVR.sln /m /p:Configuration=Release /p:Platform=x64 /p:SkipPostBuild=true /v:minimal`;
  passed. The post-build SteamVR deployment was skipped.
- GUI: `npm --prefix CustomHeadsetGUI run test:smoothing`; type-check and **12 active tests passed** for exact two-control UI, persistence,
  schema normalization, and V4 migration cases.
- Hardware testing was **not performed**.
