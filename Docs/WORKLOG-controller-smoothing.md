# Controller smoothing worklog

## Baseline and branch

- Branch: `feature/controller-jitter-controls`
- V4-derived baseline: `034663ef8d82cf384fe8cfecb1f6ea8ab0d74a68`
- GUI milestone: `210e5ae3c6e39047ca9ecd72d32404bf45ad4f8c` — pushed to `origin/feature/controller-jitter-controls`; remote SHA verified with `git ls-remote`.

## Verified milestone: GUI settings

- Replaced the smoothing page with one shared controller enable toggle and one 0–100 jitter-sensitivity slider.
- Added GUI-side legacy normalization for recognized `light`/`medium`/`strong` controller filter profiles; old HMD and correction values are ignored, unknown levels fall back to `0`, and new-schema values take precedence.
- Updated the settings service to normalize before and after deep-merge and before saving, so obsolete smoothing keys are not retained in normalized settings.
- Test command: `npm --prefix CustomHeadsetGUI run test:smoothing` — passed; Angular TypeScript check succeeded and all 12 active GUI/migration tests passed.
- `npm ci --no-audit --no-fund` was used to install the GUI lockfile dependencies; no package manifest or lockfile changes were made.

## Verified milestone: native controller smoothing

- Native/documentation commits: `43dbf90b4cf4b0cd9496034f482feee782a50ad6`, `1cf5859daacfdf81fe2354137006c77944840008`, and `7237492bc2af42fc194fe7d7d99f25934c415333` — pushed; latest SHA verified with `git ls-remote`.
- `PoseStabilizer` retains adaptive continuous position/rotation smoothing with independent device histories; `PimaxSlam.cpp` calls it only for left/right controllers and leaves HMD publication on the raw path.
- Native config contains only the shared `enable` and `sensitivity`; migration reads only legacy global/controller continuous-filter state and recognized controller anchors. HMD and correction values are ignored. Sensitivity mapping explicitly enables both controller device filters.
- Synthetic test command: MSVC `cl /nologo /std:c++17 /O2 /EHsc /FoTests\ /Fe:Tests\PoseStabilizerTests.exe Tests\PoseStabilizerTests.cpp CustomHeadsetOpenVR\src\Tracking\PoseStabilizer.cpp CustomHeadsetOpenVR\src\Tracking\PoseDiagnostics.cpp`, then `Tests\PoseStabilizerTests.exe` — **215 checks, 0 failed**.
- Build command: `cmd.exe /c call "C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat" && msbuild CustomHeadsetOpenVR.sln /m /p:Configuration=Release /p:Platform=x64 /p:SkipPostBuild=true /v:minimal` — exit code `0`, produced the x64 driver DLL. The normal post-build deployment was skipped because this environment has no SteamVR driver destination. Existing conversion warnings and a missing `vswhere.exe` notice were reported; no build errors occurred.
- Hardware testing was **not performed**.

## Verified cleanup milestone

- Removed the complete compile-disabled correction/glitch-rejection implementation from `PoseStabilizer.cpp`, including spike holding/rejection, relocation handling, loss prediction/reacquisition, common-mode tracking-space corrections, and velocity overrides. The active adaptive continuous-filter implementation is unchanged.
- Removed the former compile-disabled legacy test runner from `Tests/PoseStabilizerTests.cpp`; the active `main()` still runs `TestLegacySettingsMigration` and `TestControllerSmoothingContract`.
- Native MSVC C++17 synthetic suite: **215 checks, 0 failed**.
- GUI command: `npm --prefix CustomHeadsetGUI run test:smoothing` — TypeScript check succeeded and **12/12 tests passed**.
- Release x64 command: `MSBuild.exe CustomHeadsetOpenVR.sln /m /p:Configuration=Release /p:Platform=x64 /p:SkipPostBuild=true /v:minimal` — exit code `0`; post-build SteamVR deployment was skipped. Existing conversion/format warnings were reported in unrelated source files; no build errors occurred. The native compiler setup printed a non-fatal `vswhere.exe` lookup warning before initializing successfully.
- `.junie/AGENTS.md` is the persistent local project-instruction file (untracked); `.junie/plans/simplify-controller-jitter-smoothing.md` is transient session metadata with a `sessionId`. Neither is source-controlled or included in this commit.
- No changes from Main or the tracking worktree were imported. Hardware testing was not performed.

## Migration parity follow-up (2026-12-18)

- Preserved the published `feature/controller-jitter-controls` checkpoint and made this correction on the separate `fix/controller-smoothing-migration-parity` branch.
- Aligned GUI legacy intensity recognition with native `PoseSmoothingMigration::Near`: the default `1.0` anchor is accepted when the absolute difference is at most `1e-9`.
- Added matching native and GUI boundary tests for values just inside and outside the tolerance on both sides of `1.0`. With the old exact-equality gate restored, the GUI suite failed at the lower inside-boundary assertion (12 passed, 1 failed); the test callback stops at its first assertion failure. The native suite passed.
- Native MSVC C++17 suite: **219 checks, 0 failed**. GUI command `npm --prefix CustomHeadsetGUI run test:smoothing`: TypeScript check succeeded and **13/13 tests passed**.
- The tests are synthetic; no hardware testing was performed or needed for this settings migration change.