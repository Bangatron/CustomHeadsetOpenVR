# Tests and investigation tools

Everything here is **simulation**. It proves the logic of the stabilizer, the diagnostics and the GUI profile code against synthetic pose
sequences. It does not prove anything about the Dream Air hardware.

## Stabilizer + diagnostics (`PoseStabilizerTests.cpp`, 295 checks)

`PoseStabilizer` and `PoseDiagnostics` have no OpenVR/PVR/DirectX dependency, so the tests build with any C++17 compiler.
The diagnostics writer thread needs a thread library.

```
# Windows, Developer Command Prompt (MSVC)
cl /std:c++17 /O2 /EHsc Tests\PoseStabilizerTests.cpp CustomHeadsetOpenVR\src\Tracking\PoseStabilizer.cpp CustomHeadsetOpenVR\src\Tracking\PoseDiagnostics.cpp /Fe:PoseStabilizerTests.exe
PoseStabilizerTests.exe

# CMake (any platform)
cmake -S Tests -B build-tests && cmake --build build-tests --config Release && ctest --test-dir build-tests -C Release --output-on-failure

# g++/clang
g++ -std=c++17 -O2 -pthread Tests/PoseStabilizerTests.cpp CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp CustomHeadsetOpenVR/src/Tracking/PoseDiagnostics.cpp -o PoseStabilizerTests && ./PoseStabilizerTests
```

Exit code 0 = all checks passed. `--csv <dir>` also writes per-scenario traces (truth, raw, output) for plotting. A reference run is in
`Docs/PoseSmoothing-test-results.txt`. Sections: 0-14 (original suite and profile table), 15 and following: R1 regression, H1-H9 headset spike
rejection, C1-C6 controller behaviours, M1-M2 transient/persistent common-mode, D1-D6 diagnostics.

## Install / rollback scripts (`DriverScripts.Tests.ps1`, 40 checks)

Needs PowerShell 7. Uses a fault-injecting stand-in for `robocopy` and a temporary folder; never touches a real SteamVR or `%APPDATA%`.
The real `robocopy` on Windows is not exercised.

```
pwsh -NoProfile -File Tests/DriverScripts.Tests.ps1
```

## GUI (`CustomHeadsetGUI/tests`, 40 tests)

```
cd CustomHeadsetGUI && npm run test:smoothing
```

Type-checks the app, bundles the code under test with esbuild (`tests/build.mjs`) and runs two files with Node's test runner:

* `smoothing-profiles.test.mjs`: logic module and page structure (collapsed Advanced panel, no sliders in the basic view, every driver parameter
  reachable, GUI profiles equal the driver defaults parsed from `Config.h`).
* `smoothing-component.test.mjs`: the **real `SmoothingComponent` class** instantiated in an Angular injection context with fake services.
  Every combination of *Controller steadiness* and *Reject controller tracking glitches*, in both directions, linked and unlinked, left and right.

## Investigation programs (not part of the test run)

* `InvestigationBeforeAfter.cpp`: leakage of transient jumps into the published pose, old vs new stabilizer (see
  `Docs/ControllerDesyncInvestigation.md`). The old stabilizer is commit `7b7ccae`.
* `FalseRejectionSweep.cpp`: number of samples wrongly held out as spikes on *legitimate* fast motion for strengths 0.5 to 1.0, with accurate,
  zero, half and late device velocity, noisy and stair-stepped sensors.
