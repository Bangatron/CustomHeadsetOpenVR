# Tests and validation

Automated pose checks use deterministic synthetic inputs. They validate software behavior but do not validate tracking quality or usability
on a headset. Hardware testing was not performed.

## Native pose smoothing tests

`PoseStabilizerTests.cpp` exercises disabled raw passthrough, HMD bypass, controller history isolation, stationary jitter attenuation, slow
intentional motion, fast reversal, large deliberate movement, sensitivity anchors and V4 settings migration. The current native suite passed **215 checks**.

```text
cl /nologo /std:c++17 /O2 /EHsc /FoTests\ /Fe:Tests\PoseStabilizerTests.exe Tests\PoseStabilizerTests.cpp CustomHeadsetOpenVR\src\Tracking\PoseStabilizer.cpp CustomHeadsetOpenVR\src\Tracking\PoseDiagnostics.cpp
Tests\PoseStabilizerTests.exe
```

The standalone stabilizer and migration helper have no OpenVR/PVR runtime dependency. A CMake test target is also available:

```text
cmake -S Tests -B build-tests
cmake --build build-tests --config Release
ctest --test-dir build-tests -C Release --output-on-failure
```

## GUI smoothing tests

```text
npm --prefix CustomHeadsetGUI run test:smoothing
```

The command type-checks the Angular app, bundles the component for Node with esbuild, and runs 12 active tests covering the two-control
template, shared toggle/slider interactions, reload persistence, normalization of obsolete settings, V4 migration anchors and fallback
cases. Browser rendering was not tested.

## Other checks

The driver Release x64 solution build was run with `SkipPostBuild=true`; build success does not include SteamVR installation or hardware
validation. `DriverScripts.Tests.ps1` and the legacy investigation programs are not part of the controller smoothing test run.
