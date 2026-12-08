# Pose stabilizer tests

`PoseStabilizerTests.cpp` exercises `CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.{h,cpp}` with synthetic pose
sequences. The stabilizer has no OpenVR/PVR/DirectX dependency, so the tests build with any C++17 compiler.

```
# Windows, Developer Command Prompt (MSVC)
cl /std:c++17 /O2 /EHsc Tests\PoseStabilizerTests.cpp CustomHeadsetOpenVR\src\Tracking\PoseStabilizer.cpp /Fe:PoseStabilizerTests.exe
PoseStabilizerTests.exe

# or CMake (any platform)
cmake -S Tests -B build-tests && cmake --build build-tests --config Release && ctest --test-dir build-tests -C Release --output-on-failure

# or g++/clang
g++ -std=c++17 -O2 Tests/PoseStabilizerTests.cpp CustomHeadsetOpenVR/src/Tracking/PoseStabilizer.cpp -o PoseStabilizerTests && ./PoseStabilizerTests
```

`PoseStabilizerTests --csv <dir>` additionally writes per-scenario CSV traces (truth, raw, output) for plotting.
Exit code 0 means every check passed. `Docs/PoseSmoothing-test-results.txt` holds the output of a reference run.

## Install / rollback script tests

`DriverScripts.Tests.ps1` runs `Scripts/Install-PoseSmoothingDriver.ps1` and `Scripts/Rollback-PoseSmoothingDriver.ps1` in a
temporary sandbox with a fault-injecting stand-in for `robocopy` (failed, silently incomplete and corrupted copies, failed restores)
and a mocked SteamVR process check. It needs PowerShell 7 (`pwsh`) and runs on any OS:

```
pwsh -NoProfile -File Tests/DriverScripts.Tests.ps1
```

It never touches a real SteamVR or `%APPDATA%`. The real `robocopy` on Windows is not exercised by this test.
