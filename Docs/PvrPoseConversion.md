# PVR pose conversion

`PvrPoseConversion::ConvertPose` converts the current PVR sample and its status flags into an OpenVR tracking result. Full positional tracking requires current orientation and position validity; current orientation without position validity produces rotation-only tracking, and missing orientation validity produces an invalid/out-of-range pose. The helper copies current pose channels and timestamps without prediction, position holding, spike rejection, or smoothing. Controller indices remain left hand 0 and right hand 1; controller model offsets stay in `driverFromHead` rather than being folded into the PVR position.

The helper is independent of the PVR SDK and is covered by the standalone `PvrPoseConversionTests` project. Run it from a Visual Studio Developer PowerShell:

```powershell
msbuild Tests\PvrPoseConversionTests.vcxproj /t:Build /p:Configuration=Debug /p:Platform=x64
Tests\x64\Debug\PvrPoseConversionTests\PvrPoseConversionTests.exe
msbuild Tests\PvrPoseConversionTests.vcxproj /t:Build /p:Configuration=Release /p:Platform=x64
Tests\x64\Release\PvrPoseConversionTests\PvrPoseConversionTests.exe
```

This source-level correction does not establish or fix incorrect but valid coordinates produced upstream by PVR; Dream Air hardware validation remains necessary.

## Independent updates and patch export

Rebase this branch independently after fetching upstream:

```powershell
git fetch upstream
git switch fix/sboys-controller-tracking
git rebase upstream/main
```

To export the series outside the clone, run `git format-patch --binary upstream/main --output-directory <patch-directory> fix/sboys-controller-tracking`. Apply it to a fresh upstream clone in filename order with `Get-ChildItem '<patch-directory>\*.patch' | Sort-Object Name | ForEach-Object { git am --3way --ignore-whitespace $_.FullName }`. The whitespace-tolerant application handles Windows CRLF checkouts. The series contains no smoothing runtime, configuration, migration, GUI, or tests.