# Controller smoothing

Controller smoothing applies the existing adaptive temporal position and orientation filter to the PVR left and right controller poses. The two controllers have independent histories; HMD poses never enter this path. The default is disabled (`poseSmoothing.enable: false`, `poseSmoothing.sensitivity: 0`); sensitivity is clamped to 0–100 and can be changed live through the driver configuration generation.

Legacy per-controller adaptive settings are migrated only when both controllers and the global enable state match a recognized preset. Unknown or incomplete legacy settings migrate conservatively to disabled smoothing. New settings retain the shared enable and sensitivity values, including when a serializer omits the default sensitivity field.

Run the focused GUI regression suite with `npm run test:smoothing`. Run the consolidated native suite from a Visual Studio Developer PowerShell:

```powershell
msbuild Tests\ControllerSmoothingTests.vcxproj /t:Build /p:Configuration=Debug /p:Platform=x64
Tests\x64\Debug\ControllerSmoothingTests\ControllerSmoothingTests.exe
msbuild Tests\ControllerSmoothingTests.vcxproj /t:Build /p:Configuration=Release /p:Platform=x64
Tests\x64\Release\ControllerSmoothingTests\ControllerSmoothingTests.exe
```

The test project is intentionally standalone and is not part of `CustomHeadsetOpenVR.sln`.

## Independent updates and patch export

Rebase this branch independently after fetching upstream:

```powershell
git fetch upstream
git switch feature/controller-jitter-controls
git rebase upstream/main
```

To export the series outside the clone, run `git format-patch --binary upstream/main --output-directory <patch-directory> feature/controller-jitter-controls`. Apply it to a fresh upstream clone in filename order with `Get-ChildItem '<patch-directory>\*.patch' | Sort-Object Name | ForEach-Object { git am --3way --ignore-whitespace $_.FullName }`. The whitespace-tolerant application handles Windows CRLF checkouts. The series contains no PVR validity correction or tracking investigation code.