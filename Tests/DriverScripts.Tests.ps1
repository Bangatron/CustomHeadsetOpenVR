<#
Functional tests for Scripts/Install-PoseSmoothingDriver.ps1 and Scripts/Rollback-PoseSmoothingDriver.ps1.
Runs under PowerShell 7 on any OS: robocopy (Windows only) is replaced by a stand-in that emulates `/MIR` and can inject faults, and
all files live in a temporary folder. Run:  pwsh -NoProfile -File Tests/DriverScripts.Tests.ps1
#>
$ErrorActionPreference = 'Stop'
$scripts = Join-Path (Split-Path $PSScriptRoot -Parent) 'Scripts'
$install = Join-Path $scripts 'Install-PoseSmoothingDriver.ps1'
$rollback = Join-Path $scripts 'Rollback-PoseSmoothingDriver.ps1'
$global:failures = 0
$global:checks = 0
function Check([bool]$ok, [string]$msg) { $global:checks++; if (-not $ok) { $global:failures++; Write-Host "    FAIL  $msg" -ForegroundColor Red } }

# ---------------------------------------------------------------- fault injectable robocopy stand-in
$global:RcCalls = 0
$global:RcFault = @{}   # call number -> 'fail' (exit 16, partial copy) | 'incomplete' (exit 1, one file missing) | 'corrupt' (exit 1, one file damaged)
function robocopy {
  $switches = @('/MIR', '/R:2', '/W:1', '/NFL', '/NDL', '/NJH', '/NJS', '/NP')
  $a = @($args | Where-Object { $switches -notcontains $_ })
  $src = $a[0]; $dst = $a[1]
  $global:RcCalls++
  $fault = $global:RcFault[$global:RcCalls]
  New-Item -ItemType Directory -Force -Path $dst | Out-Null
  # emulate /MIR: make $dst identical to $src (delete extras, copy everything)
  Get-ChildItem -LiteralPath $dst -Force | Remove-Item -Recurse -Force
  Copy-Item -Path (Join-Path $src '*') -Destination $dst -Recurse -Force
  $files = @(Get-ChildItem -LiteralPath $dst -Recurse -File | Sort-Object FullName)
  switch ($fault) {
    'fail'       { if ($files.Count) { Remove-Item -LiteralPath $files[-1].FullName -Force }; $global:LASTEXITCODE = 16; return }
    'incomplete' { if ($files.Count) { Remove-Item -LiteralPath $files[0].FullName -Force }; $global:LASTEXITCODE = 1; return }
    'corrupt'    { if ($files.Count) { Set-Content -LiteralPath $files[0].FullName -Value 'corrupted' }; $global:LASTEXITCODE = 1; return }
  }
  $global:LASTEXITCODE = 1
}
$global:SteamVrRunning = $false
function Get-Process { if ($global:SteamVrRunning) { return [pscustomobject]@{ Name = 'vrserver' } } else { return @() } }
$global:FailSettingsCopy = $false

function New-Sandbox {
  $root = Join-Path ([System.IO.Path]::GetTempPath()) ("drvtest-" + [guid]::NewGuid().ToString('N').Substring(0, 8))
  $env:APPDATA = Join-Path $root 'appdata'
  $env:LOCALAPPDATA = Join-Path $root 'local'
  New-Item -ItemType Directory -Force -Path (Join-Path $env:APPDATA 'CustomHeadset'), $env:LOCALAPPDATA | Out-Null
  $installed = Join-Path $root 'SteamVR/drivers/CustomHeadsetOpenVR'
  $new = Join-Path $root 'out/CustomHeadsetOpenVR'
  foreach ($d in @($installed, $new)) { New-Item -ItemType Directory -Force -Path (Join-Path $d 'bin/win64'), (Join-Path $d 'resources') | Out-Null }
  Set-Content (Join-Path $installed 'driver.vrdrivermanifest') '{"name":"old"}'
  Set-Content (Join-Path $installed 'bin/win64/driver_old.dll') 'OLD-DLL'
  Set-Content (Join-Path $installed 'resources/a.json') '{"a":1}'
  Set-Content (Join-Path $installed 'resources/b.json') '{"b":1}'
  Set-Content (Join-Path $new 'driver.vrdrivermanifest') '{"name":"new"}'
  Set-Content (Join-Path $new 'bin/win64/driver_new.dll') 'NEW-DLL'
  Set-Content (Join-Path $new 'resources/a.json') '{"a":2}'
  Set-Content (Join-Path $env:APPDATA 'CustomHeadset/settings.json') '{"userSetting":true}'
  $global:RcCalls = 0; $global:RcFault = @{}; $global:SteamVrRunning = $false
  return [pscustomobject]@{ Root = $root; Installed = $installed; New = $new; Settings = (Join-Path $env:APPDATA 'CustomHeadset/settings.json') }
}
function Snapshot([string]$dir) { (Get-ChildItem -LiteralPath $dir -Recurse -File | Sort-Object FullName | ForEach-Object { $_.FullName.Substring($dir.Length) + ':' + (Get-FileHash -LiteralPath $_.FullName).Hash }) -join '|' }
function RunScript([string]$script, [hashtable]$params) {
  $out = & $script @params *>&1 | Out-String
  return [pscustomobject]@{ Code = $LASTEXITCODE; Text = $out }
}

Write-Host '[1] successful install, then rollback restores driver and settings'
$s = New-Sandbox; $orig = Snapshot $s.Installed; $newSnap = Snapshot $s.New
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 0) "install exit code $($r.Code): $($r.Text)"
Check ((Snapshot $s.Installed) -eq $newSnap) 'installed driver must equal new build'
Check (Test-Path (Join-Path $env:APPDATA 'CustomHeadset/backups/LATEST.txt')) 'LATEST.txt written'
Set-Content $s.Settings '{"userSetting":false,"poseSmoothing":{"enable":true}}'
$r = RunScript $rollback @{}
Check ($r.Code -eq 0) "rollback exit code $($r.Code): $($r.Text)"
Check ((Snapshot $s.Installed) -eq $orig) 'rollback must restore the original driver exactly'
Check ((Get-Content $s.Settings -Raw).Trim() -eq '{"userSetting":true}') 'rollback must restore settings.json'

Write-Host '[2] rollback -KeepSettings preserves the current settings.json'
$s = New-Sandbox
$null = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Set-Content $s.Settings '{"mine":1}'
$r = RunScript $rollback @{ KeepSettings = $true }
Check ($r.Code -eq 0) 'rollback -KeepSettings exit code'
Check ((Get-Content $s.Settings -Raw).Trim() -eq '{"mine":1}') '-KeepSettings must not touch settings.json'

Write-Host '[3] same folder and nested folders are refused, nothing changes'
$s = New-Sandbox; $orig = Snapshot $s.Installed
$r = RunScript $install @{ NewDriverDir = $s.Installed; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1 -and $r.Text -match 'same or nested') "same dir: code $($r.Code)"
Check ($global:RcCalls -eq 0 -and (Snapshot $s.Installed) -eq $orig) 'same dir: nothing may be copied'
$r = RunScript $install @{ NewDriverDir = $s.Installed; InstalledDriverDir = ($s.Installed + '/') }
Check ($r.Code -eq 1) 'same dir with trailing separator'
$nested = Join-Path $s.Installed 'newbuild'; New-Item -ItemType Directory -Force -Path $nested | Out-Null
Copy-Item (Join-Path $s.New '*') $nested -Recurse
$orig = Snapshot $s.Installed
$r = RunScript $install @{ NewDriverDir = $nested; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1 -and $r.Text -match 'same or nested') 'nested new dir must be refused'
Check ((Snapshot $s.Installed) -eq $orig -and $global:RcCalls -eq 0) 'nested: nothing changed'

Write-Host '[4] backup failure aborts before anything is replaced'
$s = New-Sandbox; $orig = Snapshot $s.Installed; $global:RcFault = @{ 1 = 'fail' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1) "exit code $($r.Code)"
Check ((Snapshot $s.Installed) -eq $orig) 'installed driver must be untouched'
Check ($global:RcCalls -eq 1) 'must not attempt the install copy after a failed backup'

Write-Host '[5] a backup that "succeeds" but is incomplete is detected before replacing'
$s = New-Sandbox; $orig = Snapshot $s.Installed; $global:RcFault = @{ 1 = 'incomplete' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1 -and $r.Text -match 'backup is not complete') "exit $($r.Code): $($r.Text)"
Check ((Snapshot $s.Installed) -eq $orig -and $global:RcCalls -eq 1) 'installed driver untouched, no install copy attempted'
$s = New-Sandbox; $global:RcFault = @{ 1 = 'corrupt' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1 -and $r.Text -match 'backup is not complete') 'corrupted backup content must be detected (hash)'

Write-Host '[6] install copy fails -> original restored AND verified, honestly reported'
$s = New-Sandbox; $orig = Snapshot $s.Installed; $global:RcFault = @{ 2 = 'fail' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1) "exit code $($r.Code)"
Check ($r.Text -match 'original driver was restored and verified') 'must report the verified restore'
Check ((Snapshot $s.Installed) -eq $orig) 'installed driver must equal the original again'

Write-Host '[7] install copy corrupts a file -> detected by verification, restored'
$s = New-Sandbox; $orig = Snapshot $s.Installed; $global:RcFault = @{ 2 = 'corrupt' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1 -and $r.Text -match 'does not match the new build') "exit $($r.Code): $($r.Text)"
Check ((Snapshot $s.Installed) -eq $orig) 'original restored after failed verification'

Write-Host '[8] install fails AND restore fails -> never claims success, prints backup location (exit 2)'
$s = New-Sandbox; $global:RcFault = @{ 2 = 'fail'; 3 = 'fail' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 2) "exit code $($r.Code)"
Check ($r.Text -match 'AUTOMATIC RESTORE ALSO FAILED') 'must say the restore failed'
Check ($r.Text -notmatch 'original driver was restored') 'must NOT claim the original was restored'
$bk = (Get-Content (Join-Path $env:APPDATA 'CustomHeadset/backups/LATEST.txt') -Raw).Trim()
Check ($r.Text.Contains($bk)) 'must print the backup directory'
Check (Test-Path (Join-Path $bk 'driver/driver.vrdrivermanifest')) 'the backup must still be intact for manual recovery'
Write-Host '    restore reports success but leaves an incomplete driver:'
$s = New-Sandbox; $global:RcFault = @{ 2 = 'fail'; 3 = 'incomplete' }
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 2 -and $r.Text -notmatch 'original driver was restored') 'a restore that does not verify must be reported as failed'

Write-Host '[9] rollback refuses a damaged backup and does not touch the installed driver'
$s = New-Sandbox
$null = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
$bk = (Get-Content (Join-Path $env:APPDATA 'CustomHeadset/backups/LATEST.txt') -Raw).Trim()
Set-Content (Join-Path $bk 'driver/resources/a.json') 'tampered'
$cur = Snapshot $s.Installed; $calls = $global:RcCalls
$r = RunScript $rollback @{}
Check ($r.Code -eq 1 -and $r.Text -match 'backup is damaged') "exit $($r.Code): $($r.Text)"
Check ((Snapshot $s.Installed) -eq $cur -and $global:RcCalls -eq $calls) 'installed driver untouched'

Write-Host '[10] rollback restore failure is reported as failure'
$s = New-Sandbox; $orig = Snapshot $s.Installed
$null = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
$global:RcFault = @{ ($global:RcCalls + 1) = 'fail' }
$r = RunScript $rollback @{}
Check ($r.Code -eq 2) "exit code $($r.Code)"
Check ($r.Text -match 'ROLLBACK FAILED' -and $r.Text -notmatch 'Rollback complete') 'must report failure and not completion'
$bk = (Get-Content (Join-Path $env:APPDATA 'CustomHeadset/backups/LATEST.txt') -Raw).Trim()
Check ($r.Text.Contains($bk)) 'must print the backup location'
$s = New-Sandbox; $null = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
$global:RcFault = @{ ($global:RcCalls + 1) = 'incomplete' }
$r = RunScript $rollback @{}
Check ($r.Code -eq 2 -and $r.Text -notmatch 'Rollback complete') 'a rollback whose result does not verify must fail'

Write-Host '[11] SteamVR running and WhatIf'
$s = New-Sandbox; $orig = Snapshot $s.Installed; $global:SteamVrRunning = $true
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
Check ($r.Code -eq 1 -and $r.Text -match 'SteamVR is running' -and $global:RcCalls -eq 0) 'install must refuse while SteamVR runs'
$global:SteamVrRunning = $false
$r = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed; WhatIf = $true }
Check ($r.Code -eq 0 -and $global:RcCalls -eq 0 -and (Snapshot $s.Installed) -eq $orig) 'WhatIf must change nothing'

Write-Host '[12] driver restored but settings.json cannot be restored -> distinct exit code 3'
$s = New-Sandbox; $null = RunScript $install @{ NewDriverDir = $s.New; InstalledDriverDir = $s.Installed }
function Copy-Item { if ($global:FailSettingsCopy -and ($args -join ' ') -match 'settings\.json') { throw 'disk full' } Microsoft.PowerShell.Management\Copy-Item @args }
$global:FailSettingsCopy = $true
$r = RunScript $rollback @{}
$global:FailSettingsCopy = $false
Remove-Item Function:\Copy-Item
Check ($r.Code -eq 3 -and $r.Text -match 'settings.json could NOT be restored') "exit $($r.Code): $($r.Text)"
Check ($r.Text -match 'Driver restored and verified') 'the successful driver restore is still reported'

Write-Host "`n$($global:checks) checks, $($global:failures) failed"
exit ($(if ($global:failures) { 1 } else { 0 }))
