<#
.SYNOPSIS
  Installs a locally built CustomHeadsetOpenVR driver over the installed one, only after a verified backup exists.

.DESCRIPTION
  * Nothing here runs automatically; build.js passes SkipPostBuild=true so builds never touch SteamVR.
  * Refuses to run while SteamVR is running.
  * Refuses when the new and installed driver folders are the same or nested inside each other.
  * Backs up the installed driver folder and settings.json to  %APPDATA%\CustomHeadset\backups\<timestamp>\
    (outside SteamVR's drivers folder, so SteamVR never sees the backup as a second driver) and VERIFIES the backup
    (every file's relative path, size and SHA-256) before anything is replaced.
  * After copying, verifies the installed driver matches the new build file for file.
  * If the copy or the verification fails it restores the backup, verifies THAT too, and only then reports that the original
    driver is back. If restoring fails it says so, and prints the backup location for manual recovery (exit code 2).
  * settings.json, distortion profiles and Pimax EVO / OpenPort configuration are never modified by installing.

.PARAMETER NewDriverDir
  Folder with the newly built driver (contains driver.vrdrivermanifest).

.PARAMETER InstalledDriverDir
  The currently installed driver folder. Auto-detected from openvrpaths.vrpath and the default SteamVR location when omitted.

.PARAMETER WhatIf
  Run all checks and show the plan, but change nothing.

.NOTES
  Exit codes: 0 success, 1 failed before or without changing the installed driver (or failed and the original was restored),
  2 the install failed AND the automatic restore failed (manual recovery needed).
#>
[CmdletBinding(SupportsShouldProcess = $true)]
param(
  [Parameter(Mandatory = $true)][string]$NewDriverDir,
  [string]$InstalledDriverDir
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'PoseSmoothingDriverCommon.ps1')

function Find-InstalledDriver {
  $candidates = @()
  if ($env:LOCALAPPDATA) {
    $vrpaths = Join-Path (Join-Path (Join-Path $env:LOCALAPPDATA 'openvr') '') 'openvrpaths.vrpath'
    if (Test-Path -LiteralPath $vrpaths) {
      $json = Get-Content -LiteralPath $vrpaths -Raw | ConvertFrom-Json
      foreach ($d in @($json.external_drivers)) { if ($d -match 'CustomHeadset') { $candidates += $d } }
      foreach ($r in @($json.runtime)) { $candidates += (Join-Path (Join-Path $r 'drivers') 'CustomHeadsetOpenVR') }
    }
  }
  $candidates += 'C:\Program Files (x86)\Steam\steamapps\common\SteamVR\drivers\CustomHeadsetOpenVR'
  foreach ($c in $candidates) { if ($c -and (Test-Path -LiteralPath (Join-Path $c 'driver.vrdrivermanifest'))) { return $c } }
  return $null
}

try {
  # ---------------------------------------------------------------- 1. validate everything before touching anything
  if (-not (Test-Path -LiteralPath (Join-Path $NewDriverDir 'driver.vrdrivermanifest'))) { throw "NewDriverDir '$NewDriverDir' does not contain driver.vrdrivermanifest." }
  if (-not (Get-ChildItem -LiteralPath $NewDriverDir -Recurse -File -Filter *.dll -ErrorAction SilentlyContinue | Select-Object -First 1)) { throw "NewDriverDir '$NewDriverDir' contains no .dll files; this does not look like a built driver." }
  if (-not $InstalledDriverDir) { $InstalledDriverDir = Find-InstalledDriver }
  if (-not $InstalledDriverDir -or -not (Test-Path -LiteralPath (Join-Path $InstalledDriverDir 'driver.vrdrivermanifest'))) { throw 'Could not find the installed driver (no driver.vrdrivermanifest). Pass -InstalledDriverDir explicitly.' }
  $NewDriverDir = Get-FullPathNormalized $NewDriverDir
  $InstalledDriverDir = Get-FullPathNormalized $InstalledDriverDir
  if (Test-SameOrNested $NewDriverDir $InstalledDriverDir) { throw "The new driver folder and the installed driver folder are the same or nested inside each other ('$NewDriverDir' / '$InstalledDriverDir'). Refusing to mirror a folder onto itself." }
  Assert-SafeMirrorTarget $InstalledDriverDir 'the installed driver folder'
  if (Test-SteamVrRunning) { throw 'SteamVR is running. Close SteamVR completely and try again.' }

  $stamp = Get-Date -Format 'yyyyMMdd-HHmmss'
  $configDir = Join-Path $env:APPDATA 'CustomHeadset'
  $backupsRoot = Join-Path $configDir 'backups'
  $backupDir = Join-Path $backupsRoot $stamp
  if (Test-SameOrNested $backupDir $InstalledDriverDir) { throw "The backup location '$backupDir' would be inside or contain the installed driver folder." }
  Write-Host "Installed driver : $InstalledDriverDir"
  Write-Host "New driver       : $NewDriverDir"
  Write-Host "Backup           : $backupDir"

  if (-not $PSCmdlet.ShouldProcess($InstalledDriverDir, 'Back up, then replace the driver')) { Write-Host 'Checks passed. Nothing was changed (WhatIf).'; exit 0 }

  # ---------------------------------------------------------------- 2. back up and verify the backup before replacing anything
  $backupDriver = Join-Path $backupDir 'driver'
  New-Item -ItemType Directory -Force -Path $backupDriver | Out-Null
  if (-not (Invoke-Mirror $InstalledDriverDir $backupDriver)) { throw "Backing up the installed driver failed. Nothing was changed. (Partial backup: $backupDir)" }
  $installedManifest = @(Get-DirManifest $InstalledDriverDir)
  $backupManifest = @(Get-DirManifest $backupDriver)
  if ($installedManifest.Count -eq 0) { throw 'The installed driver folder is empty; refusing to continue.' }
  $problems = Compare-DirManifest $installedManifest $backupManifest
  if ($problems.Count -gt 0) { throw ("The backup is not complete, so nothing was changed. First problems:`n  " + (($problems | Select-Object -First 5) -join "`n  ")) }

  $settingsFile = Join-Path $configDir 'settings.json'
  $settingsBacked = $false
  if (Test-Path -LiteralPath $settingsFile) {
    Copy-Item -LiteralPath $settingsFile -Destination (Join-Path $backupDir 'settings.json') -Force
    if ((Get-FileHash -LiteralPath $settingsFile).Hash -ne (Get-FileHash -LiteralPath (Join-Path $backupDir 'settings.json')).Hash) { throw 'Backing up settings.json failed verification. Nothing was changed.' }
    $settingsBacked = $true
  }
  $backupManifest | ConvertTo-Json -Depth 3 | Set-Content -LiteralPath (Join-Path $backupDir 'manifest.json') -Encoding UTF8
  [pscustomobject]@{ installedDriverDir = $InstalledDriverDir; created = $stamp; settingsBackedUp = $settingsBacked; fileCount = $backupManifest.Count } |
    ConvertTo-Json | Set-Content -LiteralPath (Join-Path $backupDir 'restore.json') -Encoding UTF8
  Set-Content -LiteralPath (Join-Path $backupsRoot 'LATEST.txt') -Value $backupDir
  Write-Host "Backup verified  : $($backupManifest.Count) files (size + SHA-256)"

  # ---------------------------------------------------------------- 3. replace and verify; on any failure restore and verify the restore
  $newManifest = @(Get-DirManifest $NewDriverDir)
  $installOk = $false
  $installError = $null
  try {
    if (-not (Invoke-Mirror $NewDriverDir $InstalledDriverDir)) { throw 'Copying the new driver failed.' }
    $mismatch = Compare-DirManifest $newManifest @(Get-DirManifest $InstalledDriverDir)
    if ($mismatch.Count -gt 0) { throw ("The installed driver does not match the new build after copying. First problems:`n  " + (($mismatch | Select-Object -First 5) -join "`n  ")) }
    $installOk = $true
  } catch {
    $installError = $_.Exception.Message
  }

  if ($installOk) {
    Write-Host "`nInstalled and verified ($($newManifest.Count) files). Backup: $backupDir"
    Write-Host 'Roll back at any time with: .\Scripts\Rollback-PoseSmoothingDriver.ps1'
    exit 0
  }

  Write-Warning "Install failed: $installError"
  Write-Warning 'Restoring the backup...'
  $restored = $false
  try {
    if (Invoke-Mirror $backupDriver $InstalledDriverDir) {
      $after = Compare-DirManifest $backupManifest @(Get-DirManifest $InstalledDriverDir)
      $restored = ($after.Count -eq 0)
      if (-not $restored) { Write-Warning ("Restored driver does not match the backup:`n  " + (($after | Select-Object -First 5) -join "`n  ")) }
    }
  } catch { Write-Warning "Restore raised an error: $($_.Exception.Message)" }

  if ($restored) {
    Write-Host "`nThe install failed, but the original driver was restored and verified against the backup." -ForegroundColor Yellow
    Write-Host "Reason: $installError" -ForegroundColor Yellow
    Write-Host "Backup kept at: $backupDir"
    exit 1
  }
  Write-Host "`nINSTALL FAILED AND THE AUTOMATIC RESTORE ALSO FAILED. The driver folder may be incomplete or mixed." -ForegroundColor Red
  Write-Host "Reason for the install failure: $installError" -ForegroundColor Red
  Write-ManualRecovery $backupDir $InstalledDriverDir
  exit 2
} catch {
  Write-Host "`nERROR: $($_.Exception.Message)" -ForegroundColor Red
  Write-Verbose $_.ScriptStackTrace
  Write-Host 'The installed driver was not modified unless a message above says otherwise.' -ForegroundColor Red
  exit 1
}
