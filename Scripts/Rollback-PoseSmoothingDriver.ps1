<#
.SYNOPSIS
  Restores the driver (and settings.json) saved by Install-PoseSmoothingDriver.ps1, and verifies the result.

.PARAMETER BackupDir
  A specific backup folder. Defaults to the most recent one (%APPDATA%\CustomHeadset\backups\LATEST.txt).

.PARAMETER KeepSettings
  Do not restore settings.json (keeps the settings you have now, including any smoothing settings; drivers that do not know
  the poseSmoothing key ignore it).

.NOTES
  The backup is verified against its recorded manifest (path, size, SHA-256) BEFORE the installed driver is touched, and the
  restored driver is verified afterwards. Failure is reported as failure.
  Exit codes: 0 success; 1 nothing was changed (bad backup, SteamVR running, ...); 2 restore failed and the driver folder may
  be incomplete; 3 the driver was restored and verified but settings.json could not be restored.
#>
[CmdletBinding(SupportsShouldProcess = $true)]
param([string]$BackupDir, [switch]$KeepSettings)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'PoseSmoothingDriverCommon.ps1')

$installedDir = $null
try {
  $configDir = Join-Path $env:APPDATA 'CustomHeadset'
  if (-not $BackupDir) {
    $latest = Join-Path (Join-Path $configDir 'backups') 'LATEST.txt'
    if (-not (Test-Path -LiteralPath $latest)) { throw 'No backup found (LATEST.txt is missing). Pass -BackupDir.' }
    $BackupDir = (Get-Content -LiteralPath $latest -Raw).Trim()
  }
  $restoreInfoFile = Join-Path $BackupDir 'restore.json'
  $manifestFile = Join-Path $BackupDir 'manifest.json'
  $backupDriver = Join-Path $BackupDir 'driver'
  if (-not (Test-Path -LiteralPath $restoreInfoFile) -or -not (Test-Path -LiteralPath $manifestFile) -or -not (Test-Path -LiteralPath $backupDriver)) { throw "'$BackupDir' is not a complete backup (restore.json, manifest.json or driver folder missing)." }
  $info = Get-Content -LiteralPath $restoreInfoFile -Raw | ConvertFrom-Json
  $installedDir = Get-FullPathNormalized $info.installedDriverDir
  Assert-SafeMirrorTarget $installedDir 'the installed driver folder'
  if (Test-SameOrNested $backupDriver $installedDir) { throw 'The backup and the installed driver folder are the same or nested inside each other.' }
  if (Test-SteamVrRunning) { throw 'SteamVR is running. Close it first.' }

  # verify the backup BEFORE the installed driver is touched
  $manifest = @(Get-Content -LiteralPath $manifestFile -Raw | ConvertFrom-Json)
  if ($manifest.Count -eq 0) { throw 'The backup manifest is empty.' }
  $bad = Compare-DirManifest $manifest @(Get-DirManifest $backupDriver)
  if ($bad.Count -gt 0) { throw ("The backup is damaged; the installed driver was NOT touched. First problems:`n  " + (($bad | Select-Object -First 5) -join "`n  ")) }
  Write-Host "Backup verified  : $($manifest.Count) files"
  Write-Host "Restoring to     : $installedDir"

  if (-not $PSCmdlet.ShouldProcess($installedDir, "Restore the driver from $BackupDir")) { Write-Host 'Checks passed. Nothing was changed (WhatIf).'; exit 0 }
} catch {
  Write-Host "`nERROR: $($_.Exception.Message)" -ForegroundColor Red
  Write-Host 'Nothing was changed.' -ForegroundColor Red
  exit 1
}

# ---- restore the driver and verify the result
$driverOk = $false
try {
  if (Invoke-Mirror $backupDriver $installedDir) {
    $after = Compare-DirManifest $manifest @(Get-DirManifest $installedDir)
    $driverOk = ($after.Count -eq 0)
    if (-not $driverOk) { Write-Warning ("Restored driver does not match the backup:`n  " + (($after | Select-Object -First 5) -join "`n  ")) }
  }
} catch { Write-Warning "Restore raised an error: $($_.Exception.Message)" }

if (-not $driverOk) {
  Write-Host "`nROLLBACK FAILED. The driver folder may be incomplete or contain a mix of files." -ForegroundColor Red
  Write-ManualRecovery $BackupDir $installedDir
  exit 2
}
Write-Host "Driver restored and verified ($($manifest.Count) files)." -ForegroundColor Green

# ---- settings.json (optional)
if (-not $KeepSettings) {
  $backedUp = Join-Path $BackupDir 'settings.json'
  if (Test-Path -LiteralPath $backedUp) {
    try {
      $target = Join-Path $configDir 'settings.json'
      Copy-Item -LiteralPath $backedUp -Destination $target -Force
      if ((Get-FileHash -LiteralPath $backedUp).Hash -ne (Get-FileHash -LiteralPath $target).Hash) { throw 'verification after copy failed' }
      Write-Host 'settings.json restored and verified.' -ForegroundColor Green
    } catch {
      Write-Host "`nThe driver was restored, but settings.json could NOT be restored: $($_.Exception.Message)" -ForegroundColor Yellow
      Write-Host "Your backed up settings are still at: $backedUp" -ForegroundColor Yellow
      exit 3
    }
  } else {
    Write-Host 'No settings.json was saved in this backup; leaving settings.json as it is.'
  }
} else {
  Write-Host 'settings.json left untouched (-KeepSettings).'
}
Write-Host 'Rollback complete.'
exit 0
