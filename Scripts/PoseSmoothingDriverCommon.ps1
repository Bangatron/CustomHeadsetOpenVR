# Shared helpers for Install-PoseSmoothingDriver.ps1 and Rollback-PoseSmoothingDriver.ps1. Dot-sourced, not run directly.
# Written to be path-separator neutral (Join-Path only) so the logic can also be exercised on non-Windows hosts.

function Get-FullPathNormalized([string]$Path) {
  $full = [System.IO.Path]::GetFullPath($Path)
  $root = [System.IO.Path]::GetPathRoot($full)
  if ($full.Length -gt $root.Length) { $full = $full.TrimEnd([char]'\', [char]'/') }
  return $full
}

# True when both paths are the same folder, or one is inside the other. /MIR between such folders would destroy data.
function Test-SameOrNested([string]$A, [string]$B) {
  $a = Get-FullPathNormalized $A
  $b = Get-FullPathNormalized $B
  $sep = [System.IO.Path]::DirectorySeparatorChar
  $cmp = [System.StringComparison]::OrdinalIgnoreCase
  if ($a.Equals($b, $cmp)) { return $true }
  if ($b.StartsWith($a + $sep, $cmp)) { return $true }
  if ($a.StartsWith($b + $sep, $cmp)) { return $true }
  return $false
}

# Refuses folders that must never be the target of a mirror operation (drive roots, very shallow paths).
function Assert-SafeMirrorTarget([string]$Path, [string]$What) {
  $full = Get-FullPathNormalized $Path
  $root = [System.IO.Path]::GetPathRoot($full)
  $depth = ($full.Substring($root.Length).Split([char]'\', [char]'/') | Where-Object { $_ }).Count
  if ($depth -lt 2) { throw "Refusing to use '$full' as ${What}: the path is a drive root or too shallow." }
}

# Relative path + size + SHA-256 of every file below $Dir, sorted. Used to prove that a copy is complete.
function Get-DirManifest([string]$Dir) {
  $root = Get-FullPathNormalized $Dir
  $prefixLen = $root.Length + 1
  Get-ChildItem -LiteralPath $root -Recurse -File -Force | Sort-Object FullName | ForEach-Object {
    [pscustomobject]@{
      Path = $_.FullName.Substring($prefixLen).Replace('\', '/')
      Size = [int64]$_.Length
      Hash = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash
    }
  }
}

# Returns a list of human readable differences between two manifests (empty list = identical).
function Compare-DirManifest($Expected, $Actual) {
  $diffs = New-Object System.Collections.Generic.List[string]
  $act = @{}
  foreach ($f in @($Actual)) { $act[$f.Path.ToLowerInvariant()] = $f }
  $exp = @{}
  foreach ($f in @($Expected)) {
    $exp[$f.Path.ToLowerInvariant()] = $f
    $o = $act[$f.Path.ToLowerInvariant()]
    if (-not $o) { $diffs.Add("missing: $($f.Path)") }
    elseif ($o.Size -ne $f.Size) { $diffs.Add("size differs: $($f.Path) (expected $($f.Size), found $($o.Size))") }
    elseif ($o.Hash -ne $f.Hash) { $diffs.Add("content differs: $($f.Path)") }
  }
  foreach ($f in @($Actual)) { if (-not $exp.ContainsKey($f.Path.ToLowerInvariant())) { $diffs.Add("unexpected extra file: $($f.Path)") } }
  return , $diffs
}

# Mirrors $Source onto $Destination with robocopy. Returns $true only for robocopy exit codes 0-7 (8 and above mean failures).
function Invoke-Mirror([string]$Source, [string]$Destination) {
  $global:LASTEXITCODE = 0
  & robocopy $Source $Destination /MIR /R:2 /W:1 /NFL /NDL /NJH /NJS /NP | Out-Null
  $code = $LASTEXITCODE
  if ($code -ge 8) { Write-Warning "robocopy '$Source' -> '$Destination' failed with exit code $code"; return $false }
  return $true
}

function Test-SteamVrRunning {
  return [bool](Get-Process -Name vrserver, vrmonitor, vrcompositor, vrdashboard, vrstartup -ErrorAction SilentlyContinue)
}

function Write-ManualRecovery([string]$BackupDir, [string]$InstalledDir) {
  Write-Host ''
  Write-Host '*** MANUAL RECOVERY INFORMATION ***' -ForegroundColor Red
  Write-Host "Backup folder        : $BackupDir" -ForegroundColor Red
  Write-Host "Driver backup        : $(Join-Path $BackupDir 'driver')" -ForegroundColor Red
  Write-Host "Driver folder to fix : $InstalledDir" -ForegroundColor Red
  Write-Host 'With SteamVR closed, either run  Rollback-PoseSmoothingDriver.ps1 -BackupDir "<backup folder>"' -ForegroundColor Red
  Write-Host "or copy the contents of the driver backup over the driver folder by hand." -ForegroundColor Red
}
