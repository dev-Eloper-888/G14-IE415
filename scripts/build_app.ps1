# Builds the IE415 VI-SLAM desktop app: dashboard production build + icon + Desktop/Start Menu shortcuts.
# Re-run after changing frontend code.
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot

Write-Host 'Building dashboard...'
npm --prefix "$root\frontend" run build
if ($LASTEXITCODE -ne 0) { throw 'Dashboard build failed' }

$py = (Get-Command python).Source
$pyw = Join-Path (Split-Path $py) 'pythonw.exe'
if (-not (Test-Path $pyw)) { throw "pythonw.exe not found next to $py" }

$icon = Join-Path $root 'assets\vislam.ico'
if (-not (Test-Path $icon)) { & $py "$root\scripts\make_app_icon.py" $icon }

$shell = New-Object -ComObject WScript.Shell
$targets = @(
  (Join-Path ([Environment]::GetFolderPath('Desktop')) 'VI-SLAM Dashboard.lnk'),
  (Join-Path ([Environment]::GetFolderPath('Programs')) 'VI-SLAM Dashboard.lnk')
)
foreach ($lnk in $targets) {
  $s = $shell.CreateShortcut($lnk)
  $s.TargetPath = $pyw
  $s.Arguments = "`"$root\VISlam.pyw`""
  $s.WorkingDirectory = $root
  $s.IconLocation = $icon
  $s.Description = 'IE415 Visual-Inertial SLAM Dashboard'
  $s.Save()
  Write-Host "Shortcut: $lnk"
}
Write-Host 'Done. Start "VI-SLAM Dashboard" from the Desktop or Start Menu.'
