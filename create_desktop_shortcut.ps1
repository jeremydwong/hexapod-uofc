# Creates a Windows Desktop shortcut ("Hexapod Experiment.lnk") pointing to launch_hexapod_expt.bat.
# Usage (PowerShell):  .\create_desktop_shortcut.ps1
# Optional extra args: .\create_desktop_shortcut.ps1 -ExtraArgs "--protocol predictability_2x2.json"

param(
    [string]$ShortcutName = "Hexapod Experiment",
    [string]$ExtraArgs = ""
)

$RepoRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$TargetBat = Join-Path $RepoRoot "launch_hexapod_expt.bat"
$IconPath = Join-Path $RepoRoot "rig\uofc_hexa\expt\web\hexapod.ico"
if (-not (Test-Path $TargetBat)) {
    Write-Error "Launcher not found at $TargetBat"
    exit 1
}

$Desktop = [Environment]::GetFolderPath("Desktop")
$LinkPath = Join-Path $Desktop "$ShortcutName.lnk"

$WshShell = New-Object -ComObject WScript.Shell
$Shortcut = $WshShell.CreateShortcut($LinkPath)
$Shortcut.TargetPath = $TargetBat
$Shortcut.Arguments = $ExtraArgs
$Shortcut.WorkingDirectory = $RepoRoot
if (Test-Path $IconPath) {
    $Shortcut.IconLocation = "$IconPath,0"
}
$Shortcut.Description = "Launch Hexapod Balance Experiment (stops Motion Systems USB services in background + logs to file)"
$Shortcut.Save()

Write-Host "Created Desktop shortcut: $LinkPath -> $TargetBat $ExtraArgs"
