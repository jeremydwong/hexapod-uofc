# Creates Windows Desktop shortcuts for BOTH:
#   1. "Hexapod Experiment.lnk" -> launch_hexapod_expt.bat (run rig + live dashboard @ 200 Hz relay)
#   2. "Hexapod Builder.lnk"    -> launch_hexapod_builder.bat (design experiment protocols)
# Both target cmd.exe /k with our 3D hexapod icon so either can be dragged/pinned to the Windows
# Taskbar and NEVER vanish silently if an error occurs before Python starts.
# Usage (PowerShell):  .\create_desktop_shortcut.ps1
# Optional extra args: .\create_desktop_shortcut.ps1 -ExtraArgs "--protocol predictability_2x2.json"

param(
    [string]$ShortcutName = "Hexapod Experiment",
    [string]$BuilderShortcutName = "Hexapod Builder",
    [string]$ExtraArgs = ""
)

$RepoRoot = Split-Path -Parent $MyInvocation.MyCommand.Path
$TargetBat = Join-Path $RepoRoot "launch_hexapod_expt.bat"
$BuilderBat = Join-Path $RepoRoot "launch_hexapod_builder.bat"
$IconPath = Join-Path $RepoRoot "rig\uofc_hexa\expt\web\hexapod.ico"
$BuilderIconPath = Join-Path $RepoRoot "rig\uofc_hexa\expt\web\hexapod_builder.ico"
if (-not (Test-Path $BuilderIconPath)) {
    $BuilderIconPath = $IconPath
}
if (-not (Test-Path $TargetBat)) {
    Write-Error "Launcher not found at $TargetBat"
    exit 1
}

$Desktop = [Environment]::GetFolderPath("Desktop")
$CmdExe = Join-Path $env:SystemRoot "System32\cmd.exe"
$WshShell = New-Object -ComObject WScript.Shell

function New-HexaShortcut($Name, $BatPath, $ArgsStr, $Desc, $ShortcutIcon) {
    $LinkPath = Join-Path $Desktop "$Name.lnk"
    # Use /k + `call "..."` (no nested outer quotes) so if anything goes wrong the console stays open
    # instead of flashing closed silently; launch_hexapod_*.bat exits cleanly after `pause` when HEXAPOD_SHORTCUT=1.
    $TrimArgs = $ArgsStr.Trim()
    $CmdArgs = if ($TrimArgs) {
        "/k set `"HEXAPOD_SHORTCUT=1`" && call `"$BatPath`" $TrimArgs"
    } else {
        "/k set `"HEXAPOD_SHORTCUT=1`" && call `"$BatPath`""
    }
    $Sc = $WshShell.CreateShortcut($LinkPath)
    $Sc.TargetPath = $CmdExe
    $Sc.Arguments = $CmdArgs
    $Sc.WorkingDirectory = $RepoRoot
    if ($ShortcutIcon -and (Test-Path $ShortcutIcon)) {
        $Sc.IconLocation = "$ShortcutIcon,0"
    }
    $Sc.Description = $Desc
    $Sc.Save()
    Write-Host "Created Desktop shortcut: $LinkPath -> $BatPath $TrimArgs"
}

New-HexaShortcut $ShortcutName $TargetBat $ExtraArgs "Launch Hexapod Balance Experiment (200 Hz relay, startup troubleshooting popup, logs to file)" $IconPath
if (Test-Path $BuilderBat) {
    New-HexaShortcut $BuilderShortcutName $BuilderBat "" "Launch Hexapod Experiment Builder GUI (design blocks, delays, sweeps & export JSON)" $BuilderIconPath
}
Write-Host "Tip: Drag either shortcut from your Desktop onto the Taskbar (or right-click -> Pin to taskbar)."
