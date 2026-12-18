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
    Write-Warning "Builder icon not found at $BuilderIconPath; falling back to $IconPath"
    $BuilderIconPath = $IconPath
} else {
    $BuilderIconPath = (Resolve-Path $BuilderIconPath).Path
}
if (Test-Path $IconPath) {
    $IconPath = (Resolve-Path $IconPath).Path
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
    # Remove any stale .lnk first so Explorer picks up an updated IconLocation cleanly.
    if (Test-Path $LinkPath) {
        Remove-Item -LiteralPath $LinkPath -Force -ErrorAction SilentlyContinue
    }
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
    Write-Host "Created Desktop shortcut: $LinkPath -> $BatPath $TrimArgs (icon: $ShortcutIcon)"
}

function Invoke-IconCacheRefresh {
    # Notify Windows Explorer of icon/association changes so updated .ico files appear immediately
    # without needing a sign-out or manual Explorer restart.
    try {
        $sig = '[DllImport("shell32.dll")] public static extern void SHChangeNotify(int wEventId, int uFlags, IntPtr dwItem1, IntPtr dwItem2);'
        if (-not ("HexapodShellNotify" -as [type])) {
            Add-Type -MemberDefinition $sig -Name "HexapodShellNotify" -Namespace "UofCHexa" -PassThru | Out-Null
        }
        [UofCHexa.HexapodShellNotify]::SHChangeNotify(0x08000000, 0x0000, [IntPtr]::Zero, [IntPtr]::Zero)
    } catch {
        Write-Warning "SHChangeNotify icon refresh skipped: $_"
    }
    $ie4 = Join-Path $env:SystemRoot "System32\ie4uinit.exe"
    if (Test-Path $ie4) {
        try {
            & $ie4 -show | Out-Null
        } catch {
            Write-Warning "ie4uinit.exe -show skipped: $_"
        }
    }
}

New-HexaShortcut $ShortcutName $TargetBat $ExtraArgs "Launch Hexapod Balance Experiment (200 Hz relay, startup troubleshooting popup, logs to file)" $IconPath
if (Test-Path $BuilderBat) {
    New-HexaShortcut $BuilderShortcutName $BuilderBat "" "Launch Hexapod Experiment Builder GUI (design blocks, delays, sweeps & export JSON)" $BuilderIconPath
}
Invoke-IconCacheRefresh
Write-Host "Refreshed Windows Explorer icon cache."
Write-Host "Tip: Drag either shortcut from your Desktop onto the Taskbar (or right-click -> Pin to taskbar)."
