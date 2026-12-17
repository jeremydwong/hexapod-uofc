@echo off
setlocal
title Hexapod Balance Experiment

rem One-click Windows launcher for hexapod-expt-run (can be pinned or linked as a Desktop shortcut).
rem - Stops ForceSeatPM / Motion Systems USB services in the background (zero startup delay,
rem   and skips elevation completely if they are already stopped).
rem - Defaults to 200 Hz relay + 200 Hz pose readback (--relay-rate 200 --read-every 1);
rem   any extra CLI flags passed to this .bat override or extend these defaults.
rem - Never dies silently: prints live startup steps, shows a Windows error popup with
rem   troubleshooting steps on any failure, and pauses so the console stays readable.

set "REPO_ROOT=%~dp0"
set "STOP_BAT=%REPO_ROOT%stop_ms_processes.bat"
set "HEXAPOD_STARTUP_ERR_FILE=%TEMP%\hexapod_expt_dialog_%RANDOM%_%RANDOM%.flag"
if exist "%HEXAPOD_STARTUP_ERR_FILE%" del /q "%HEXAPOD_STARTUP_ERR_FILE%" >nul 2>&1

rem Ensure user-installed uv (~/.local/bin or ~/.cargo/bin) is on PATH even from Explorer shortcuts.
if exist "%USERPROFILE%\.local\bin\uv.exe" set "PATH=%USERPROFILE%\.local\bin;%PATH%"
if exist "%USERPROFILE%\.cargo\bin\uv.exe" set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"

echo ========================================================================
echo  Hexapod Balance Rig - Experiment Runner
echo  Repo : %REPO_ROOT%
echo  Args : --hexapod --relay-rate 200 --read-every 1 %*
echo ========================================================================
echo.

where uv >nul 2>&1
if errorlevel 1 (
    set "EXIT_CODE=9009"
    echo [ERROR] Could not find `uv` on PATH.
    echo Check that uv is installed ^(e.g. %USERPROFILE%\.local\bin\uv.exe^) and try again.
    powershell -NoProfile -Command "$ws = New-Object -ComObject WScript.Shell; $null = $ws.Popup('Could not find uv.exe on PATH.`n`nExpected in %USERPROFILE%\.local\bin\uv.exe or system PATH.`nCheck the console window for details.', 0, 'Hexapod Experiment - Launcher Error', 16)"
    echo.
    pause
    goto :finish
)

rem Fire background check/stop of Motion Systems USB owners without delaying app startup.
if exist "%STOP_BAT%" (
    start "" /B powershell -NoProfile -WindowStyle Hidden -Command ^
        "$need = (Get-Process ForceSeatPM -ErrorAction SilentlyContinue) -or (Get-Service 'MotionSystems AppWatcher64','MotionSystems Com64' -ErrorAction SilentlyContinue | Where-Object { $_.Status -eq 'Running' }); if ($need) { Start-Process -FilePath '%STOP_BAT%' -ArgumentList '--bg' -WindowStyle Hidden }"
)

pushd "%REPO_ROOT%"
uv run hexapod-expt-run --hexapod --relay-rate 200 --read-every 1 %*
set "EXIT_CODE=%ERRORLEVEL%"
popd

echo.
if not "%EXIT_CODE%"=="0" (
    echo [ERROR] hexapod-expt-run exited with code %EXIT_CODE%.
    echo Check the message above and the session .log file in:
    echo   Documents\hexapod-data-shortterm\expt\
    if not exist "%HEXAPOD_STARTUP_ERR_FILE%" (
        powershell -NoProfile -Command "$ws = New-Object -ComObject WScript.Shell; $null = $ws.Popup('Hexapod Experiment failed to start (exit code %EXIT_CODE%).`n`nWhat to check:`n1. Speedgoat powered on + Ethernet connected (192.168.7.5).`n2. Hexapod powered on, E-stop released, USB connected.`n3. Close ForceSeatPM / run stop_ms_processes.bat.`n4. Power-cycle the Hexapod controller if unresponsive.`n`nSee the black console window for the exact error.', 0, 'Hexapod Experiment - Startup Failed', 16)"
    )
) else (
    echo hexapod-expt-run exited cleanly.
)
if exist "%HEXAPOD_STARTUP_ERR_FILE%" del /q "%HEXAPOD_STARTUP_ERR_FILE%" >nul 2>&1
echo.
pause

:finish
if defined HEXAPOD_SHORTCUT (
    exit %EXIT_CODE%
)
exit /b %EXIT_CODE%
