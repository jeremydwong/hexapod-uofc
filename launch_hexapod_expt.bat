@echo off
setlocal
title Hexapod Balance Experiment

rem One-click Windows launcher for hexapod-expt-run (can be pinned or linked as a Desktop shortcut).
rem - Stops ForceSeatPM / Motion Systems USB services in the background (zero startup delay,
rem   and skips elevation completely if they are already stopped).
rem - Runs hexapod-expt-run in this visible console so live stdout/errors are always visible.
rem - hexapod-expt-run also duplicates all stdout/stderr + crash tracebacks to a .log file
rem   alongside the saved .npz session bundle.
rem
rem Extra CLI flags passed to this .bat are forwarded to hexapod-expt-run, e.g.:
rem   launch_hexapod_expt.bat --protocol predictability_2x2.json --start-target

set "REPO_ROOT=%~dp0"
set "STOP_BAT=%REPO_ROOT%stop_ms_processes.bat"

rem Fire background check/stop of Motion Systems USB owners without delaying app startup.
if exist "%STOP_BAT%" (
    start "" /B powershell -NoProfile -WindowStyle Hidden -Command ^
        "$need = (Get-Process ForceSeatPM -ErrorAction SilentlyContinue) -or (Get-Service 'MotionSystems AppWatcher64','MotionSystems Com64' -ErrorAction SilentlyContinue | Where-Object { $_.Status -eq 'Running' }); if ($need) { Start-Process -FilePath '%STOP_BAT%' -ArgumentList '--bg' -WindowStyle Hidden }"
)

echo ========================================================================
echo  Hexapod Balance Rig — Experiment Runner
echo  Repo : %REPO_ROOT%
echo  Args : --hexapod %*
echo ========================================================================
echo.

pushd "%REPO_ROOT%"
uv run hexapod-expt-run --hexapod %*
set "EXIT_CODE=%ERRORLEVEL%"
popd

echo.
if not "%EXIT_CODE%"=="0" (
    echo [ERROR] hexapod-expt-run exited with code %EXIT_CODE%.
    echo Check the session .log file in Documents\hexapod-data-shortterm\expt\ for full details.
) else (
    echo hexapod-expt-run exited cleanly.
)
echo.
pause
exit /b %EXIT_CODE%
