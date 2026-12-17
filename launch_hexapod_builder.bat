@echo off
setlocal
title Hexapod Experiment Builder

rem One-click Windows launcher for the Hexapod Experiment Builder GUI.
rem Exported JSON protocols default to Documents\hexapod\ and appear automatically
rem in the Hexapod Experiment dashboard's Protocol dropdown.

set "REPO_ROOT=%~dp0"
if exist "%USERPROFILE%\.local\bin\uv.exe" set "PATH=%USERPROFILE%\.local\bin;%PATH%"
if exist "%USERPROFILE%\.cargo\bin\uv.exe" set "PATH=%USERPROFILE%\.cargo\bin;%PATH%"

where uv >nul 2>&1
if errorlevel 1 (
    set "EXIT_CODE=9009"
    echo [ERROR] Could not find `uv` on PATH.
    powershell -NoProfile -Command "$ws = New-Object -ComObject WScript.Shell; $null = $ws.Popup('Could not find uv.exe on PATH.`nCheck the console window for details.', 0, 'Hexapod Builder - Launcher Error', 16)"
    pause
    goto :finish
)

pushd "%REPO_ROOT%"
uv run hexapod-expt-builder %*
set "EXIT_CODE=%ERRORLEVEL%"
popd

if not "%EXIT_CODE%"=="0" (
    echo.
    echo [ERROR] hexapod-expt-builder exited with code %EXIT_CODE%.
    powershell -NoProfile -Command "$ws = New-Object -ComObject WScript.Shell; $null = $ws.Popup('Hexapod Experiment Builder exited with error code %EXIT_CODE%.`nSee the console window for details.', 0, 'Hexapod Builder - Error', 16)"
    pause
)

:finish
if defined HEXAPOD_SHORTCUT (
    exit %EXIT_CODE%
)
exit /b %EXIT_CODE%
