@echo off
setlocal
title Hexapod Experiment Builder

rem One-click Windows launcher for the Hexapod Experiment Builder GUI.
rem Exported JSON protocols default to Documents\hexapod\ and appear automatically
rem in the Hexapod Experiment dashboard's Protocol dropdown.

set "REPO_ROOT=%~dp0"
pushd "%REPO_ROOT%"
uv run hexapod-expt-builder %*
set "EXIT_CODE=%ERRORLEVEL%"
popd

if not "%EXIT_CODE%"=="0" (
    echo.
    echo [ERROR] hexapod-expt-builder exited with code %EXIT_CODE%.
    pause
)
exit /b %EXIT_CODE%
