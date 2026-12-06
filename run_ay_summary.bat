@echo off
rem ============================================================
rem  AY calibration summary
rem  Reads upper\logs\ay_results.csv and prints last_pass /
rem  first_fail for every radius (two consecutive PASS required).
rem  Double-click this file to show the summary.
rem ============================================================
setlocal EnableExtensions
chcp 65001 >nul
title AY Calibration Summary
cd /d "%~dp0upper"

py -3 -c "import sys" >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python 3 not found.
    pause
    exit /b 1
)

py -3 ay_calibration.py --summary
set "RC=%ERRORLEVEL%"
echo.
pause
endlocal & exit /b %RC%
