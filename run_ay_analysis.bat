@echo off
rem ============================================================
rem  AY calibration log analyser
rem  Double-click this file, or run:
rem      run_ay_analysis.bat 0.30 4.60 [log.csv]
rem  With no log argument the newest upper\logs\nav_*.csv is used.
rem ============================================================
setlocal EnableExtensions
chcp 65001 >nul
title AY Calibration Analysis
cd /d "%~dp0upper"

set "R=%~1"
set "AY=%~2"
set "LOG=%~3"

if not defined R set /p "R=Radius R in m (e.g. 0.30): "
if not defined AY set /p "AY=Target AY in m/s^2 (e.g. 4.60): "
if not defined LOG set /p "LOG=Log file (Enter = newest in logs): "

if not defined LOG (
    for /f "delims=" %%F in ('dir /b /o-d "logs\nav_*.csv" 2^>nul') do (
        set "LOG=logs\%%F"
        goto :have_log
    )
    echo [ERROR] No logs\nav_*.csv found.
    pause
    exit /b 1
)
:have_log

if not exist "%LOG%" (
    echo [ERROR] Log not found: %LOG%
    pause
    exit /b 1
)

py -3 -c "import sys" >nul 2>&1
if errorlevel 1 (
    echo [ERROR] Python 3 not found.
    pause
    exit /b 1
)

echo.
py -3 ay_calibration.py "%LOG%" --radius %R% --ay %AY% --record logs\ay_results.csv
set "RC=%ERRORLEVEL%"
echo.
if "%RC%"=="0" (echo Result: PASS) else (echo Result: FAIL or error, see above.)
pause
endlocal & exit /b %RC%
