@echo off
rem ============================================================
rem  Vehicle Upper Monitor launcher
rem  Double-click this file to start the tuning console.
rem  Put this file in the repository root (next to upper\main.py).
rem ============================================================
setlocal EnableExtensions
chcp 65001 >nul
title Vehicle Upper Monitor

cd /d "%~dp0"

if not exist "upper\main.py" (
    echo [ERROR] upper\main.py not found.
    echo         Put this script in the repository root.
    echo.
    pause
    exit /b 1
)

rem ---- 1. find a real Python 3 (avoid the Microsoft Store alias) ----
set "PY="
where py >nul 2>&1
if not errorlevel 1 (
    py -3 -c "import sys" >nul 2>&1
    if not errorlevel 1 set "PY=py -3"
)
if not defined PY (
    where python >nul 2>&1
    if not errorlevel 1 (
        python -c "import sys" >nul 2>&1
        if not errorlevel 1 set "PY=python"
    )
)
if not defined PY (
    echo [ERROR] Python 3 not found.
    echo         Install Python 3 and tick "Add python.exe to PATH".
    echo         https://www.python.org/downloads/
    echo.
    pause
    exit /b 1
)

echo Using Python:
%PY% --version

rem ---- 2. mandatory dependency: pyserial ----
%PY% -c "import serial" >nul 2>&1
if errorlevel 1 (
    echo [INFO] pyserial is missing; installing upper\requirements.txt ...
    %PY% -m pip install -r "upper\requirements.txt"
    %PY% -c "import serial" >nul 2>&1
    if errorlevel 1 (
        echo [ERROR] pyserial is still missing. Check the network and retry:
        echo         %PY% -m pip install -r "upper\requirements.txt"
        echo.
        pause
        exit /b 1
    )
)

rem ---- 3. optional dependency: matplotlib (charts) ----
%PY% -c "import matplotlib" >nul 2>&1
if errorlevel 1 (
    echo [INFO] matplotlib is missing; trying to install it - charts are optional ...
    %PY% -m pip install -r "upper\requirements.txt"
    %PY% -c "import matplotlib" >nul 2>&1
    if errorlevel 1 (
        echo [WARN] matplotlib is still missing; the console will run without charts.
    )
)

rem ---- 4. run ----
echo.
echo Starting upper\main.py ...
echo Close the window to quit.
echo.

%PY% "upper\main.py"
set "RC=%ERRORLEVEL%"

if not "%RC%"=="0" (
    echo.
    echo [ERROR] Upper monitor exited with code %RC%. See the message above.
    echo.
    pause
)

endlocal & exit /b %RC%
