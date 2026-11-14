@echo off
rem ============================================================
rem  Path planning tool launcher
rem  Double-click: open the GUI (pathplanning\gui.py).
rem  With arguments: forwarded to the command line tool, e.g.
rem      run_pathplanning.bat demo --out out
rem      run_pathplanning.bat run my.json --out out
rem  Put this file in the repository root (next to pathplanning\).
rem ============================================================
setlocal EnableExtensions
chcp 65001 >nul
title Path Planning Tool

cd /d "%~dp0pathplanning"
if errorlevel 1 (
    echo [ERROR] pathplanning folder not found.
    echo         Put this script in the repository root.
    echo.
    pause
    exit /b 1
)
if not exist "gui.py" (
    echo [ERROR] pathplanning\gui.py not found.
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

rem ---- 2. dependencies: numpy, scipy, matplotlib, PySide6 ----
set "NEED="
%PY% -c "import numpy, scipy, matplotlib, PySide6" >nul 2>&1
if errorlevel 1 set "NEED=1"
if defined NEED (
    echo [INFO] Missing packages; installing pathplanning\requirements.txt ...
    %PY% -m pip install -r "requirements.txt"
    %PY% -c "import numpy, scipy, matplotlib, PySide6" >nul 2>&1
    if errorlevel 1 (
        echo [ERROR] Dependencies are still missing. Check the network and retry:
        echo         %PY% -m pip install -r pathplanning\requirements.txt
        echo.
        pause
        exit /b 1
    )
)

rem ---- 4. run ----
if "%~1"=="" (
    echo.
    echo Starting GUI ... close the window to quit.
    echo.
    %PY% "gui.py"
) else (
    %PY% "cli.py" %*
)
set "RC=%ERRORLEVEL%"

if not "%RC%"=="0" (
    echo.
    echo [ERROR] Exited with code %RC%. See the message above.
    echo.
    pause
)

endlocal & exit /b %RC%
