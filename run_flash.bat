@echo off
setlocal

call "%~dp0run_build.bat"
if errorlevel 1 (
    echo Build failed, aborting flash.
    exit /b %errorlevel%
)

set "MCUBOOT_DIR=D:\Users\zhangxing\Downloads\NXP-MCUBootUtility-6.5.0\NXP-MCUBootUtility-6.5.0\bin"
set "MCUBOOT=%MCUBOOT_DIR%\NXP-MCUBootUtility.exe"
set "AXF=%~dp0embedded\SeekFree_RT1064_Opensource_Library\project\mdk\Objects\rt1064.axf"

if not exist "%MCUBOOT%" (
    echo NXP-MCUBootUtility not found: %MCUBOOT%
    exit /b 1
)

if not exist "%AXF%" (
    echo AXF not found: %AXF%
    exit /b 1
)

echo.
echo Starting NXP-MCUBootUtility...
echo Firmware: %AXF%
echo.
start "" /D "%MCUBOOT_DIR%" "%MCUBOOT%"

echo After the tool opens:
echo   1. MCU Device = MIMXRT1064DVL6A
echo   2. Boot Device = FlexSPI NOR
echo   3. Port = USB-HID or UART
echo   4. Secure Boot Type = Plain Unsigned Image Boot
echo   5. Browse and select the AXF shown above
echo   6. Put the board in Serial Downloader mode, then Connect to ROM
echo   7. Click All-In-One Action, then restore Internal Boot mode

echo.
pause
exit /b 0
