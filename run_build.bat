@echo off
setlocal

set "UV4=D:\Keil_v5\UV4\UV4.exe"
set "PROJECT=%~dp0embedded\SeekFree_RT1064_Opensource_Library\project\mdk\rt1064.uvprojx"
set "LOG=%~dp0embedded\SeekFree_RT1064_Opensource_Library\project\mdk\build_cli.log"

if not exist "%UV4%" (
    echo Keil UV4 not found: %UV4%
    exit /b 1
)

if not exist "%PROJECT%" (
    echo Project not found: %PROJECT%
    exit /b 1
)

echo Building: %PROJECT%
echo Log: %LOG%
"%UV4%" -b "%PROJECT%" -t "nor_sdram_zf_dtcm" -j0 -o "%LOG%"
set "RC=%ERRORLEVEL%"

if "%RC%"=="0" (
    echo BUILD OK
) else (
    echo BUILD FAILED: exit code %RC%
)

echo ----- last log lines -----
powershell -NoProfile -Command "Get-Content -LiteralPath '%LOG%' -Tail 25"
exit /b %RC%
