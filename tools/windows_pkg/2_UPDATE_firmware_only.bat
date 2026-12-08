@echo off
rem ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
rem Update: writes only bootloader, partitions and firmware (0x0 .. end of app).
rem Settings (NVS) and custom test cards are kept.
cd /d "%~dp0"
title DATV Beacon - firmware update
echo.
echo  ESP32-S3-CAM_PDX DATV Beacon - FIRMWARE UPDATE (keeps settings and custom test cards)
echo.
set /p PORT=COM port (e.g. COM3, empty = auto):
set PORTARG=
if not "%PORT%"=="" set PORTARG=--port %PORT%
for %%F in (*_app_only.bin) do set IMG=%%F
if "%IMG%"=="" ( echo ERROR: *_app_only.bin not found & pause & exit /b 1 )
"%~dp0esptool.exe" --chip esp32s3 %PORTARG% -b 460800 write-flash 0x0 "%IMG%"
if errorlevel 1 (
  echo.
  echo  FAILED. Hold BOOT, press and release RST, release BOOT, then run again.
) else (
  echo.
  echo  DONE. Press RST.
)
echo.
pause
