@echo off
rem ESP32-S3-CAM_PDX DATV Beacon - IZ7PDX - GPL-3.0
rem First installation: erases the board and writes the complete image at 0x0
rem (bootloader, partitions, firmware, standard test card, standard PiP background).
cd /d "%~dp0"
title DATV Beacon - FULL install
echo.
echo  ESP32-S3-CAM_PDX DATV Beacon - FULL INSTALL (erases the board)
echo  Connect the board to the COM port (CH340).
echo.
set /p PORT=COM port (e.g. COM3, empty = auto):
set PORTARG=
if not "%PORT%"=="" set PORTARG=--port %PORT%
for %%F in (*_full.bin) do set IMG=%%F
if "%IMG%"=="" ( echo ERROR: *_full.bin not found & pause & exit /b 1 )
"%~dp0esptool.exe" --chip esp32s3 %PORTARG% -b 460800 write-flash 0x0 "%IMG%"
if errorlevel 1 (
  echo.
  echo  FAILED. Hold BOOT, press and release RST, release BOOT, then run again.
) else (
  echo.
  echo  DONE. Press RST, then connect to Wi-Fi NOCALL-BEACON ^(password beacon13cm^) and open http://192.168.4.1
)
echo.
pause
