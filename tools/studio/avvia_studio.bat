@echo off
rem PDX Beacon Studio (development): start with the venv of the repository
cd /d "%~dp0.."
start "" ".venv\Scripts\pythonw.exe" "studio\pdx_studio.py"
