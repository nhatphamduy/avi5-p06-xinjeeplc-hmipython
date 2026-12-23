@echo off
rem Dung Python di kem trong thu muc "python", may dich khong can cai gi
cd /d "%~dp0xinje_plc_controller"
"%~dp0python\python.exe" -E -s -X utf8 main.py --sim
if errorlevel 1 pause
