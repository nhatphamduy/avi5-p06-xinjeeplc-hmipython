@echo off
rem Dung Python di kem trong thu muc "python", may dich khong can cai gi
cd /d "%~dp0xinje_plc_controller"
rem pythonw + start: khong giu cua so cmd; loi khoi dong se hien hop thoai
start "" "%~dp0python\pythonw.exe" -E -s -X utf8 main.py --sim
