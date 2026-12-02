@echo off
cd /d "%~dp0"
python ble_telemetry.py
if errorlevel 1 pause
