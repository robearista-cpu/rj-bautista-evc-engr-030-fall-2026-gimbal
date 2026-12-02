@echo off
cd /d "%~dp0"
python pc_servo_control.py
if errorlevel 1 pause
