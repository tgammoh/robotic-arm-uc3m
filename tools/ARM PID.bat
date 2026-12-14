@echo off
rem Robot arm PID window (ESP32 firmware esp32_arm_pid)
python -m pip install --quiet pyserial
python "%~dp0pid_gui.py" auto
if errorlevel 1 pause
