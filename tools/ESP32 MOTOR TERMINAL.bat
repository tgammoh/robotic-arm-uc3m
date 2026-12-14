@echo off
rem ESP32 version of MOTOR TERMINAL.bat: finds the COM port by itself.
python -m pip install --quiet pyserial
python "%~dp0motor_terminal.py" auto --esp32
pause
