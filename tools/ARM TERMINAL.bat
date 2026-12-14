@echo off
rem 3-joint jog terminal (ESP32 firmware esp32_arm_terminal)
python -m pip install --quiet pyserial
python "%~dp0arm_terminal.py" auto
pause
