@echo off
rem Robot arm commissioning window (ESP32 firmware esp32_arm_terminal)
python -m pip install --quiet pyserial
python "%~dp0arm_gui.py" auto
if errorlevel 1 pause
