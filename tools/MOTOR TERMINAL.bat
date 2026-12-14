@echo off
python -m pip install --quiet pyserial
python "%~dp0motor_terminal.py" COM5
pause
