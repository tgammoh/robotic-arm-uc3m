"""Terminal for the base joint test (Mega or ESP32).
Usage: python motor_terminal.py [COM5 | auto] [--esp32]
  auto (or no port) picks the first USB serial port (CP210x / CH340 / Arduino).
  --esp32 opens the port with DTR/RTS released so the ESP32 is not held in reset or boot mode.
Keys:  +  forward pulse     -  reverse pulse     space or 0  stop
       u  more power        d  less power        q  quit
Close the Arduino Serial Monitor first, only one program can hold the port."""
import sys, time, threading, msvcrt
import serial
from serial.tools import list_ports

args = [a for a in sys.argv[1:] if not a.startswith("--")]
esp32 = "--esp32" in sys.argv
port = args[0] if args else "auto"
if port.lower() == "auto":
    found = [p.device for p in list_ports.comports()
             if any(k in (p.description or "") for k in ("CP210", "CH340", "CH910", "Arduino", "USB Serial", "USB-SERIAL"))]
    if not found:
        print("No USB serial board found. Is the USB cable plugged in (and a data cable, not charge-only)?")
        print("Ports seen:", [f"{p.device} ({p.description})" for p in list_ports.comports()])
        input("Press Enter to close."); sys.exit(1)
    port = found[0]

ser = serial.Serial()
ser.port, ser.baudrate, ser.timeout = port, 115200, 0.2
if esp32:
    ser.dtr = False
    ser.rts = False
ser.open()
board = "ESP32" if esp32 else "Mega"
print(f"Opening {port}, waiting 2.5 s for the {board} to start...")
time.sleep(2.5)
ser.reset_input_buffer()

stop = False
def reader():
    while not stop:
        try:
            line = ser.readline().decode(errors="ignore").strip()
        except Exception:
            break
        p = line.split(",")
        if len(p) == 5 and p[0] == "A":
            move = {"1": "FWD ", "-1": "REV ", "0": "stop"}.get(p[3], p[3])
            msg = f"angle {p[1]:>6} deg   OUT {p[2]:>5} mV   motor {move}   pwm {p[4]:>3}"
            sys.stdout.write("\r" + msg + "   ")
            sys.stdout.flush()

threading.Thread(target=reader, daemon=True).start()
print("Keys: + forward pulse, - reverse pulse, space/0 stop, u/d power, q quit\n")
try:
    while True:
        k = msvcrt.getwch()
        if k in "+=":
            ser.write(b"+")
        elif k in "-_":
            ser.write(b"-")
        elif k in " 0":
            ser.write(b"0")
        elif k in "ud":
            ser.write(k.encode())
        elif k in "qQ":
            break
finally:
    stop = True
    try:
        ser.write(b"0")
        ser.close()
    except Exception:
        pass
    print("\nStopped.")
