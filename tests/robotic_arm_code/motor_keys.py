import sys
import time
import serial
from pynput import keyboard

port = sys.argv[1] if len(sys.argv) > 1 else "COM5"
ser = serial.Serial(port, 115200, timeout=0)
time.sleep(2)  # the ESP32 resets when the port opens

held = set()
pending = []   # one-shot speed commands
running = True

def on_press(key):
    global running
    if key in (keyboard.Key.left, keyboard.Key.right):
        held.add(key)
    elif key == keyboard.Key.up:
        pending.append(b"+")
    elif key == keyboard.Key.down:
        pending.append(b"-")
    elif key == keyboard.Key.esc:
        running = False

def on_release(key):
    held.discard(key)

listener = keyboard.Listener(on_press=on_press, on_release=on_release)
listener.start()

print("Left/Right = move while held, Up/Down = speed, Esc = quit")

while running:
    left = keyboard.Key.left in held
    right = keyboard.Key.right in held
    if left and not right:
        ser.write(b"L")
    elif right and not left:
        ser.write(b"R")
    else:
        ser.write(b"S")
    while pending:
        ser.write(pending.pop(0))
    line = ser.read(ser.in_waiting or 1)
    if line:
        print(line.decode(errors="ignore"), end="")
    time.sleep(0.05)

ser.write(b"S")
ser.close()
