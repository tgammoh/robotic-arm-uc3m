"""3-joint jog terminal for the ESP32 (firmware: esp32_arm_terminal).
Usage: python arm_terminal.py [COM5 | auto]

Keys:
  1 2 3        select joint (J1 base, J2 shoulder, J3 elbow)
  + or right   move selected joint "+" (hold the key to keep moving)
  - or left    move selected joint "-"
  space / 0    STOP
  u / d        more / less power (PWM)
  z            zero of the selected joint = here (saved in the ESP32, clears its limits)
  [ / ]        min / max soft limit of the selected joint = here (saved in the ESP32)
  c            clear zero + limits of the selected joint
  p            print the stored zero + limits of all joints
  m            mark: prints a fixed line with all angles and writes it in the log
  q            quit (motors stop)

Every reading is saved to arm_terminal_log.csv next to this script."""
import sys, os, time, threading, msvcrt, csv
import serial
from serial.tools import list_ports

os.system("")  # enable ANSI on Windows consoles

port = sys.argv[1] if len(sys.argv) > 1 else "auto"
if port.lower() == "auto":
    found = [p.device for p in list_ports.comports()
             if any(k in (p.description or "") for k in ("CP210", "CH340", "CH910", "USB Serial", "USB-SERIAL"))]
    if not found:
        print("No USB serial board found. Ports seen:", [f"{p.device} ({p.description})" for p in list_ports.comports()])
        input("Press Enter to close."); sys.exit(1)
    port = found[0]

ser = serial.Serial()
ser.port, ser.baudrate, ser.timeout = port, 115200, 0.2
ser.dtr = False
ser.rts = False
ser.open()
print(f"Opening {port}, waiting 2.5 s for the ESP32 to start...")
time.sleep(2.5)
ser.reset_input_buffer()

log_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "arm_terminal_log.csv")
new_file = not os.path.exists(log_path)
logf = open(log_path, "a", newline="")
log = csv.writer(logf)
if new_file:
    log.writerow(["time", "event", "sel", "dir", "pwm", "J1_deg", "J2_deg", "J3_deg",
                  "J1_mV", "J2_mV", "J3_mV", "J1_rel", "J2_rel", "J3_rel"])
log.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), "session start", "", "", "", "", "", "", "", "", "", "", "", ""])

def wrap(a):
    return (a + 180.0) % 360.0 - 180.0

last = {"deg": [0.0, 0.0, 0.0], "mv": [0, 0, 0], "sel": 1, "dir": 0, "pwm": 0, "rel": [0.0, 0.0, 0.0]}
lock = threading.Lock()
stop = False

def rel(i):
    return last["rel"][i]

def status_line():
    parts = []
    for i in range(3):
        mark = ">" if last["sel"] == i + 1 else " "
        flag = ""
        if last["mv"][i] < 100: flag = " LOW!"
        elif last["mv"][i] > 3100: flag = " HIGH!"
        parts.append(f"{mark}J{i+1} {last['deg'][i]:6.1f} rel {rel(i):+7.1f}{flag}")
    move = {1: "MOVING +", -1: "MOVING -", 0: "stopped "}.get(last["dir"], "?")
    return "  ".join(parts) + f"  | pwm {last['pwm']:3d} ({100*last['pwm']/255:3.0f}%) {move}"

def reader():
    while not stop:
        try:
            line = ser.readline().decode(errors="ignore").strip()
        except Exception:
            break
        p = line.split(",")
        if len(p) == 13 and p[0] == "S":
            try:
                with lock:
                    last["deg"] = [float(x) for x in p[1:4]]
                    last["mv"] = [int(float(x)) for x in p[4:7]]
                    last["sel"], last["dir"], last["pwm"] = int(p[7]), int(p[8]), int(p[9])
                    last["rel"] = [float(x) for x in p[10:13]]
                    log.writerow([f"{time.time():.3f}", "", last["sel"], last["dir"], last["pwm"],
                                  *last["deg"], *last["mv"], *[f"{rel(i):.1f}" for i in range(3)]])
                    sys.stdout.write("\r" + status_line() + "   ")
                    sys.stdout.flush()
            except ValueError:
                pass
        elif line.startswith("#"):
            with lock:
                log.writerow([time.strftime("%H:%M:%S"), line, "", "", "", "", "", "", "", "", "", "", "", ""])
            sys.stdout.write("\r" + line + " " * 40 + "\n")

threading.Thread(target=reader, daemon=True).start()
print(__doc__.split("Keys:")[1].split("Every")[0])

def send(b):
    ser.write(b)

try:
    while True:
        k = msvcrt.getwch()
        if k in ("\x00", "\xe0"):            # arrow keys
            k2 = msvcrt.getwch()
            if k2 == "M": send(b"+")
            elif k2 == "K": send(b"-")
            continue
        if k in "123":
            send(k.encode())
        elif k in "+=":
            send(b"+")
        elif k in "-_":
            send(b"-")
        elif k in " 0":
            send(b"0")
        elif k in "ud":
            send(k.encode())
        elif k in "zZ":
            send(b"z")
        elif k in "[]cp":
            send(k.encode())
        elif k in "mM":
            with lock:
                log.writerow([time.strftime("%H:%M:%S"), "mark", last["sel"], last["dir"], last["pwm"],
                              *last["deg"], *last["mv"], *[f"{rel(i):.1f}" for i in range(3)]])
                sys.stdout.write("\r[mark " + time.strftime("%H:%M:%S") + "] " + status_line() + "\n")
        elif k in "qQ":
            break
finally:
    stop = True
    try:
        ser.write(b"0"); time.sleep(0.1); ser.close()
    except Exception:
        pass
    logf.close()
    print("\nStopped. Log:", log_path)
