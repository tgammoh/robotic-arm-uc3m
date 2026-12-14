"""Robot arm commissioning window (ESP32 firmware: esp32_arm_terminal).
Run with ARM GUI.bat. Close the Arduino Serial Monitor / ARM TERMINAL first (only one program can use the port).

Per joint: hold "-" / "+" to move, set zero, set min / max soft limits (stored in the ESP32 flash),
note which way "+" physically moves. STOP button or space bar stops everything.
Every reading goes to arm_terminal_log.csv, the direction notes to arm_commissioning_notes.json."""
import os, sys, time, json, csv, queue, threading, re
import tkinter as tk
from tkinter import ttk, messagebox
import serial
from serial.tools import list_ports

HERE = os.path.dirname(os.path.abspath(__file__))
LOG_PATH = os.path.join(HERE, "arm_terminal_log.csv")
NOTES_PATH = os.path.join(HERE, "arm_commissioning_notes.json")
NAMES = ["J1 base", "J2 shoulder", "J3 elbow"]
DIR_CHOICES = [
    ["?", "CCW seen from above", "CW seen from above"],
    ["?", "upper arm goes UP", "upper arm goes DOWN"],
    ["?", "forearm goes UP", "forearm goes DOWN"],
]
CFG_RE = re.compile(r"# cfg J(\d) zero_raw=(\S+) min=(\S+) max=(\S+)(?: motor=([+-]\d) angle=([+-]\d))?")

def find_port():
    if len(sys.argv) > 1 and sys.argv[1].lower() != "auto":
        return sys.argv[1]
    for p in list_ports.comports():
        if any(k in (p.description or "") for k in ("CP210", "CH340", "CH910", "USB Serial", "USB-SERIAL")):
            return p.device
    return None


class ArmGUI:
    def __init__(self, root):
        self.root = root
        root.title("Robot arm commissioning")
        self.q = queue.Queue()
        self.ser = None
        self.state = {"deg": [0.0] * 3, "rel": [0.0] * 3, "mv": [0] * 3, "sel": 1, "dir": 0, "pwm": 70}
        self.cfg = [{"zero": None, "min": None, "max": None, "motor": 1, "angle": 1} for _ in range(3)]
        self.jog = None            # (joint, sign) while a jog button is held
        self.stop_flag = False
        self.notes = self.load_notes()

        new_file = not os.path.exists(LOG_PATH)
        self.logf = open(LOG_PATH, "a", newline="")
        self.log = csv.writer(self.logf)
        if new_file:
            self.log.writerow(["time", "event", "sel", "dir", "pwm", "J1_deg", "J2_deg", "J3_deg",
                               "J1_mV", "J2_mV", "J3_mV", "J1_rel", "J2_rel", "J3_rel"])
        self.log.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), "GUI session start"] + [""] * 12)

        self.build()
        self.connect()
        root.bind("<space>", lambda e: self.stop())
        root.bind("<Escape>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(30, self.poll)
        root.after(80, self.jog_tick)

    # ---------- UI ----------
    def build(self):
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")
        self.conn_lbl = ttk.Label(top, text="not connected", foreground="gray")
        self.conn_lbl.pack(side="left")
        stop_btn = tk.Button(top, text="STOP  (space)", bg="#c62828", fg="white", font=("Segoe UI", 14, "bold"),
                             activebackground="#8e0000", activeforeground="white", command=self.stop, padx=20)
        stop_btn.pack(side="right")

        pw = ttk.Frame(self.root, padding=(8, 0))
        pw.pack(fill="x")
        ttk.Label(pw, text="Motor power (PWM)").pack(side="left")
        self.pwm_var = tk.IntVar(value=70)
        self.pwm_scale = tk.Scale(pw, from_=30, to=200, resolution=10, orient="horizontal", length=300,
                                  variable=self.pwm_var, showvalue=True)
        self.pwm_scale.pack(side="left", padx=8)
        self.pwm_scale.bind("<ButtonRelease-1>", lambda e: self.apply_pwm())
        self.pwm_pct = ttk.Label(pw, text="27 %")
        self.pwm_pct.pack(side="left")
        self.move_lbl = ttk.Label(pw, text="stopped", font=("Segoe UI", 11, "bold"))
        self.move_lbl.pack(side="right")

        self.rows = []
        for i in range(3):
            self.rows.append(self.build_joint(i))

        bottom = ttk.Frame(self.root, padding=8)
        bottom.pack(fill="both", expand=True)
        bar = ttk.Frame(bottom)
        bar.pack(fill="x")
        ttk.Button(bar, text="Mark (save a line in the log)", command=self.mark).pack(side="left")
        ttk.Button(bar, text="Refresh stored limits", command=lambda: self.send(b"p")).pack(side="left", padx=6)
        ttk.Label(bar, text=f"log: {os.path.basename(LOG_PATH)}", foreground="gray").pack(side="right")
        self.msg = tk.Text(bottom, height=8, width=100, font=("Consolas", 9))
        self.msg.pack(fill="both", expand=True, pady=(6, 0))

    def build_joint(self, i):
        f = ttk.LabelFrame(self.root, text=NAMES[i], padding=8)
        f.pack(fill="x", padx=8, pady=4)
        r = {}
        left = ttk.Frame(f)
        left.grid(row=0, column=0, rowspan=2, sticky="w")
        r["rel"] = ttk.Label(left, text="+0.0°", font=("Consolas", 24, "bold"), width=8)
        r["rel"].pack(anchor="w")
        r["raw"] = ttk.Label(left, text="raw 0.0°   0 mV", foreground="gray")
        r["raw"].pack(anchor="w")

        jog = ttk.Frame(f)
        jog.grid(row=0, column=1, padx=10)
        for sign, txt in ((-1, "◀  −"), (+1, "+  ▶")):
            b = tk.Button(jog, text=txt, width=7, font=("Segoe UI", 13, "bold"))
            b.pack(side="left", padx=3)
            b.bind("<ButtonPress-1>", lambda e, j=i, s=sign: self.jog_start(j, s))
            b.bind("<ButtonRelease-1>", lambda e: self.jog_stop())
            b.bind("<Leave>", lambda e: self.jog_stop() if self.jog else None)

        lim = ttk.Frame(f)
        lim.grid(row=0, column=2, padx=10)
        ttk.Button(lim, text="Set zero here", command=lambda j=i: self.cmd_zero(j)).grid(row=0, column=0, padx=2, pady=1, sticky="ew")
        ttk.Button(lim, text="Set MIN here", command=lambda j=i: self.cmd(j, b"[")).grid(row=0, column=1, padx=2, pady=1, sticky="ew")
        ttk.Button(lim, text="Set MAX here", command=lambda j=i: self.cmd(j, b"]")).grid(row=0, column=2, padx=2, pady=1, sticky="ew")
        ttk.Button(lim, text="Clear", command=lambda j=i: self.cmd_clear(j)).grid(row=0, column=3, padx=2, pady=1, sticky="ew")
        ttk.Button(lim, text="Invert motor (+/−)", command=lambda j=i: self.cmd(j, b"i")).grid(row=1, column=0, columnspan=2, padx=2, pady=1, sticky="ew")
        ttk.Button(lim, text="Invert angle sign", command=lambda j=i: self.cmd(j, b"n")).grid(row=1, column=2, columnspan=2, padx=2, pady=1, sticky="ew")
        r["cfg"] = ttk.Label(lim, text="zero: unset   min: unset   max: unset", foreground="gray")
        r["cfg"].grid(row=2, column=0, columnspan=4, sticky="w")

        note = ttk.Frame(f)
        note.grid(row=0, column=3, padx=10, sticky="e")
        ttk.Label(note, text='"+" button physically moves:').pack(anchor="w")
        r["dir_var"] = tk.StringVar(value=self.notes.get(f"J{i+1}_plus_moves", "?"))
        cb = ttk.Combobox(note, values=DIR_CHOICES[i], textvariable=r["dir_var"], width=22, state="readonly")
        cb.pack(anchor="w")
        cb.bind("<<ComboboxSelected>>", lambda e: self.save_notes())
        ttk.Label(note, text="Moves at PWM ≥ (lowest that works):").pack(anchor="w")
        r["minpwm_var"] = tk.StringVar(value=self.notes.get(f"J{i+1}_min_pwm", ""))
        en = ttk.Entry(note, textvariable=r["minpwm_var"], width=8)
        en.pack(anchor="w")
        en.bind("<FocusOut>", lambda e: self.save_notes())
        en.bind("<Return>", lambda e: self.save_notes())

        r["bar"] = tk.Canvas(f, width=520, height=34, bg="white", highlightthickness=1, highlightbackground="#bbb")
        r["bar"].grid(row=1, column=1, columnspan=3, sticky="w", pady=(6, 0), padx=10)
        return r

    # ---------- serial ----------
    def connect(self):
        port = find_port()
        if not port:
            self.conn_lbl.config(text="No ESP32 found. Plug USB and restart.", foreground="red")
            return
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = port, 115200, 0.2
            s.dtr = False
            s.rts = False
            s.open()
        except Exception as e:
            self.conn_lbl.config(text=f"{port}: {e}", foreground="red")
            messagebox.showerror("Port busy?", f"Cannot open {port}.\nClose the Arduino Serial Monitor or ARM TERMINAL.\n\n{e}")
            return
        self.ser = s
        self.conn_lbl.config(text=f"connected on {port}", foreground="green")
        threading.Thread(target=self.reader, daemon=True).start()
        self.root.after(1500, lambda: self.send(b"p"))

    def reader(self):
        while not self.stop_flag:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
            except Exception:
                break
            if line:
                self.q.put(line)

    def send(self, b):
        if self.ser:
            try:
                self.ser.write(b)
            except Exception as e:
                self.add_msg(f"serial error: {e}")

    # ---------- commands ----------
    def select(self, j):
        if self.state["sel"] != j + 1:
            self.send(str(j + 1).encode())
            self.state["sel"] = j + 1

    def jog_start(self, j, sign):
        self.select(j)
        self.jog = (j, sign)
        self.send(b"+" if sign > 0 else b"-")

    def jog_stop(self):
        if self.jog:
            self.jog = None
            self.send(b"0")

    def jog_tick(self):
        if self.jog:
            self.send(b"+" if self.jog[1] > 0 else b"-")   # keeps the 250 ms pulse alive while held
        self.root.after(80, self.jog_tick)

    def stop(self):
        self.jog = None
        self.send(b"0")
        self.add_msg("STOP")

    def cmd(self, j, b):
        self.jog_stop()
        self.select(j)
        self.send(b)
        self.root.after(150, lambda: self.send(b"p"))

    def cmd_zero(self, j):
        c = self.cfg[j]
        if (c["min"] is not None or c["max"] is not None) and not messagebox.askyesno("Set zero",
                f"{NAMES[j]}: a new zero deletes the stored MIN/MAX of this joint.\nContinue?"):
            return
        self.cmd(j, b"z")

    def cmd_clear(self, j):
        if messagebox.askyesno("Clear", f"Delete zero and limits of {NAMES[j]}?"):
            self.cmd(j, b"c")

    def apply_pwm(self):
        target = self.pwm_var.get()
        steps = (target - self.state["pwm"]) // 10
        self.send((b"u" if steps > 0 else b"d") * abs(steps))

    def mark(self):
        s = self.state
        self.log.writerow([time.strftime("%H:%M:%S"), "mark", s["sel"], s["dir"], s["pwm"], *s["deg"], *s["mv"],
                           *[f"{x:.1f}" for x in s["rel"]]])
        self.add_msg("mark: " + "   ".join(f"J{i+1} rel {s['rel'][i]:+.1f} (raw {s['deg'][i]:.1f})" for i in range(3)))

    # ---------- notes ----------
    def load_notes(self):
        try:
            with open(NOTES_PATH) as f:
                return json.load(f)
        except Exception:
            return {}

    def save_notes(self):
        for i, r in enumerate(self.rows):
            self.notes[f"J{i+1}_plus_moves"] = r["dir_var"].get()
            self.notes[f"J{i+1}_min_pwm"] = r["minpwm_var"].get()
            c = self.cfg[i]
            self.notes[f"J{i+1}_stored"] = {"zero_raw": c["zero"], "min": c["min"], "max": c["max"],
                                            "motor_sign": c["motor"], "angle_sign": c["angle"]}
        self.notes["updated"] = time.strftime("%Y-%m-%d %H:%M:%S")
        with open(NOTES_PATH, "w") as f:
            json.dump(self.notes, f, indent=2)

    # ---------- update loop ----------
    def poll(self):
        n = 0
        while not self.q.empty() and n < 200:
            n += 1
            line = self.q.get()
            p = line.split(",")
            if p[0] == "S" and len(p) == 13:
                try:
                    s = self.state
                    s["deg"] = [float(x) for x in p[1:4]]
                    s["mv"] = [int(float(x)) for x in p[4:7]]
                    s["sel"], s["dir"], s["pwm"] = int(p[7]), int(p[8]), int(p[9])
                    s["rel"] = [float(x) for x in p[10:13]]
                    self.log.writerow([f"{time.time():.3f}", "", s["sel"], s["dir"], s["pwm"], *s["deg"], *s["mv"],
                                       *[f"{x:.1f}" for x in s["rel"]]])
                except ValueError:
                    pass
            elif line.startswith("#"):
                self.log.writerow([time.strftime("%H:%M:%S"), line] + [""] * 12)
                m = CFG_RE.match(line)
                if m:
                    j = int(m.group(1)) - 1
                    val = lambda t: None if t == "unset" else float(t)
                    self.cfg[j] = {"zero": val(m.group(2)), "min": val(m.group(3)), "max": val(m.group(4)),
                                   "motor": int(m.group(5) or 1), "angle": int(m.group(6) or 1)}
                    self.save_notes()
                else:
                    self.add_msg(line[2:])
        if n:
            self.redraw()
        self.root.after(30, self.poll)

    def redraw(self):
        s = self.state
        self.pwm_pct.config(text=f"{100 * s['pwm'] / 255:.0f} %")
        mv = {1: "MOVING +", -1: "MOVING −", 0: "stopped"}[s["dir"]]
        self.move_lbl.config(text=f"J{s['sel']} {mv}" if s["dir"] else "stopped",
                             foreground="#c62828" if s["dir"] else "black")
        for i, r in enumerate(self.rows):
            c = self.cfg[i]
            has_zero = c["zero"] is not None
            r["rel"].config(text=f"{s['rel'][i]:+.1f}°" if has_zero else f"{s['deg'][i]:.1f}°")
            warn = "  SENSOR LOW!" if s["mv"][i] < 100 else ("  SENSOR HIGH!" if s["mv"][i] > 3100 else "")
            r["raw"].config(text=f"raw {s['deg'][i]:.1f}°   {s['mv'][i]} mV{warn}"
                                 + ("" if has_zero else "   (no zero yet)"),
                            foreground="red" if warn else "gray")
            fmt = lambda v: "unset" if v is None else f"{v:+.1f}°"
            inv = lambda v: "INVERTED" if v < 0 else "normal"
            r["cfg"].config(text=f"zero: {'set' if has_zero else 'unset'}   min: {fmt(c['min'])}   max: {fmt(c['max'])}"
                                 f"   motor: {inv(c['motor'])}   angle: {inv(c['angle'])}")
            self.draw_bar(i, has_zero)

    def draw_bar(self, i, has_zero):
        cv = self.rows[i]["bar"]
        cv.delete("all")
        W, H, m = 520, 34, 10
        lo, hi = (-180.0, 180.0) if has_zero else (0.0, 360.0)
        if has_zero:   # angles are continuous now (can go past +-180): widen the bar to fit limits and reading
            c0 = self.cfg[i]
            vals = [v for v in (c0["min"], c0["max"], self.state["rel"][i]) if v is not None]
            lo = min(lo, 45 * ((min(vals) - 10) // 45))
            hi = max(hi, 45 * -((-(max(vals) + 10)) // 45))
        x = lambda a: m + (a - lo) / (hi - lo) * (W - 2 * m)
        cv.create_line(m, H / 2, W - m, H / 2, fill="#ccc", width=4)
        for a in range(int(lo), int(hi) + 1, 45):
            cv.create_line(x(a), H / 2 - 4, x(a), H / 2 + 4, fill="#999")
            cv.create_text(x(a), H - 5, text=str(a), font=("Segoe UI", 7), fill="#777")
        c = self.cfg[i]
        if has_zero and c["min"] is not None and c["max"] is not None:
            cv.create_line(x(c["min"]), H / 2, x(c["max"]), H / 2, fill="#81c784", width=6)
        for key in ("min", "max"):
            if has_zero and c[key] is not None:
                cv.create_line(x(c[key]), 3, x(c[key]), H - 12, fill="#c62828", width=2)
        val = self.state["rel"][i] if has_zero else self.state["deg"][i]
        val = max(lo, min(hi, val))
        col = "#1565c0" if self.state["sel"] == i + 1 else "#555"
        cv.create_polygon(x(val) - 6, 2, x(val) + 6, 2, x(val), 14, fill=col)

    def add_msg(self, t):
        self.msg.insert("end", time.strftime("%H:%M:%S ") + t + "\n")
        self.msg.see("end")

    def close(self):
        self.stop_flag = True
        try:
            self.send(b"0")
            time.sleep(0.1)
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.save_notes()
        self.logf.close()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    ArmGUI(root)
    root.mainloop()
