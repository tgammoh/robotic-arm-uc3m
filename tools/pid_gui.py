"""Robot arm PID window (ESP32 firmware: esp32_arm_pid). Run with ARM PID.bat.
Close ARM GUI / Arduino Serial Monitor first (only one program can use the port).

- Position control ON: the ESP32 holds all 3 joints (PID + friction FF + gravity FF), 200 Hz.
- Per joint: target, nudge, gains (Kp Ki Kd), friction FF, max duty, deadband, Send / Save to flash.
- Step test: steps of +A, back, -A, back; rise time, overshoot, settling, steady-state error; CSV saved.
- Auto-tune: short open-loop bursts, fits K/(s(tau s+1)) + friction + gravity, proposes the gains.
Units: u in % duty, angles in deg. Kp in %/deg, Ki in %/(deg*s), Kd in %/(deg/s)."""
import os, sys, time, json, csv, math, queue, threading, re, collections
import tkinter as tk
from tkinter import ttk, messagebox
import serial
from serial.tools import list_ports

HERE = os.path.dirname(os.path.abspath(__file__))
TEST_DIR = os.path.join(HERE, "pid_tests")
NAMES = ["J1 base", "J2 shoulder", "J3 elbow"]
DEFAULTS = {"kp": 2.0, "ki": 0.5, "kd": 0.03, "us": 6.0, "umax": 50.0, "db": 1.0}
# Suggested set 25 Nov 16:30 (after session_20261125_162302): J1 kept, J2/J3 softer kick + more damping
SUGGESTED = [
    {"kp": 2.5, "ki": 0.5, "kd": 0.03, "us": 6.0, "umax": 50.0, "db": 0.8},
    {"kp": 2.5, "ki": 1.0, "kd": 0.08, "us": 3.0, "umax": 50.0, "db": 1.0},
    {"kp": 2.0, "ki": 0.8, "kd": 0.06, "us": 2.0, "umax": 50.0, "db": 1.0},
]
PAR_KEYS = ["kp", "ki", "kd", "us", "umax", "db"]
PAR_LABELS = {"kp": "Kp", "ki": "Ki", "kd": "Kd", "us": "friction FF %", "umax": "max duty %", "db": "deadband °"}
CFG_RE = re.compile(r"# cfg J(\d) zero_raw=(\S+) min=(\S+) max=(\S+)")
PAR_RE = re.compile(r"# par J(\d) kp=(\S+) ki=(\S+) kd=(\S+) us=(\S+) umax=(\S+) db=(\S+)")
GRAV_RE = re.compile(r"# grav ga=(\S+) gb=(\S+)(?: vmax=(\S+))?")
AGGR = {"soft": 0.5, "normal": 0.8, "fast": 1.2}
WN_MAX = 8.0    # rad/s, cap because of gear backlash + 100 Hz data
TAU_MIN, TAU_MAX = 0.03, 0.15   # the fit cannot resolve tau outside this with 100 Hz data


def find_port():
    if len(sys.argv) > 1 and sys.argv[1].lower() != "auto":
        return sys.argv[1]
    for p in list_ports.comports():
        if any(k in (p.description or "") for k in ("CP210", "CH340", "CH910", "USB Serial", "USB-SERIAL")):
            return p.device
    return None


def solve3(A, b):
    """Solve a 3x3 linear system (Gauss with pivoting). Returns None if singular."""
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(3):
        p = max(range(c, 3), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            return None
        M[c], M[p] = M[p], M[c]
        for r in range(3):
            if r != c:
                f = M[r][c] / M[c][c]
                for k in range(c, 4):
                    M[r][k] -= f * M[c][k]
    return [M[i][3] / M[i][i] for i in range(3)]


def lsq(rows, y):
    """Least squares with 3 unknowns: rows = list of 3-vectors."""
    A = [[sum(r[i] * r[j] for r in rows) for j in range(3)] for i in range(3)]
    b = [sum(r[i] * yy for r, yy in zip(rows, y)) for i in range(3)]
    return solve3(A, b)


def fit_burst(t, y):
    """Fit y = q0 + b*(t - tau*(1-e^-t/tau)) + v0*tau*(1-e^-t/tau). Returns (b, tau, rms)."""
    best = None
    for k in range(40):
        tau = 0.005 * (80 ** (k / 39))          # 5 ms .. 400 ms
        rows = []
        for tt in t:
            e = tau * (1 - math.exp(-tt / tau))
            rows.append([1.0, tt - e, e])
        sol = lsq(rows, y)
        if not sol:
            continue
        sse = sum((sol[0] + sol[1] * r[1] + sol[2] * r[2] - yy) ** 2 for r, yy in zip(rows, y))
        if best is None or sse < best[0]:
            best = (sse, sol[1], tau)
    if not best:
        return None
    return best[1], best[2], math.sqrt(best[0] / len(t))


def step_metrics(t, y, u, y0, target, band_min=1.0):
    step = target - y0
    res = {"step": step}
    if abs(step) < 0.5 or len(t) < 5:
        return res
    x = [(v - y0) / step for v in y]
    t10 = next((tt for tt, xx in zip(t, x) if xx >= 0.1), None)
    t90 = next((tt for tt, xx in zip(t, x) if xx >= 0.9), None)
    res["rise"] = (t90 - t10) if (t10 is not None and t90 is not None) else None
    res["overshoot"] = max(0.0, (max(x) - 1.0) * 100)
    band = max(0.02 * abs(step), band_min)
    outside = [tt for tt, v in zip(t, y) if abs(v - target) > band]
    res["settling"] = outside[-1] if outside else 0.0
    if outside and outside[-1] >= t[-1] - 0.02:
        res["settling"] = None                     # never settled inside the window
    tail = [v for tt, v in zip(t, y) if tt >= t[-1] - 0.5]
    res["sse"] = sum(tail) / len(tail) - target if tail else None
    res["umax"] = max(abs(v) for v in u) if u else None
    return res


class PidGUI:
    def __init__(self, root):
        self.root = root
        root.title("Robot arm PID")
        self.ser = None
        self.stop_flag = False
        self.q = queue.Queue()             # text lines from the reader
        self.ui = queue.Queue()            # callables posted by worker threads
        self.data = collections.deque(maxlen=1500)   # (t, q[3], r[3], u[3], flags)
        self.rec = None                    # list while a test records
        self.rej_count = [0, 0, 0]
        self.flags = 0
        self.cfg = [{"zero": None, "min": None, "max": None} for _ in range(3)]
        self.busy = False
        self.busy_abort = False
        self.jog = None
        self.last_q = None
        os.makedirs(TEST_DIR, exist_ok=True)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        # session log (text, for Claude/the report) + all 100 Hz samples of the session
        self.slog = open(os.path.join(TEST_DIR, f"session_{stamp}.log"), "a", buffering=1, encoding="utf-8")
        self.live = open(os.path.join(TEST_DIR, f"session_{stamp}_live.csv"), "w", newline="", buffering=1)
        self.live_w = csv.writer(self.live)
        self.live_w.writerow(["t", "q1", "q2", "q3", "r1", "r2", "r3", "u1", "u2", "u3", "flags"])
        self.log_lock = threading.Lock()
        self.build()
        self.connect()
        root.bind("<space>", lambda e: self.stop())
        root.bind("<Escape>", lambda e: self.stop())
        root.protocol("WM_DELETE_WINDOW", self.close)
        root.after(30, self.poll)
        root.after(100, self.heartbeat)
        root.after(80, self.jog_tick)
        root.after(120, self.redraw_plot)

    # ================= UI =================
    def build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        self.conn_lbl = ttk.Label(top, text="not connected", foreground="gray")
        self.conn_lbl.pack(side="left")
        self.mode_lbl = tk.Label(top, text="JOG", font=("Segoe UI", 12, "bold"), fg="white", bg="#757575", padx=10)
        self.mode_lbl.pack(side="left", padx=10)
        ttk.Button(top, text="Position control ON", command=self.pos_on).pack(side="left")
        ttk.Button(top, text="OFF (jog mode)", command=lambda: self.send_line("M J")).pack(side="left", padx=4)
        ttk.Button(top, text="Reset faults", command=lambda: self.send_line("R")).pack(side="left", padx=4)
        self.fault_lbl = ttk.Label(top, text="", foreground="red", font=("Segoe UI", 10, "bold"))
        self.fault_lbl.pack(side="left", padx=8)
        tk.Button(top, text="STOP  (space)", bg="#c62828", fg="white", font=("Segoe UI", 13, "bold"),
                  activebackground="#8e0000", command=self.stop, padx=16).pack(side="right")
        ttk.Label(top, text="speed limit °/s (0 = raw steps)").pack(side="right", padx=(10, 2))
        self.vmax_var = tk.StringVar(value="0")
        e = ttk.Entry(top, textvariable=self.vmax_var, width=6)
        e.pack(side="right")
        e.bind("<Return>", lambda ev: self.send_line(f"V {self.fnum(self.vmax_var, 0)}"))

        mid = ttk.Frame(self.root, padding=(6, 0))
        mid.pack(fill="x")
        self.rows = [self.build_joint(mid, i) for i in range(3)]

        gr = ttk.Frame(self.root, padding=6)
        gr.pack(fill="x")
        ttk.Label(gr, text="Gravity FF (%):  u2 += Ga·cos q2 + Gb·cos(q2+q3),  u3 += Gb·cos(q2+q3)").pack(side="left")
        self.ga_var, self.gb_var = tk.StringVar(value="0"), tk.StringVar(value="0")
        for lab, var in (("Ga", self.ga_var), ("Gb", self.gb_var)):
            ttk.Label(gr, text=lab).pack(side="left", padx=(10, 2))
            ttk.Entry(gr, textvariable=var, width=7).pack(side="left")
        ttk.Button(gr, text="Send", command=self.send_grav).pack(side="left", padx=4)
        ttk.Button(gr, text="Save ALL to ESP32 flash", command=self.save_flash).pack(side="right")
        ttk.Button(gr, text="Read from ESP32", command=lambda: self.send_line("P")).pack(side="right", padx=4)

        bot = ttk.Frame(self.root, padding=6)
        bot.pack(fill="both", expand=True)
        left = ttk.LabelFrame(bot, text="Live plot (last 6 s)", padding=4)
        left.pack(side="left", fill="both", expand=True)
        sel = ttk.Frame(left)
        sel.pack(fill="x")
        self.plot_j = tk.IntVar(value=0)
        for i in range(3):
            ttk.Radiobutton(sel, text=NAMES[i], variable=self.plot_j, value=i).pack(side="left")
        ttk.Label(sel, text="  blue = angle, gray = setpoint, orange = duty %", foreground="gray").pack(side="left")
        self.plot = tk.Canvas(left, width=560, height=230, bg="white", highlightthickness=1, highlightbackground="#bbb")
        self.plot.pack(fill="both", expand=True)
        self.msg = tk.Text(left, height=7, width=70, font=("Consolas", 9))
        self.msg.pack(fill="x", pady=(4, 0))

        right = ttk.LabelFrame(bot, text="Tests", padding=4)
        right.pack(side="left", fill="both", padx=(6, 0))
        f = ttk.Frame(right)
        f.pack(fill="x")
        ttk.Label(f, text="Joint").grid(row=0, column=0, sticky="w")
        self.test_j = tk.StringVar(value=NAMES[0])
        ttk.Combobox(f, values=NAMES, textvariable=self.test_j, width=12, state="readonly").grid(row=0, column=1, sticky="w")
        ttk.Label(f, text="Step size °").grid(row=1, column=0, sticky="w")
        self.amp_var = tk.StringVar(value="10")
        ttk.Combobox(f, values=["5", "10", "20", "30"], textvariable=self.amp_var, width=6).grid(row=1, column=1, sticky="w")
        ttk.Label(f, text="Hold each step s").grid(row=2, column=0, sticky="w")
        self.hold_var = tk.StringVar(value="2.5")
        ttk.Entry(f, textvariable=self.hold_var, width=6).grid(row=2, column=1, sticky="w")
        self.raw_var = tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="raw steps (speed limit off during test)", variable=self.raw_var).grid(row=3, column=0, columnspan=2, sticky="w")
        ttk.Button(f, text="Run step test", command=self.run_step_test).grid(row=4, column=0, columnspan=2, sticky="ew", pady=3)
        ttk.Separator(f).grid(row=5, column=0, columnspan=2, sticky="ew", pady=4)
        ttk.Label(f, text="Auto-tune response").grid(row=6, column=0, sticky="w")
        self.aggr_var = tk.StringVar(value="normal")
        ttk.Combobox(f, values=list(AGGR), textvariable=self.aggr_var, width=8, state="readonly").grid(row=6, column=1, sticky="w")
        ttk.Button(f, text="Auto-tune this joint", command=self.run_autotune).grid(row=7, column=0, columnspan=2, sticky="ew", pady=3)
        ttk.Label(f, text="Order: J1, then J3, then J2 (J2 uses Gb from J3).\nJoint near mid travel, at least 25° free each side.",
                  foreground="gray", justify="left").grid(row=8, column=0, columnspan=2, sticky="w")
        self.res = tk.Text(right, height=11, width=46, font=("Consolas", 9))
        self.res.pack(fill="x", pady=4)
        self.tplot = tk.Canvas(right, width=340, height=170, bg="white", highlightthickness=1, highlightbackground="#bbb")
        self.tplot.pack(fill="x")

    def build_joint(self, parent, i):
        f = ttk.LabelFrame(parent, text=NAMES[i], padding=6)
        f.pack(side="left", fill="both", expand=True, padx=3, pady=3)
        r = {}
        r["ang"] = ttk.Label(f, text="+0.0°", font=("Consolas", 22, "bold"))
        r["ang"].grid(row=0, column=0, columnspan=4, sticky="w")
        r["info"] = ttk.Label(f, text="set +0.0°   u +0.0 %", foreground="gray")
        r["info"].grid(row=1, column=0, columnspan=4, sticky="w")
        r["bar"] = tk.Canvas(f, width=300, height=26, bg="white", highlightthickness=1, highlightbackground="#bbb")
        r["bar"].grid(row=2, column=0, columnspan=4, pady=2)
        mv = ttk.Frame(f)
        mv.grid(row=3, column=0, columnspan=4, sticky="w")
        for txt, sgn in (("◀ −", -1), ("+ ▶", +1)):
            b = tk.Button(mv, text=txt, width=5, font=("Segoe UI", 11, "bold"))
            b.pack(side="left", padx=2)
            b.bind("<ButtonPress-1>", lambda e, j=i, s=sgn: self.jog_start(j, s))
            b.bind("<ButtonRelease-1>", lambda e: self.jog_stop())
        ttk.Label(mv, text=" target").pack(side="left")
        r["tgt"] = tk.StringVar(value="0")
        en = ttk.Entry(mv, textvariable=r["tgt"], width=7)
        en.pack(side="left")
        en.bind("<Return>", lambda e, j=i: self.go(j))
        ttk.Button(mv, text="Go", width=4, command=lambda j=i: self.go(j)).pack(side="left", padx=2)
        r["rej"] = ttk.Label(f, text="rejected samples: 0", foreground="gray")
        r["rej"].grid(row=4, column=0, columnspan=4, sticky="w")
        r["par"] = {}
        for k, key in enumerate(PAR_KEYS):
            ttk.Label(f, text=PAR_LABELS[key]).grid(row=5 + k // 2, column=(k % 2) * 2, sticky="e", padx=(4, 2))
            v = tk.StringVar(value=str(SUGGESTED[i][key]))
            ttk.Entry(f, textvariable=v, width=8).grid(row=5 + k // 2, column=(k % 2) * 2 + 1, sticky="w")
            r["par"][key] = v
        bf = ttk.Frame(f)
        bf.grid(row=8, column=0, columnspan=4, sticky="ew", pady=(4, 0))
        ttk.Button(bf, text="Send gains", command=lambda j=i: self.send_gains(j)).pack(side="left")
        ttk.Button(bf, text="Suggested", command=lambda j=i: self.defaults(j)).pack(side="left", padx=3)
        return r

    # ================= serial =================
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
            messagebox.showerror("Port busy?", f"Cannot open {port}.\nClose ARM GUI / Arduino Serial Monitor.\n\n{e}")
            return
        self.ser = s
        self.conn_lbl.config(text=f"connected on {port}", foreground="green")
        threading.Thread(target=self.reader, daemon=True).start()
        self.root.after(1200, lambda: (self.send_line("Q 1"), self.send(b"p"),
            self.add_msg("Fields show the SUGGESTED gains (not sent yet): press Send gains on each joint to test. "
                         "'Read from ESP32' shows what is stored.")))

    def reader(self):
        while not self.stop_flag:
            try:
                line = self.ser.readline().decode(errors="ignore").strip()
            except Exception:
                break
            if not line:
                continue
            if line.startswith("Q,"):
                p = line.split(",")
                if len(p) == 12:
                    try:
                        v = [float(x) for x in p[2:11]]
                        s = (int(p[1]) / 1000.0, v[0:3], v[3:6], v[6:9], int(p[11]))
                    except ValueError:
                        continue
                    self.data.append(s)
                    self.last_q = s
                    with self.log_lock:
                        self.live_w.writerow([p[1], *p[2:12]])
                    if self.rec is not None:
                        self.rec.append(s)
            else:
                self.q.put(line)

    def send(self, b):
        if self.ser:
            try:
                self.ser.write(b)
            except Exception as e:
                self.post(lambda: self.add_msg(f"serial error: {e}"))

    def send_line(self, txt):
        self.send((txt + "\n").encode())

    def heartbeat(self):
        self.send_line("H")
        self.root.after(100, self.heartbeat)

    # ================= commands =================
    def fnum(self, var, default):
        try:
            return float(var.get().replace(",", "."))
        except ValueError:
            return default

    def pos_on(self):
        self.send_line("M P")

    def stop(self):
        self.jog = None
        self.busy_abort = True
        self.send_line("X")
        self.send(b"0")
        self.add_msg("STOP")

    def in_pos(self):
        return bool(self.flags & 64)

    def go(self, j):
        if not self.in_pos():
            self.add_msg("Turn position control ON first.")
            return
        v = self.fnum(self.rows[j]["tgt"], None)
        if v is None:
            self.add_msg("Target: type a number.")
            return
        self.set_target(j, v)

    def set_target(self, j, v):
        parts = ["*", "*", "*"]
        parts[j] = f"{v:.2f}"
        self.send_line("T " + " ".join(parts))

    def jog_start(self, j, sign):
        if self.in_pos():                       # in position mode the arrows move the target by 5 deg
            cur = self.last_q[2][j] if self.last_q else 0.0
            self.set_target(j, cur + 5 * sign)
            return
        self.send(str(j + 1).encode())
        self.jog = (j, sign)
        self.send(b"+" if sign > 0 else b"-")

    def jog_stop(self):
        if self.jog:
            self.jog = None
            self.send(b"0")

    def jog_tick(self):
        if self.jog:
            self.send(b"+" if self.jog[1] > 0 else b"-")
        self.root.after(80, self.jog_tick)

    def gains(self, j):
        return {k: self.fnum(self.rows[j]["par"][k], DEFAULTS[k]) for k in PAR_KEYS}

    def send_gains(self, j):
        g = self.gains(j)
        self.slog_write(f"SEND {NAMES[j]} " + " ".join(f"{k}={g[k]}" for k in PAR_KEYS))
        self.send_line(f"K {j+1} {g['kp']:.4f} {g['ki']:.4f} {g['kd']:.5f}")
        self.send_line(f"U {j+1} {g['us']:.2f} {g['umax']:.1f} {g['db']:.2f}")

    def defaults(self, j):
        for k in PAR_KEYS:
            self.rows[j]["par"][k].set(str(SUGGESTED[j][k]))

    def send_grav(self):
        self.slog_write(f"SEND gravity Ga={self.ga_var.get()} Gb={self.gb_var.get()}")
        self.send_line(f"A {self.fnum(self.ga_var, 0):.3f} {self.fnum(self.gb_var, 0):.3f}")

    def save_flash(self):
        for j in range(3):
            self.send_gains(j)
        self.send_grav()
        self.send_line(f"V {self.fnum(self.vmax_var, 0)}")
        self.root.after(200, lambda: self.send_line("E"))

    # ================= main-thread loop =================
    def post(self, fn):
        self.ui.put(fn)

    def poll(self):
        while not self.ui.empty():
            try:
                self.ui.get()()
            except Exception as e:
                self.add_msg(f"ui error: {e}")
        n = 0
        while not self.q.empty() and n < 100:
            n += 1
            line = self.q.get()
            m = CFG_RE.match(line)
            if m:
                j = int(m.group(1)) - 1
                val = lambda t: None if t == "unset" else float(t)
                self.cfg[j] = {"zero": val(m.group(2)), "min": val(m.group(3)), "max": val(m.group(4))}
                continue
            m = PAR_RE.match(line)
            if m:
                j = int(m.group(1)) - 1
                for k, key in enumerate(PAR_KEYS):
                    self.rows[j]["par"][key].set(m.group(k + 2))
                continue
            m = GRAV_RE.match(line)
            if m:
                self.ga_var.set(m.group(1))
                self.gb_var.set(m.group(2))
                if m.group(3):
                    self.vmax_var.set(m.group(3))
                continue
            if line.startswith("#"):
                self.add_msg(line[2:])
        self.update_labels()
        self.root.after(30, self.poll)

    def update_labels(self):
        s = self.last_q
        if not s:
            return
        t, q, r, u, f = s
        self.flags = f
        for i in range(3):
            if f & (1 << i):
                self.rej_count[i] += 1
        if f & 128:
            self.mode_lbl.config(text="OPEN-LOOP TEST", bg="#ef6c00")
        elif f & 64:
            self.mode_lbl.config(text="POSITION", bg="#2e7d32")
        else:
            self.mode_lbl.config(text="JOG", bg="#757575")
        faults = [NAMES[i] for i in range(3) if f & (8 << i)]
        self.fault_lbl.config(text=("SENSOR FAULT: " + ", ".join(faults)) if faults else "")
        for i, row in enumerate(self.rows):
            row["ang"].config(text=f"{q[i]:+.1f}°")
            row["info"].config(text=f"set {r[i]:+.1f}°   error {r[i]-q[i]:+.1f}°   u {u[i]:+.0f} %")
            row["rej"].config(text=f"rejected samples: {self.rej_count[i]}",
                              foreground="red" if f & (1 << i) else "gray")
            self.draw_bar(i, q[i], r[i])

    def draw_bar(self, i, q, r):
        cv = self.rows[i]["bar"]
        cv.delete("all")
        c = self.cfg[i]
        if c["min"] is None or c["max"] is None:
            cv.create_text(150, 13, text="limits not set", fill="#999")
            return
        lo, hi = c["min"] - 10, c["max"] + 10
        x = lambda a: 8 + (max(lo, min(hi, a)) - lo) / (hi - lo) * 284
        cv.create_line(8, 13, 292, 13, fill="#ddd", width=4)
        cv.create_line(x(c["min"]), 13, x(c["max"]), 13, fill="#81c784", width=6)
        for a in (c["min"], c["max"]):
            cv.create_line(x(a), 2, x(a), 24, fill="#c62828", width=2)
        cv.create_line(x(r), 4, x(r), 22, fill="#999", width=2, dash=(2, 2))
        cv.create_polygon(x(q) - 5, 2, x(q) + 5, 2, x(q), 12, fill="#1565c0")

    def slog_write(self, t):
        with self.log_lock:
            self.slog.write(time.strftime("%H:%M:%S ") + t + "\n")

    def add_msg(self, t):
        self.slog_write(t)
        self.msg.insert("end", time.strftime("%H:%M:%S ") + t + "\n")
        self.msg.see("end")

    # ================= plots =================
    def draw_series(self, cv, samples, j, t0=None, span=None, mark=None):
        cv.delete("all")
        W, H = int(cv.winfo_width() or 560), int(cv.winfo_height() or 230)
        if W < 50:
            W, H = int(cv["width"]), int(cv["height"])
        if len(samples) < 2:
            return
        t0 = samples[0][0] if t0 is None else t0
        span = (samples[-1][0] - t0) if span is None else span
        span = max(span, 0.5)
        ys = [s[1][j] for s in samples] + [s[2][j] for s in samples]
        lo, hi = min(ys), max(ys)
        if hi - lo < 4:
            mid = (hi + lo) / 2
            lo, hi = mid - 2, mid + 2
        pad = 0.1 * (hi - lo)
        lo, hi = lo - pad, hi + pad
        L, R, T, B = 44, W - 36, 8, H - 18
        X = lambda t: L + (t - t0) / span * (R - L)
        Y = lambda v: B - (v - lo) / (hi - lo) * (B - T)
        U = lambda v: B - (v + 100) / 200 * (B - T)
        cv.create_rectangle(L, T, R, B, outline="#ccc")
        for k in range(5):
            v = lo + k * (hi - lo) / 4
            cv.create_text(L - 4, Y(v), text=f"{v:.0f}", anchor="e", font=("Segoe UI", 7), fill="#1565c0")
        for v in (-100, 0, 100):
            cv.create_text(R + 4, U(v), text=f"{v}%", anchor="w", font=("Segoe UI", 7), fill="#ef6c00")
        cv.create_line(L, U(0), R, U(0), fill="#f3e0cc")
        cv.create_text((L + R) / 2, H - 6, text=f"{span:.1f} s", font=("Segoe UI", 7), fill="#777")
        if mark:
            for tm in mark:
                cv.create_line(X(tm), T, X(tm), B, fill="#ddd", dash=(2, 2))
        for idx, col, w in ((3, "#ef6c00", 1), (2, "#9e9e9e", 1), (1, "#1565c0", 2)):
            pts = []
            for s in samples:
                if s[0] < t0:
                    continue
                v = s[idx][j]
                pts += [X(s[0]), U(v) if idx == 3 else Y(v)]
            if len(pts) >= 4:
                cv.create_line(*pts, fill=col, width=w)

    def redraw_plot(self):
        d = list(self.data)
        if d:
            tnow = d[-1][0]
            d = [s for s in d if s[0] >= tnow - 6]
            self.draw_series(self.plot, d, self.plot_j.get(), t0=tnow - 6, span=6)
        self.root.after(120, self.redraw_plot)

    # ================= tests (worker threads) =================
    def joint_index(self):
        return NAMES.index(self.test_j.get())

    def start_worker(self, fn):
        if self.busy:
            self.add_msg("A test is already running.")
            return
        if not self.last_q:
            self.add_msg("No data from the ESP32 (is esp32_arm_pid flashed?).")
            return
        self.busy = True
        self.busy_abort = False

        def wrap():
            try:
                fn()
            except Exception as e:
                self.post(lambda: self.add_msg(f"test error: {e}"))
            finally:
                self.busy = False
        threading.Thread(target=wrap, daemon=True).start()

    def wait(self, sec):
        end = time.time() + sec
        while time.time() < end:
            if self.busy_abort:
                raise RuntimeError("stopped by user")
            time.sleep(0.01)

    def ensure_pos(self):
        if not self.in_pos():
            self.send_line("M P")
            self.wait(0.6)
        if not self.in_pos():
            raise RuntimeError("position control did not start (limits set? sensor fault?)")

    def set_res(self, txt):
        self.slog_write("RESULT\n" + txt)
        self.post(lambda: (self.res.delete("1.0", "end"), self.res.insert("end", txt)))

    def run_step_test(self):
        j = self.joint_index()
        amp = self.fnum(self.amp_var, 10)
        hold = max(1.0, self.fnum(self.hold_var, 2.5))
        raw = self.raw_var.get()
        self.start_worker(lambda: self.step_worker(j, amp, hold, raw))

    def step_worker(self, j, amp, hold, raw):
        c = self.cfg[j]
        if c["min"] is None or c["max"] is None:
            raise RuntimeError("limits of this joint not known")
        self.ensure_pos()
        vmax_saved = self.fnum(self.vmax_var, 0)
        if raw:
            self.send_line("V 0")
        base = round(self.last_q[1][j], 1)
        self.set_target(j, base)
        self.wait(1.0)
        seq = []
        for tgt in (base + amp, base, base - amp, base):
            if c["min"] + 3 <= tgt <= c["max"] - 3:
                seq.append(tgt)
        if len(seq) < 2:
            raise RuntimeError("not enough room for this step size here: move the joint toward mid travel")
        self.rec = []
        results, marks, prev = [], [], base
        t_start = self.last_q[0]
        try:
            for tgt in seq:
                k0 = len(self.rec)
                t0 = self.last_q[0]
                y0 = self.last_q[1][j]
                marks.append(t0)
                self.set_target(j, tgt)
                self.wait(hold)
                part = [s for s in self.rec[k0:] if s[0] >= t0]
                m = step_metrics([s[0] - t0 for s in part], [s[1][j] for s in part], [s[3][j] for s in part],
                                 y0, tgt, band_min=max(1.0, self.gains(j)["db"] + 0.5))
                m["from"], m["to"] = prev, tgt
                results.append(m)
                prev = tgt
        finally:
            samples, self.rec = self.rec, None
            if raw:
                self.send_line(f"V {vmax_saved}")
        fmt = lambda v, f: "  -  " if v is None else f.format(v)
        g = self.gains(j)
        txt = f"{NAMES[j]}  Kp {g['kp']:.3g}  Ki {g['ki']:.3g}  Kd {g['kd']:.3g}  us {g['us']:.3g}\n"
        txt += "step        rise s  overs %  settle s  ss err°  |u|max\n"
        for m in results:
            txt += (f"{m['from']:+6.1f}>{m['to']:+6.1f} {fmt(m.get('rise'), '{:6.2f}')}  {fmt(m.get('overshoot'), '{:6.1f}')}"
                    f"   {fmt(m.get('settling'), '{:6.2f}')}   {fmt(m.get('sse'), '{:+6.2f}')}  {fmt(m.get('umax'), '{:5.0f}')}\n")
        txt += "settle '-' = not inside ±max(2%, deadband+0.5°) by the end"
        name = os.path.join(TEST_DIR, f"step_J{j+1}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
        with open(name, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "q1", "q2", "q3", "r1", "r2", "r3", "u1", "u2", "u3", "flags", "kp", "ki", "kd", "us", "umax", "db"])
            for s in samples:
                w.writerow([f"{s[0]:.3f}", *s[1], *s[2], *s[3], s[4], *[g[k] for k in PAR_KEYS]])
        self.set_res(txt + f"\nsaved {os.path.basename(name)}")
        self.post(lambda: self.draw_series(self.tplot, samples, j, t0=t_start, mark=marks))

    def run_autotune(self):
        j = self.joint_index()
        aggr = AGGR[self.aggr_var.get()]
        if not messagebox.askyesno("Auto-tune", f"{NAMES[j]} will make short open-loop moves (up to about 20° each way).\n"
                                   "Keep the area clear and a hand near STOP (space). Start?"):
            return
        self.start_worker(lambda: self.tune_worker(j, aggr))

    def burst(self, j, duty, ms, maxdeg):
        """Open-loop burst. Returns the samples recorded while it ran (t from burst start)."""
        self.rec = []
        self.send_line(f"O {j+1} {duty:.1f} {int(ms)} {maxdeg:.1f}")
        t_end = time.time() + ms / 1000 + 1.0
        seen = False
        while time.time() < t_end:
            self.wait(0.02)
            if self.rec and any(s[4] & 128 for s in self.rec):
                seen = True
                if not (self.rec[-1][4] & 128):
                    break
        self.wait(0.05)
        samples, self.rec = self.rec, None
        on = [s for s in samples if s[4] & 128]
        if not seen or len(on) < 3:
            return []
        t0 = on[0][0] - 0.005
        return [(s[0] - t0, s) for s in on]

    def tune_worker(self, j, aggr):
        c = self.cfg[j]
        if c["min"] is None or c["max"] is None:
            raise RuntimeError("limits of this joint not known")
        log = []

        def say(t):
            log.append(t)
            self.set_res("\n".join(log[-11:]))
        self.ensure_pos()
        q = self.last_q[1][j]
        room = min(q - c["min"], c["max"] - q) - 4
        if room < 12:
            raise RuntimeError(f"only {room:.0f}° free on one side: move the joint toward mid travel first")
        maxdeg = min(20.0, room)
        say(f"{NAMES[j]}: {maxdeg:.0f}° per burst")
        # 1. breakaway in both directions
        brk = {}
        for sgn in (+1, -1):
            for duty in range(6, 61, 3):
                b = self.burst(j, sgn * duty, 300, 3.0)
                moved = abs(b[-1][1][1][j] - b[0][1][1][j]) if b else 0
                self.wait(0.35)
                if moved > 1.0:
                    brk[sgn] = duty
                    break
            if sgn not in brk:
                raise RuntimeError(f"no motion up to 60 % duty in direction {sgn:+d}")
            say(f"breakaway {'+' if sgn > 0 else '-'}: {brk[sgn]} %")
        # 2. bursts at two levels, alternating direction
        u1 = min(80, max(brk.values()) + 10)
        u2 = min(85, u1 + 15)
        fits = []
        for duty in (u1, -u1, u2, -u2):
            b = self.burst(j, duty, 700, maxdeg)
            self.wait(0.5)
            if len(b) < 8:
                say(f"burst {duty:+.0f} %: too few samples, skipped")
                continue
            t = [x[0] for x in b]
            y = [x[1][1][j] for x in b]
            r = fit_burst(t, y)
            if not r:
                continue
            speed, tau, rms = r
            pose = (sum(x[1][1][1] for x in b) / len(b), sum(x[1][1][2] for x in b) / len(b))
            fits.append((duty, speed, tau, pose))
            say(f"burst {duty:+5.0f} %: speed {speed:+7.1f} °/s  tau {tau*1000:4.0f} ms  fit rms {rms:.2f}°")
        if len(fits) < 3:
            raise RuntimeError("not enough good bursts to fit the model")
        # 3. speed = K*(u - s*sign(u) - g)  ->  unknowns K, K*s, K*g
        sol = lsq([[d, -math.copysign(1, d), -1.0] for d, _, _, _ in fits], [v for _, v, _, _ in fits])
        if not sol:
            raise RuntimeError("fit failed")
        K, Ks, Kg = sol
        if K <= 0:
            raise RuntimeError("positive duty made the angle go DOWN: motor/sensor sign is wrong, do not use position mode")
        s_fric, g_hold = Ks / K, Kg / K
        tau = sorted(f[2] for f in fits)[len(fits) // 2]
        if not TAU_MIN <= tau <= TAU_MAX:
            say(f"tau fit {tau*1000:.0f} ms not reliable, using {min(max(tau, TAU_MIN), TAU_MAX)*1000:.0f} ms")
            tau = min(max(tau, TAU_MIN), TAU_MAX)
        if s_fric < 0:
            say(f"friction came out {s_fric:.1f} % (joint drifted?): using half the breakaway instead")
            s_fric = 0.5 * min(brk.values())
        drift = max(f[3][0] for f in fits) - min(f[3][0] for f in fits) if j == 1 else 0
        # 4. gains for K/(s(tau s+1)) with PD + small I
        wn = min(aggr / tau, WN_MAX)
        zeta = 0.9
        kp = min(tau * wn * wn / K, 10.0)
        kd = max(0.0, (2 * zeta * wn * tau - 1) / K)
        ki = 0.05 * kp * wn
        us = max(0.0, min(25.0, 0.6 * s_fric))
        out = {"K": K, "tau": tau, "friction": s_fric, "gravity_here": g_hold, "wn": wn,
               "kp": kp, "ki": ki, "kd": kd, "us": us, "bursts": fits}
        say(f"K {K:.2f} °/s per %   tau {tau*1000:.0f} ms   friction {s_fric:.1f} %   gravity here {g_hold:+.1f} %")
        say(f"-> Kp {kp:.3f}  Ki {ki:.3f}  Kd {kd:.4f}  friction FF {us:.1f} %  (wn {wn:.1f} rad/s)")
        # 5. gravity constants
        q2 = sum(f[3][0] for f in fits) / len(fits)
        q3 = sum(f[3][1] for f in fits) / len(fits)
        c2, c23 = math.cos(math.radians(q2)), math.cos(math.radians(q2 + q3))
        grav_msg = ""
        if j == 2:
            if abs(c23) > 0.4:
                out["gb"] = g_hold / c23
                grav_msg = f"Gb = {out['gb']:.1f} %"
            else:
                grav_msg = "forearm too close to vertical, Gb not estimated (put it near horizontal)"
        elif j == 1:
            if drift > 6:
                grav_msg = f"J2 drifted {drift:.0f}° between bursts: Ga not trusted, set it by hand (see notes)"
            elif abs(c2) > 0.4:
                gb = self.fnum(self.gb_var, 0)
                out["ga"] = (g_hold - gb * c23) / c2
                grav_msg = f"Ga = {out['ga']:.1f} % (using Gb {gb:.1f})"
            else:
                grav_msg = "upper arm too close to vertical, Ga not estimated"
        if grav_msg:
            say(grav_msg)
        say("Values copied into the fields: check them, press Send gains, then run a step test.")

        def apply():
            row = self.rows[j]["par"]
            row["kp"].set(f"{kp:.3f}")
            row["ki"].set(f"{ki:.3f}")
            row["kd"].set(f"{kd:.4f}")
            row["us"].set(f"{us:.1f}")
            if "gb" in out:
                self.gb_var.set(f"{out['gb']:.2f}")
            if "ga" in out:
                self.ga_var.set(f"{out['ga']:.2f}")
        self.post(apply)
        name = os.path.join(TEST_DIR, f"autotune_J{j+1}_{time.strftime('%Y%m%d_%H%M%S')}.json")
        with open(name, "w") as f:
            json.dump(out, f, indent=2)

    def close(self):
        self.stop_flag = True
        try:
            self.send_line("X")
            self.send_line("Q 0")
            time.sleep(0.1)
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        try:
            self.slog.close()
            self.live.close()
        except Exception:
            pass
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    PidGUI(root)
    root.mainloop()
