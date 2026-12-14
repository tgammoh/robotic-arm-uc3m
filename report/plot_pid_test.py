"""Plot PID test recordings from the arm console for the report.

Usage:
    python plot_pid_test.py recording.csv            # all three joints
    python plot_pid_test.py recording.csv --joint 2  # one joint only

Input: the CSV saved by the console's Record button
    (t_ms,q1,q2,q3,r1,r2,r3,u1,u2,u3,flags,...), or a pid_gui session/step CSV
    (t,q1,q2,q3,r1,r2,r3,u1,u2,u3,flags,...).
Output: figures/pid_J1.png, pid_J2.png, pid_J3.png (used by report.tex)
Each figure: top = reference r and measured angle q (deg),
             bottom = control signal u (% PWM duty).
"""
import argparse
import csv
import math
import os

import matplotlib.pyplot as plt

NAMES = {1: "J1 base", 2: "J2 shoulder", 3: "J3 elbow"}


def load(path):
    cols = {}
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            for k, v in row.items():
                try:
                    cols.setdefault(k, []).append(float(v))
                except (TypeError, ValueError):
                    cols.setdefault(k, []).append(float("nan"))
    if "t_ms" in cols:                       # console recording: t_ms in ms
        tt = [x / 1000.0 for x in cols["t_ms"]]
    elif max(cols["t"]) > 1000:              # pid_gui session log: t in ms
        tt = [x / 1000.0 for x in cols["t"]]
    else:                                    # pid_gui step test: t in s
        tt = cols["t"]
    cols["t"] = [x - tt[0] for x in tt]
    # keep only the part where the arm is in position mode (flags bit 6),
    # because the reference means nothing while the joints are off
    if "flags" in cols:
        pm = [i for i, f in enumerate(cols["flags"]) if not math.isnan(f) and int(f) & 64]
        if pm:
            a, b = pm[0], pm[-1] + 1
            for k in cols:
                cols[k] = cols[k][a:b]
            t0 = cols["t"][0]
            cols["t"] = [x - t0 for x in cols["t"]]
    return cols


def plot_joint(c, j, outdir):
    t, q, r, u = c["t"], c[f"q{j}"], c[f"r{j}"], c[f"u{j}"]
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8, 5.2), sharex=True,
                                   gridspec_kw={"height_ratios": [3, 2]})
    ax1.plot(t, r, "--", color="#1f4e9c", lw=1.6, label="reference $r$")
    ax1.plot(t, q, color="#d1495b", lw=1.3, label="measured $q$")
    ax1.set_ylabel("angle (deg)")
    ax1.set_title(NAMES[j])
    ax1.grid(alpha=0.3)
    ax1.legend(loc="best", frameon=False)
    ax2.plot(t, u, color="#2e8b57", lw=1.2)
    ax2.axhline(0, color="gray", lw=0.6)
    ax2.set_ylabel("control $u$ (% duty)")
    ax2.set_xlabel("time (s)")
    ax2.grid(alpha=0.3)
    fig.tight_layout()
    os.makedirs(outdir, exist_ok=True)
    out = os.path.join(outdir, f"pid_J{j}.png")
    fig.savefig(out, dpi=200)
    plt.close(fig)
    print("saved", out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--joint", type=int, choices=[1, 2, 3])
    ap.add_argument("--out", default="figures")
    a = ap.parse_args()
    data = load(a.csv)
    for j in ([a.joint] if a.joint else [1, 2, 3]):
        plot_joint(data, j, a.out)
