#!/usr/bin/env python3
"""Turn the simulation CSVs in sim_out/ into slide-ready figures in docs/img/.

    make -C sim sweeps        # produce the CSVs (native, a few seconds)
    python3 sim/plot.py       # -> docs/img/*.png

Reads only CSV files written by `carsim` (summary files and per-run traces);
never runs the simulator itself.
"""
import argparse
import csv
import os
from collections import defaultdict

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---- palette (validated reference palette; fixed slot order) ------------
SERIES = ["#257de0", "#f47230", "#00b894", "#f2a600"]  # blue, orange, aqua, yellow
INK, INK2 = "#191919", "#666666"
GRID, AXIS = "#e7e7e7", "#c2c2c2"
CRITICAL = "#dc3c3d"                                    # status: failure only
BLUE_RAMP = ["#cce3fd", "#9dc8f7", "#6aabf1", "#338ced", "#2370cd", "#1757ac", "#0e3d7e"]

plt.rcParams.update({
    "font.family": "sans-serif",
    "font.size": 11,
    "axes.edgecolor": AXIS,
    "axes.labelcolor": INK2,
    "axes.titlecolor": INK,
    "axes.titlesize": 13,
    "axes.titleweight": "bold",
    "axes.titlelocation": "left",
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.8,
    "xtick.color": INK2,
    "ytick.color": INK2,
    "lines.linewidth": 2,
    "legend.frameon": False,
    "figure.facecolor": "white",
    "savefig.dpi": 200,
    "savefig.bbox": "tight",
})


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def fnum(row, key):
    return float(row[key])


def trace(path):
    rows = read_csv(path)
    return {k: [float(r[k]) for r in rows] for k in rows[0]} if rows else {}


def save(fig, out, name):
    path = os.path.join(out, name)
    fig.savefig(path)
    plt.close(fig)
    print("wrote", os.path.relpath(path, ROOT))


def titled(ax, title, sub=None):
    """Bold left-aligned title, optional grey subtitle underneath it."""
    ax.set_title(title, pad=24 if sub else 8)
    if sub:
        ax.text(0, 1.02, sub, transform=ax.transAxes, color=INK2, fontsize=10, va="bottom")


# ====================================================================== #
# a. Emergency stop                                                      #
# ====================================================================== #

def plot_estop(data, out):
    path = os.path.join(data, "estop_summary.csv")
    if not os.path.exists(path):
        return
    rows = read_csv(path)

    # --- heatmaps: min stopping gap over seeds, speed x braking ---------
    speeds = sorted({fnum(r, "v") for r in rows})
    brakes = sorted({fnum(r, "brake") for r in rows})
    cmap = LinearSegmentedColormap.from_list("blue", BLUE_RAMP)
    panels = [("0.00", "Firmware knows the true braking"),
              ("2.00", "Firmware assumes 2 m/s² whatever the truth")]
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6), sharey=True)
    for ax, (belief, title) in zip(axes, panels):
        gap = defaultdict(lambda: float("inf"))
        hit = defaultdict(bool)
        for r in rows:
            if r["sweep"] != "0" or r["belief"] != belief:
                continue
            k = (fnum(r, "brake"), fnum(r, "v"))
            gap[k] = min(gap[k], fnum(r, "gap_final") * 100)
            hit[k] |= int(r["collisions"]) > 0
        grid = [[gap[(b, v)] for v in speeds] for b in brakes]
        im = ax.imshow(grid, origin="lower", cmap=cmap, vmin=0, vmax=25, aspect="auto")
        for i, b in enumerate(brakes):
            for j, v in enumerate(speeds):
                g = gap[(b, v)]
                bad = hit[(b, v)] or g < 5.0
                txt = "hit" if hit[(b, v)] else f"{g:.0f}"
                ax.text(j, i, txt + (" ✕" if bad else ""), ha="center", va="center",
                        fontsize=8.5, color=CRITICAL if bad else (INK if g < 13 else "white"),
                        fontweight="bold" if bad else "normal")
        ax.set_xticks(range(len(speeds)), [f"{v:.2f}" for v in speeds], rotation=45)
        ax.set_yticks(range(len(brakes)), [f"{b:g}" for b in brakes])
        ax.set_xlabel("speed (m/s)")
        ax.grid(False)
        ax.set_title(title, fontsize=11.5)
    axes[0].set_ylabel("true braking deceleration (m/s²)")
    cb = fig.colorbar(im, ax=axes, fraction=0.025, pad=0.02)
    cb.set_label("closest stop: gap to wall (cm)", color=INK2)
    cb.outline.set_visible(False)
    fig.suptitle("a. Emergency stop: gap left in front of the wall (worst of 10 runs; ✕ = under 5 cm)",
                 x=0.06, ha="left", fontsize=13, fontweight="bold", color=INK)
    save(fig, out, "a_estop_gap_heatmap.png")

    # --- approach profile: speed vs distance to wall, one fast run -------
    want = [("0.00", "firmware knows 1 m/s²", SERIES[0]),
            ("2.00", "firmware assumes 2 m/s²", SERIES[1])]
    fig, ax = plt.subplots(figsize=(8.5, 4.5))
    found = False
    for belief, label, col in want:
        for r in rows:
            if (r["trace"] and r["sweep"] == "0" and r["belief"] == belief
                    and abs(fnum(r, "v") - 0.7) < 1e-3 and abs(fnum(r, "brake") - 1.0) < 1e-3):
                t = trace(r["trace"])
                xs = [g * 100 for g in t["gap_true"] if g < 8]
                ys = t["v_true"][-len(xs):]
                ax.plot(xs, ys, color=col)
                # label beside each curve where it starts to brake (x axis is inverted)
                if belief == "0.00":
                    ax.text(37, 0.42, f"{label}\nstops {xs[-1]:.1f} cm short", ha="right",
                            color=INK, fontsize=10)
                else:
                    ax.text(21, 0.60, f"{label}\nstops {xs[-1]:.1f} cm short ✕", ha="left",
                            color=INK, fontsize=10)
                found = True
                break
    if found:
        ax.axvspan(0, 5, color=CRITICAL, alpha=0.08, lw=0)
        ax.text(2.5, 0.68, "< 5 cm", color=CRITICAL, ha="center", fontsize=10)
        ax.set_xlim(60, 0)
        ax.set_ylim(0, 0.75)
        ax.set_xlabel("true gap between bumper and wall (cm)")
        ax.set_ylabel("true speed (m/s)")
        titled(ax, "a. Braking from 0.7 m/s when the real brakes only manage 1 m/s²",
               "Same car, same wall: the only difference is what the firmware believes about braking")
        save(fig, out, "a_estop_profile.png")
    else:
        plt.close(fig)


# ====================================================================== #
# b. Blind spots                                                         #
# ====================================================================== #

def plot_blind(data, out):
    path = os.path.join(data, "blind_summary.csv")
    if not os.path.exists(path):
        return
    rows = read_csv(path)
    cases = [("post", "40 mm post"), ("leg", "20 mm chair leg"), ("chair", "chair (4 legs)"),
             ("box", "box edge in path"), ("wall", "angled smooth wall"),
             ("near", "post near a front corner")]
    patterns = [("0", "no sweep"), ("2", "sweep ±15°"), ("3", "sweep ±20°"), ("1", "sweep ±30°")]

    for v in ("0.500",):
        fig, ax = plt.subplots(figsize=(10, 5.2))
        h = 0.2
        for pi, (sw, plabel) in enumerate(patterns):
            ys, vals = [], []
            for ci, (case, _) in enumerate(cases):
                sel = [r for r in rows if r["case"] == case and r["sweep"] == sw and r["v"] == v]
                rate = 100 * sum(int(r["collisions"]) > 0 for r in sel) / max(len(sel), 1)
                ys.append(ci + (pi - 1.5) * h)
                vals.append(rate)
            ax.barh(ys, vals, height=h * 0.85, color=SERIES[pi], label=plabel)
            for y, val in zip(ys, vals):
                # zero bars are invisible: mark the recommended pattern's zeros
                if val > 0 or sw == "1":
                    ax.text(val + 1, y, f"{val:.0f}%", va="center", fontsize=9,
                            color=INK if val > 0 else INK2)
        ax.set_yticks(range(len(cases)), [c[1] for c in cases])
        ax.invert_yaxis()
        ax.set_xlim(0, 100)
        ax.set_xlabel("runs that hit the obstacle (%)")
        ax.grid(axis="y", visible=False)
        ax.legend(loc="lower right", ncol=1, fontsize=10)
        titled(ax, f"b. Blind spots at {float(v):.1f} m/s: collision rate by pan-sweep pattern",
               "No bar = no collisions. Every remaining hit is frontal: the bumper stops the car, but only on contact")
        save(fig, out, "b_blind_collisions.png")

    # wall angle detail: detection vs incidence, sweep off vs +/-30
    fig, ax = plt.subplots(figsize=(8.5, 4.3))
    for i, (sw, plabel) in enumerate([("0", "no sweep"), ("1", "sweep ±30°")]):
        angs = sorted({fnum(r, "off") for r in rows if r["case"] == "wall"})
        rate = []
        for a in angs:
            sel = [r for r in rows if r["case"] == "wall" and r["sweep"] == sw and fnum(r, "off") == a]
            rate.append(100 * sum(int(r["collisions"]) == 0 for r in sel) / max(len(sel), 1))
        col = SERIES[0] if sw == "0" else SERIES[3]
        ax.plot(angs, rate, color=col, marker="o", markersize=7)
        ax.text(angs[-1] + 1.5, rate[-1], plabel, color=INK, va="center", fontsize=10)
    ax.axvline(40, color=AXIS, lw=1, ls="--")
    ax.text(39, 45, "smooth-surface echo\nlost beyond 40°\n(model setting)", color=INK2,
            fontsize=9, ha="right")
    ax.set_xlim(-2, 82)
    ax.set_ylim(-5, 105)
    ax.set_xlabel("wall angle away from square-on (°)")
    ax.set_ylabel("runs that stopped safely (%)")
    ax.set_title("b. Angled walls: panning turns a glancing hit back into an echo")
    save(fig, out, "b_blind_wall_angle.png")


# ====================================================================== #
# c. Driving straight                                                    #
# ====================================================================== #

def plot_straight(data, out):
    path = os.path.join(data, "straight_summary.csv")
    if not os.path.exists(path):
        return
    rows = read_csv(path)
    modes = [("0", "no gyro"), ("1", "gyro, no calibration"), ("2", "gyro + calibration")]

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(13, 4.8), gridspec_kw={"width_ratios": [1.5, 1]})
    for i, (g, label) in enumerate(modes):
        for r in rows:
            if (r["trace"] and r["gyro"] == g and abs(fnum(r, "mm") - 0.10) < 1e-3
                    and r["v"] == "0.300"):
                t = trace(r["trace"])
                x0, y0 = t["x"][0], t["y"][0]
                xs = [x - x0 for x in t["x"]]
                ys = [(y - y0) * 100 for y in t["y"]]
                ax.plot(xs, ys, color=SERIES[i])
                ax.text(xs[-1] + 0.05, ys[-1], label, color=INK, va="center", fontsize=10)
                break
    ax.axhline(0, color=AXIS, lw=1)
    ax.axhspan(-10, 10, color=SERIES[2], alpha=0.08, lw=0)
    ax.text(0.05, 12, "±10 cm lane", color=INK2, fontsize=9)
    ax.set_xlim(-0.1, 4.0)
    ax.set_xlabel("distance along the start heading (m)")
    ax.set_ylabel("sideways drift (cm)")
    ax.set_title("Path over a 3 m run, 10 % motor mismatch, 0.3 m/s", fontsize=11.5)

    # worst lateral error per mode and speed (log scale: spans 2 cm .. 2 m)
    speeds = ["0.300", "0.500"]
    w = 0.38
    for si, v in enumerate(speeds):
        vals = []
        for g, _ in modes:
            sel = [fnum(r, "lat_max") * 100 for r in rows if r["gyro"] == g and r["v"] == v]
            vals.append(max(sel) if sel else 0)
        xs = [k + (si - 0.5) * w for k in range(len(modes))]
        bx.bar(xs, vals, width=w * 0.9, color=SERIES[si], label=f"{float(v):.1f} m/s")
        for x, val in zip(xs, vals):
            bx.text(x, val * 1.12, f"{val:.0f}", ha="center", fontsize=9, color=INK)
    bx.set_yscale("log")
    bx.set_ylim(1, 600)
    bx.axhline(10, color=CRITICAL, lw=1, ls="--")
    bx.text(2.45, 11.5, "10 cm", color=CRITICAL, fontsize=9, ha="right")
    bx.set_xticks(range(len(modes)), ["no gyro", "gyro,\nno calib.", "gyro +\ncalib."])
    bx.set_ylabel("worst sideways error (cm, log)")
    bx.grid(axis="x", visible=False)
    bx.legend(loc="upper right", fontsize=10)
    bx.set_title("Worst case over mismatch −10…+10 %, both bias signs", fontsize=11.5)
    fig.suptitle("c. Driving straight: the gyro only helps once its bias is calibrated out",
                 x=0.06, ha="left", fontsize=13, fontweight="bold", color=INK)
    save(fig, out, "c_straight.png")


# ====================================================================== #
# d. Link loss                                                           #
# ====================================================================== #

def plot_linkloss(data, out):
    path = os.path.join(data, "linkloss_summary.csv")
    if not os.path.exists(path):
        return
    rows = read_csv(path)
    brakes = sorted({r["brake"] for r in rows}, key=float)
    fig, ax = plt.subplots(figsize=(8.5, 4.5))
    for i, b in enumerate(brakes):
        speeds = sorted({fnum(r, "v") for r in rows if r["brake"] == b})
        dist = [max(fnum(r, "dist_after_cut") * 100 for r in rows
                    if r["brake"] == b and fnum(r, "v") == v) for v in speeds]
        ax.plot(speeds, dist, color=SERIES[i], marker="o", markersize=7)
        ax.text(speeds[-1] + 0.01, dist[-1], f"braking {float(b):g} m/s²", va="center",
                fontsize=10, color=INK)
    vs = [0.2, 0.7]
    ax.plot(vs, [v * 50 for v in vs], color=AXIS, lw=1.2, ls="--")
    ax.text(0.45, 0.45 * 50 - 4, "speed × 0.5 s timeout", color=INK2, fontsize=9, rotation=21)
    ax.set_xlim(0.18, 0.86)
    ax.set_ylim(0, 65)
    ax.set_xlabel("speed when commands stop (m/s)")
    ax.set_ylabel("distance travelled afterwards (cm)")
    titled(ax, "d. Link loss: how far the car rolls after the last command",
           "500 ms stale-command timeout, then brake; worst of 3 runs")
    save(fig, out, "d_linkloss.png")


# ====================================================================== #
# Phase-1 demo: square + stop at the wall                                #
# ====================================================================== #

def plot_square(data, out):
    path = os.path.join(data, "square.csv")
    if not os.path.exists(path):
        return
    t = trace(path)
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    ax.plot(t["x"], t["y"], color=SERIES[0])
    ax.plot([8, 8], [1.2, 3.8], color=INK, lw=3, solid_capstyle="butt")
    ax.text(7.93, 3.45, "wall", ha="right", color=INK2, fontsize=10)
    ax.plot(t["x"][0], t["y"][0], "o", color=SERIES[0], markersize=8)
    ax.text(t["x"][0] - 0.08, t["y"][0] - 0.18, "start", ha="right", color=INK2, fontsize=10)
    gap = t["gap_true"][-1] * 100
    ax.annotate(f"stops {gap:.0f} cm short", (t["x"][-1] + 0.13, t["y"][-1]),
                xytext=(6.6, 1.5), fontsize=10, color=INK,
                arrowprops=dict(arrowstyle="-", color=AXIS))
    ax.set_aspect("equal")
    ax.set_xlim(4.0, 8.3)
    ax.set_ylim(1.3, 3.6)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    titled(ax, "Simulated car: 1 m square, then straight at the wall",
           "Ground-truth path from the simulator; the firmware only sees gyro, ultrasonic and bumper")
    save(fig, out, "square_demo.png")


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--data", default=os.path.join(ROOT, "sim_out"))
    ap.add_argument("--out", default=os.path.join(ROOT, "docs", "img"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    os.chdir(os.path.join(ROOT, "sim"))     # trace paths are relative to sim/
    plot_square(args.data, args.out)
    plot_estop(args.data, args.out)
    plot_blind(args.data, args.out)
    plot_straight(args.data, args.out)
    plot_linkloss(args.data, args.out)


if __name__ == "__main__":
    main()
