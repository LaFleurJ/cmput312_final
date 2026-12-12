#!/usr/bin/env python3
"""
Overlay several trajectory logs (from TrajectoryLog) on one workspace plot.

Usage:
    python3 plot_trials.py trajectory_robot1_1.csv trajectory_robot1_2.csv trajectory_robot1_3.csv \
        --title "Robot 1 (box): corner, 3 trials" --out robot1_corner.png

Options:
    --loop N     only plot collection loop N (default 1; use 0 for all loops)
    --zoom       crop the plot to the trajectories instead of showing the whole arena
    --arrows     draw small arrows showing the direction of travel
    --labels     names for the trials in the legend (default: Trial 1, Trial 2, ...)

Each trial gets its own colour. Line style shows the phase (solid = to ball,
dashed = to basket, dotted = back off). Markers: start (circle), grab (X), drop (triangle).
Faint dots are the raw camera poses. It also prints the grab and drop times of each trial.
"""
import argparse
import csv
import math

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

# ---- arena (cm), matching the original plots ----
ARENA = (0, 0, 100, 100)                # x, y, width, height
BASKETS = {"basket 1": (35, 100, 30, 20),
           "basket 2": (35, -20, 30, 20)}

PHASE_STYLE = {"to ball": "-", "to basket": "--", "back off": ":", "search": "-."}
COLOURS = ["tab:blue", "tab:orange", "tab:green", "tab:red", "tab:purple", "tab:brown"]


def number(s):
    return float(s) if s not in ("", None) else None


def read_log(path, loop):
    rows = []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            if loop and int(r["loop"]) != loop:
                continue
            rows.append({
                "t": float(r["t"]), "phase": r["phase"],
                "x": float(r["ekf_x"]), "y": float(r["ekf_y"]), "th": float(r["ekf_theta"]),
                "cx": number(r["cam_x"]), "cy": number(r["cam_y"]),
            })
    return rows


def segments(rows):
    """Split the path into runs of the same driving phase (start/grab/drop are events, not phases)."""
    runs, current, last = [], None, None
    for r in rows:
        if r["phase"] not in PHASE_STYLE:
            last = r
            continue
        if current is None or current[0] != r["phase"]:
            current = (r["phase"], [last] if last else [])
            runs.append(current)
        current[1].append(r)
        last = r
    return runs


def draw_arrows(ax, pts, colour, every_cm=12):
    """A small arrow every `every_cm` of path, pointing the way the robot moved."""
    travelled = 0.0
    for a, b in zip(pts, pts[1:]):
        step = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        travelled += step
        if travelled >= every_cm and step > 0.05:
            travelled = 0.0
            ax.annotate("", xy=(b["x"], b["y"]), xytext=(a["x"], a["y"]),
                        arrowprops=dict(arrowstyle="-|>", color=colour, lw=1, mutation_scale=10))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("files", nargs="+", help="trajectory CSV files, one per trial")
    p.add_argument("--title", default="Estimated trajectories")
    p.add_argument("--out", default="trials.png")
    p.add_argument("--loop", type=int, default=1)
    p.add_argument("--zoom", action="store_true")
    p.add_argument("--arrows", action="store_true")
    p.add_argument("--labels", nargs="+")
    args = p.parse_args()

    labels = args.labels or ["Trial %d" % (i + 1) for i in range(len(args.files))]
    if len(labels) != len(args.files):
        p.error("give one label per file")

    fig, ax = plt.subplots(figsize=(7, 8))

    # arena and baskets
    x0, y0, w, h = ARENA
    ax.add_patch(Rectangle((x0, y0), w, h, fill=False, lw=2, ec="black"))
    for name, (bx, by, bw, bh) in BASKETS.items():
        ax.add_patch(Rectangle((bx, by), bw, bh, fc="0.9", ec="0.5", hatch="//"))
        ax.text(bx + bw / 2, by + bh / 2, name, ha="center", va="center", fontsize=9, clip_on=True)

    all_x, all_y = [], []
    print("%-10s %10s %10s" % ("trial", "grab (s)", "drop (s)"))
    for path, label, colour in zip(args.files, labels, COLOURS * 10):
        rows = read_log(path, args.loop)
        if not rows:
            print("%s: no rows for loop %d" % (path, args.loop))
            continue

        # raw camera poses, faint
        cam = [(r["cx"], r["cy"]) for r in rows if r["cx"] is not None]
        if cam:
            ax.scatter(*zip(*cam), s=4, color=colour, alpha=0.25, lw=0, zorder=2)

        # EKF path, one line per phase
        for phase, pts in segments(rows):
            ax.plot([q["x"] for q in pts], [q["y"] for q in pts], PHASE_STYLE[phase],
                    color=colour, lw=1.8, zorder=3)
            if args.arrows:
                draw_arrows(ax, pts, colour)

        # events
        start = rows[0]
        ax.plot(start["x"], start["y"], "o", ms=10, mfc=colour, mec="black", zorder=5)
        times = {}
        for r in rows:
            if r["phase"] == "grab":
                ax.plot(r["x"], r["y"], "X", ms=12, mfc=colour, mec="black", zorder=5)
                times["grab"] = r["t"]
            elif r["phase"] == "drop":
                ax.plot(r["x"], r["y"], "v", ms=11, mfc=colour, mec="black", zorder=5)
                times["drop"] = r["t"]
        print("%-10s %10s %10s" % (label,
                                   "%.2f" % times["grab"] if "grab" in times else "-",
                                   "%.2f" % times["drop"] if "drop" in times else "-"))

        all_x += [r["x"] for r in rows]
        all_y += [r["y"] for r in rows]

    # axes
    if args.zoom and all_x:
        pad = 8
        xlim = (min(all_x) - pad, max(all_x) + pad)
        ylim = (min(all_y) - pad, max(all_y) + pad)
        ax.set_xlim(*xlim)
        ax.set_ylim(*ylim)
        # size the figure to the zoomed area so it isn't squashed
        ratio = (xlim[1] - xlim[0]) / (ylim[1] - ylim[0])
        fig.set_size_inches(max(4.0, 5.5 * ratio) + 1.8, 5.5)
    else:
        ax.set_xlim(-15, 115)
        ax.set_ylim(-25, 125)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("x (cm)")
    ax.set_ylabel("y (cm)")
    ax.set_title(args.title)

    # legend: trials, phases, markers
    handles = [Line2D([], [], color=c, lw=3, label=l) for l, c in zip(labels, COLOURS * 10)]
    handles += [Line2D([], [], color="black", ls=PHASE_STYLE[ph], label=ph)
                for ph in ("to ball", "to basket", "back off")]
    handles += [Line2D([], [], ls="", marker=m, ms=8, mfc="white", mec="black", label=l)
                for m, l in (("o", "start"), ("X", "grab"), ("v", "drop"))]
    handles += [Line2D([], [], ls="", marker="o", ms=4, color="0.5", alpha=0.5, label="camera")]
    ax.legend(handles=handles, loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=9)

    fig.tight_layout()
    fig.savefig(args.out, dpi=200, bbox_inches="tight")
    print("saved %s" % args.out)


if __name__ == "__main__":
    main()