#!/usr/bin/env python3
"""
Plot the path recorded by controller.py: one colour per ball (loop).
RUN ON LAPTOP:   python3 plot_trajectory.py                  (newest log in logs/)
                 python3 plot_trajectory.py logs/trajectory_robot1_20261209_141500.csv

Figure 1: the field from above. Line = EKF pose, dots = camera poses.
          solid = driving to the ball, dashed = carrying it to the basket,
          dotted = backing off.  o = start, X = arm closed, v = ball dropped.
Figure 2: x, y and theta against time, EKF vs camera, each loop shaded.
Both are saved as PNG next to the CSV.
"""
import csv
import glob
import math
import os
import sys

import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Rectangle

from config import ROBOTS, WORKSPACE_WIDTH, WORKSPACE_HEIGHT
from trajectory import LOG_DIR

BASKET_LONG_CM = 30         # along the wall
BASKET_DEEP_CM = 20
STYLE = {"to ball": "-", "to basket": "--", "back off": ":", "search": "-."}
EVENTS = {"start": "o", "grab": "X", "drop": "v"}
ARROW_EVERY = 15            # draw the heading every this many steps (about 1.5 s)


def load(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            r["t"] = float(r["t"])
            r["loop"] = int(r["loop"])
            for k in ("ekf_x", "ekf_y", "ekf_theta"):
                r[k] = float(r[k])
            for k in ("cam_x", "cam_y", "cam_theta"):
                r[k] = float(r[k]) if r[k] else None
            rows.append(r)
    return rows


def unwrap(angles):
    """Remove the jumps at +-180 deg (the EKF keeps theta in [-pi, pi)) so the plot is smooth."""
    out = list(angles[:1])
    for a in angles[1:]:
        step = (a - out[-1] + math.pi) % (2 * math.pi) - math.pi
        out.append(out[-1] + step)
    return out


def runs(steps):
    """Split the steps into pieces of the same phase. Each piece starts at the last
    point of the one before, so the line has no gaps."""
    pieces = []
    for r in steps:
        if pieces and pieces[-1][0] == r["phase"]:
            pieces[-1][1].append(r)
        else:
            start = [pieces[-1][1][-1]] if pieces else []
            pieces.append((r["phase"], start + [r]))
    return pieces


def draw_field(ax):
    ax.add_patch(Rectangle((0, 0), WORKSPACE_WIDTH, WORKSPACE_HEIGHT,
                           fill=False, lw=2, ec="black"))
    for rid, cfg in ROBOTS.items():
        bx, by = cfg["basket"]
        ax.add_patch(Rectangle((bx - BASKET_LONG_CM / 2, by - BASKET_DEEP_CM / 2),
                               BASKET_LONG_CM, BASKET_DEEP_CM,
                               fc="0.9", ec="0.5", hatch="//"))
        ax.text(bx, by, "basket %d" % rid, ha="center", va="center", fontsize=8)


def plot_field(rows, title):
    fig, ax = plt.subplots(figsize=(7, 8))
    draw_field(ax)
    loops = sorted(set(r["loop"] for r in rows))
    colours = plt.cm.tab10.colors

    for n in loops:
        c = colours[(n - 1) % len(colours)]
        mine = [r for r in rows if r["loop"] == n]
        steps = [r for r in mine if r["phase"] not in EVENTS]

        # EKF path, line style by phase
        for phase, piece in runs(steps):
            ax.plot([r["ekf_x"] for r in piece], [r["ekf_y"] for r in piece],
                    STYLE.get(phase, "-"), color=c, lw=1.8)

        # camera measurements
        cam = [r for r in steps if r["cam_x"] is not None]
        ax.scatter([r["cam_x"] for r in cam], [r["cam_y"] for r in cam],
                   s=6, color=c, alpha=0.35, lw=0)

        # heading arrows
        arrows = steps[::ARROW_EVERY]
        ax.quiver([r["ekf_x"] for r in arrows], [r["ekf_y"] for r in arrows],
                  [math.cos(r["ekf_theta"]) for r in arrows],
                  [math.sin(r["ekf_theta"]) for r in arrows],
                  color=c, scale=25, width=0.004)

        # start / grab / drop
        for r in mine:
            if r["phase"] in EVENTS:
                ax.plot(r["ekf_x"], r["ekf_y"], EVENTS[r["phase"]], color=c,
                        ms=10, mec="black")

    legend = [Line2D([], [], color=colours[(n - 1) % len(colours)], lw=3,
                     label="ball %d" % n) for n in loops]
    legend += [Line2D([], [], color="black", ls=STYLE[p], label=p)
               for p in ("to ball", "to basket", "back off")]
    legend += [Line2D([], [], color="black", ls="", marker=m, label=e)
               for e, m in EVENTS.items()]
    legend += [Line2D([], [], color="black", ls="", marker=".", alpha=0.4,
                      label="camera")]
    ax.legend(handles=legend, loc="upper left", bbox_to_anchor=(1.01, 1), fontsize=8)

    ax.set_xlim(-15, WORKSPACE_WIDTH + 15)
    ax.set_ylim(-25, WORKSPACE_HEIGHT + 25)
    ax.set_aspect("equal")
    ax.set_xlabel("x (cm)")
    ax.set_ylabel("y (cm)")
    ax.set_title(title)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    return fig


def plot_time(rows, title):
    fig, axes = plt.subplots(3, 1, figsize=(9, 7), sharex=True)
    steps = [r for r in rows if r["phase"] not in EVENTS]
    colours = plt.cm.tab10.colors
    for n in sorted(set(r["loop"] for r in steps)):
        t = [r["t"] for r in steps if r["loop"] == n]
        for ax in axes:
            ax.axvspan(min(t), max(t), color=colours[(n - 1) % len(colours)], alpha=0.12)

    cam = [r for r in steps if r["cam_x"] is not None]
    t_ekf = [r["t"] for r in steps]
    t_cam = [r["t"] for r in cam]
    ekf = {"x": [r["ekf_x"] for r in steps], "y": [r["ekf_y"] for r in steps],
           "theta": [math.degrees(a) for a in unwrap([r["ekf_theta"] for r in steps])]}
    meas = {"x": [r["cam_x"] for r in cam], "y": [r["cam_y"] for r in cam],
            "theta": [math.degrees(a) for a in unwrap([r["cam_theta"] for r in cam])]}
    for ax, key, label in zip(axes, ("x", "y", "theta"), ("x (cm)", "y (cm)", "theta (deg)")):
        ax.plot(t_ekf, ekf[key], color="black", lw=1.2, label="EKF")
        ax.plot(t_cam, meas[key], ".", color="tab:red", ms=3, label="camera")
        ax.set_ylabel(label)
        ax.grid(alpha=0.3)
    axes[0].legend(loc="upper right", fontsize=8)
    axes[0].set_title(title)
    axes[-1].set_xlabel("time since start (s)")
    fig.tight_layout()
    return fig


def summary(rows):
    """Per loop: time, path length, and how far the EKF was from the camera."""
    print("ball   time (s)   path (cm)   EKF-camera mean / max (cm)")
    for n in sorted(set(r["loop"] for r in rows)):
        steps = [r for r in rows if r["loop"] == n and r["phase"] not in EVENTS]
        if len(steps) < 2:
            continue
        length = sum(math.hypot(b["ekf_x"] - a["ekf_x"], b["ekf_y"] - a["ekf_y"])
                     for a, b in zip(steps, steps[1:]))
        gaps = [math.hypot(r["ekf_x"] - r["cam_x"], r["ekf_y"] - r["cam_y"])
                for r in steps if r["cam_x"] is not None]
        delivered = any(r["phase"] == "drop" for r in rows if r["loop"] == n)
        print("%3d%s  %8.1f   %9.1f   %6.2f / %5.2f"
              % (n, " " if delivered else "*", steps[-1]["t"] - steps[0]["t"], length,
                 sum(gaps) / len(gaps) if gaps else float("nan"),
                 max(gaps) if gaps else float("nan")))
    print("* = not delivered (game ended or gave up)")


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        logs = sorted(glob.glob(os.path.join(LOG_DIR, "trajectory_robot*.csv")))
        if not logs:
            sys.exit("no logs in %s" % LOG_DIR)
        path = logs[-1]
    rows = load(path)
    name = os.path.basename(path)
    robot = int(name.split("robot")[1].split("_")[0]) if "robot" in name else 1
    title = "Robot %d (%s): estimated trajectory" % (robot, ROBOTS[robot]["name"])
    print(path)
    summary(rows)

    base = os.path.splitext(path)[0]
    plot_field(rows, title).savefig(base + "_field.png", dpi=200)
    plot_time(rows, title).savefig(base + "_time.png", dpi=200)
    print("saved %s_field.png and %s_time.png" % (base, base))
    plt.show()


if __name__ == "__main__":
    main()
