#!/usr/bin/env python3
"""
Records the robot's estimated path during a game, for the evaluation plots.
RUN ON LAPTOP (imported by controller.py). Plot the saved file with plot_trajectory.py.

One row per control step (every localize() call):
    t, loop, phase, ekf_x, ekf_y, ekf_theta, cam_x, cam_y, cam_theta
- loop:  1 for the first ball, 2 for the second, ... (goes up after each delivery)
- phase: "to ball", "to basket", "back off", "search", or an event:
         "start" (game started), "grab" (arm closed), "drop" (arm opened in the basket)
- cam_*: the camera pose used to correct the EKF on that step, empty if there was
         no new picture (the EKF only predicted from the encoders)
"""
import csv
import os
import time

FIELDS = ["t", "loop", "phase", "ekf_x", "ekf_y", "ekf_theta", "cam_x", "cam_y", "cam_theta"]
LOG_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs")


class TrajectoryLog:
    def __init__(self):
        self.rows = []
        self.loop = 1
        self.t0 = time.time()

    def start(self, pose):
        """The game has started: time 0, and the start pose."""
        self.t0 = time.time()
        self.record("start", pose)

    def record(self, phase, ekf_pose, cam_pose=None):
        """One row. ekf_pose and cam_pose are (x, y, theta) in cm and rad."""
        if ekf_pose is None:
            return
        cam = cam_pose if cam_pose is not None else ("", "", "")
        self.rows.append([round(time.time() - self.t0, 3), self.loop, phase]
                         + [round(v, 3) for v in ekf_pose]
                         + [v if v == "" else round(v, 3) for v in cam])

    def next_loop(self):
        """A ball was delivered: what follows belongs to the next ball."""
        self.loop += 1

    def save(self, robot_id):
        """Write the CSV into logs/ next to this file. Returns its path, or None if empty."""
        if not self.rows:
            return None
        os.makedirs(LOG_DIR, exist_ok=True)
        path = os.path.join(LOG_DIR, "trajectory_robot%d_%s.csv"
                            % (robot_id, time.strftime("%Y%m%d_%H%M%S")))
        with open(path, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(FIELDS)
            writer.writerows(self.rows)
        return path
