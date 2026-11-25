#!/usr/bin/env python3
"""
Drive one robot to the nearest ball, with its arm pointing at it (PBVS).
RUN ON LAPTOP:   python3 controller.py <robot_id>
then ON BRICK:   python3 client.py <robot_id>

Used Resources/Collaborators:
- our PBVS slide: d, delta, w = k1*delta, v = k2*d*cos(delta), wheel speeds
- CMPUT 312 Lab 3 lab3_problem2.py (threads, connect, main)
"""
import math
import sys
import threading
import time

from config import *
from vision import Vision
from server import Server
from localization import PoseEKF, wrap

# ---- steering, to tune ----
K1 = 2.0                # turn gain (1/s)
K2 = 0.8                # drive gain (1/s)
V_MAX = 9.6             # cm/s
V_BACK = 5.0            # cm/s, when backing off from a ball that is too close
W_MAX = 0.8             # rad/s

# ---- when are we done? ----
STOP_TOL_CM = 1.5       # distance must be within this of stop_cm
ALIGN_DEG = 4           # and the arm must point at the ball within this
ALIGN_STEPS = 3         # for this many loops in a row

# ---- loop ----
STEP_S = 0.1            # about 10 commands per second (must stay below WATCHDOG_S)
MAX_STEPS = 400         # give up after this many loops
MAX_BLIND_STEPS = 20    # stop after this many loops without seeing the marker
TRACK_RADIUS_CM = 10    # a ball this close to the target is the same ball

# ---- test moves at the start ----
SETTLE_S = 0.5
NEW_FRAMES = 3
TEST_TURN_DEG = 30
TEST_DRIVE_CM = 10


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def get_error(pose, target):
    """Slide: d = how far to the ball, delta = how much to turn."""
    x, y, theta = pose
    dx, dy = target[0] - x, target[1] - y
    return math.hypot(dx, dy), wrap(math.atan2(dy, dx) - theta)


def steer(d, delta, stop_cm):
    """Slide: w = k1*delta, v = k2*d*cos(delta), with d measured to the stopping point."""
    w = max(-W_MAX, min(W_MAX, K1 * delta))
    gap = d - stop_cm
    if gap > 0:
        v = min(V_MAX, max(0.0, K2 * gap * math.cos(delta)))    # facing away: only rotate
    elif abs(delta) < math.radians(45):
        v = max(-V_BACK, K2 * gap)                              # too close: back off
    else:
        v = 0.0                                                 # too close, not facing it: rotate
    return v, w


def wheel_speeds(v, w, turn_sign):
    """Slide: vl = v - w*L/2, vr = v + w*L/2, then cm/s -> motor deg/s."""
    w = turn_sign * w
    vl = v - w * WHEEL_BASE / 2.0
    vr = v + w * WHEEL_BASE / 2.0
    return vl / WHEEL_CIRCUMFERENCE * FULL_DEGREE, vr / WHEEL_CIRCUMFERENCE * FULL_DEGREE


class Controller:
    def __init__(self, robot_id, vision, server):
        self.cfg = ROBOTS[robot_id]
        self.marker_id = self.cfg["marker_id"]
        self.vision = vision
        self.server = server
        self.turn_sign = 1
        self.heading_offset = 0.0
        self.ekf = None
        self.last_frame = -1
        self.blind = 0                      # loops since the marker was last seen
        self.quit = threading.Event()       # set by main() when q is pressed

    # ---------------- where am I ----------------
    def camera_pose(self):
        """Camera pose with the marker's mounting angle corrected, or None."""
        pose = self.vision.robot_pose(self.marker_id)
        if pose is None:
            return None
        return pose[0], pose[1], wrap(pose[2] + self.heading_offset)

    def settled_pose(self):
        """Camera pose after the robot has stopped (Lab 3: SETTLE_TIME + NEW_FRAMES)."""
        time.sleep(SETTLE_S)
        self.vision.wait_for_new_frames(NEW_FRAMES)
        pose = self.camera_pose()
        if pose is None:
            raise RuntimeError("marker %d not visible" % self.marker_id)
        return pose

    def localize(self, reply):
        """EKF: encoders predict, a new camera picture corrects."""
        self.ekf.predict(reply["encL"], reply["encR"])
        frame = self.vision.frame_count
        pose = self.camera_pose()
        if pose is not None and frame != self.last_frame:
            self.ekf.update(pose)
            self.blind = 0
        else:
            self.blind += 1
        self.last_frame = frame
        return self.ekf.pose()

    # ---------------- start ----------------
    def check_directions(self):
        """Lab 3 estimate_initial_jacobian: small test moves to learn the signs."""
        before = self.settled_pose()
        self.server.sendMove(TEST_TURN_DEG, 0)
        after = self.settled_pose()
        self.server.sendMove(-TEST_TURN_DEG, 0)
        turned = math.degrees(wrap(after[2] - before[2]))
        if abs(turned) < TEST_TURN_DEG / 3.0:
            raise RuntimeError("asked for %d deg, camera saw %.0f" % (TEST_TURN_DEG, turned))
        self.turn_sign = 1 if turned > 0 else -1

        before = self.settled_pose()
        self.server.sendMove(0, TEST_DRIVE_CM)
        after = self.settled_pose()
        self.server.sendMove(0, -TEST_DRIVE_CM)
        if dist(before, after) < TEST_DRIVE_CM / 2.0:
            raise RuntimeError("asked for %d cm, camera saw %.1f" % (TEST_DRIVE_CM, dist(before, after)))
        went = math.atan2(after[1] - before[1], after[0] - before[0])
        offset = wrap(went - before[2])
        if abs(math.degrees(offset)) > 10:
            self.heading_offset = offset
        print("turn_sign %+d, marker mounted %.0f deg off" % (self.turn_sign, math.degrees(offset)))

    def start_ekf(self):
        pose = self.settled_pose()
        reply = self.server.sendStatus()
        self.ekf = PoseEKF(self.turn_sign)
        self.ekf.predict(reply["encL"], reply["encR"])
        self.ekf.update(pose)

    # ---------------- drive ----------------
    def pick_ball(self):
        balls = self.vision.balls()
        pose = self.ekf.pose()
        return min(balls, key=lambda b: dist(b, pose)) if balls else None

    def track_ball(self, target):
        """Follow the same ball; keep its last position if the robot hides it (Lab 3)."""
        near = [b for b in self.vision.balls() if dist(b, target) < TRACK_RADIUS_CM]
        return min(near, key=lambda b: dist(b, target)) if near else target

    def drive_to_ball(self):
        """PBVS loop. True when the ball is stop_cm away and the arm points at it."""
        target = self.pick_ball()
        if target is None:
            print("no ball visible")
            return False
        stop_cm = self.cfg["stop_cm"]
        aligned = 0
        reply = self.server.sendStatus()

        for step in range(MAX_STEPS):
            if self.quit.is_set():
                return False
            pose = self.localize(reply)
            if self.blind > MAX_BLIND_STEPS:
                raise RuntimeError("marker %d hidden for too long" % self.marker_id)
            target = self.track_ball(target)
            self.vision.target = target

            d, delta = get_error(pose, target)
            done = abs(d - stop_cm) < STOP_TOL_CM and abs(math.degrees(delta)) < ALIGN_DEG
            aligned = aligned + 1 if done else 0
            if aligned >= ALIGN_STEPS:
                print("at the ball: d = %.1f cm, delta = %.1f deg" % (d, math.degrees(delta)))
                return True

            v, w = steer(d, delta, stop_cm)
            left, right = wheel_speeds(v, w, self.turn_sign)
            if step % 5 == 0:
                print("d %5.1f cm  delta %+6.1f deg  ->  v %+5.1f cm/s  w %+5.2f rad/s  ->  SPEED,%d,%d"
                      % (d, math.degrees(delta), v, w, left, right))
            reply = self.server.sendSpeeds(left, right)
            time.sleep(STEP_S)
        print("gave up")
        return False

    def run(self):
        """Control thread."""
        try:
            self.check_directions()
            self.start_ekf()
            self.drive_to_ball()
        except (RuntimeError, OSError) as e:
            print("Stopped: %s" % e)
        finally:
            try:
                self.server.sendStop()
            except (RuntimeError, OSError):
                pass


def wait_for_markers(vision, marker_id):
    last_print = 0
    while not (vision.ready() and vision.robot_pose(marker_id) and vision.balls()):
        if time.time() - last_print > 2:
            last_print = time.time()
            print("waiting for: corners %s, robot %s, ball %s"
                  % (vision.ready(), vision.robot_pose(marker_id) is not None, bool(vision.balls())))
        vision.wait(0.1)


def connect(vision, port):
    """Lab 3: wait for the brick on another thread so the window keeps updating."""
    result = []
    waiting = threading.Thread(target=lambda: result.append(Server(HOST, port)), daemon=True)
    waiting.start()
    while waiting.is_alive():
        vision.wait(0.03)
    if not result:
        raise RuntimeError("could not set up the server")
    return result[0]


def main():
    robot_id = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    vision = Vision()
    wait_for_markers(vision, ROBOTS[robot_id]["marker_id"])
    server = connect(vision, ROBOTS[robot_id]["port"])
    controller = Controller(robot_id, vision, server)
    control = threading.Thread(target=controller.run, daemon=True)
    control.start()
    try:
        while control.is_alive():
            if vision.show() == ord("q"):
                controller.quit.set()
            time.sleep(0.03)
    finally:
        controller.quit.set()
        control.join(5)
        server.sendTermination()


if __name__ == "__main__":
    main()
