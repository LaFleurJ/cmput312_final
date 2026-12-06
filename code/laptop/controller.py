#!/usr/bin/env python3
"""
Drive one robot to the nearest ball (PBVS), close the arm when the sonar sees it,
then carry it to the robot's basket and let it go.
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
import requests

from config import *
from vision import Vision
from server import Server
from localization import PoseEKF, wrap
from avoidance import Avoidance, check_config, GIVE_WAY

# ---- steering, to tune ----
K1 = 2.0                # turn gain (1/s)
K2 = 0.8                # drive gain (1/s)
V_MAX = 9.6             # cm/s
V_BACK = 5.0            # cm/s, when backing off from a ball that is too close
W_MAX = 0.8             # rad/s

# ---- when are we done? ----
STOP_TOL_CM = 0.5       # distance must be within this of stop_cm
ALIGN_DEG = 4           # and the arm must point at the ball within this
ALIGN_STEPS = 3         # for this many loops in a row

# ---- loop ----
STEP_S = 0.1            # about 10 commands per second (must stay below WATCHDOG_S)
MAX_STEPS = 400         # give up after this many loops
MAX_BLIND_STEPS = 20    # stop after this many loops without seeing the marker
TRACK_RADIUS_CM = 10    # a ball this close to the target is the same ball

# ---- capture: the sonar decides when to close the arm ----
GRAB_ALIGN_DEG = 10     # only close if the camera agrees the ball is straight ahead
NEAR_CM = 10            # and the ball is at most this much farther than stop_cm (not a wall)

# ---- delivery to the basket ----
BASKET_TOL_CM = 2.0     # the basket is 30 x 20 cm, so arriving can be looser than at a ball
BASKET_ALIGN_DEG = 10
BACK_OFF_CM = 20        # back away after letting go, so the ball stays in the basket

# ---- collision avoidance (avoidance.py does the checking) ----
WALL_GIVE_UP_STEPS = 20 # a wall stops us this many loops in a row on the way to a ball: skip that ball
SKIP_BALL_S = 10        # ... for this long
BACK_OFF_STUCK_STEPS = 10  # backing off stops early if blocked this many loops in a row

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
        self.robot_id = robot_id # for which one to start the timer 
        self.avoid = Avoidance(robot_id, vision)
        self.guard = None                   # what the collision filter did on the last step
        self.skipped = []                   # [(x, y, until_time)]: balls the walls keep us from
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
    def start_ekf(self):
        pose = self.settled_pose()
        reply = self.server.sendStatus()
        self.ekf = PoseEKF(self.turn_sign)
        self.ekf.predict(reply["encL"], reply["encR"])
        self.ekf.update(pose)

    # ---------------- drive ----------------
    def pick_ball(self):
        now = time.time()
        self.skipped = [s for s in self.skipped if s[2] > now]
        balls = [b for b in self.vision.balls()
                 if all(dist(b, s) >= TRACK_RADIUS_CM for s in self.skipped)]
        pose = self.ekf.pose()
        return min(balls, key=lambda b: dist(b, pose)) if balls else None

    def track_ball(self, target):
        """Follow the same ball; keep its last position if the robot hides it"""
        near = [b for b in self.vision.balls() if dist(b, target) < TRACK_RADIUS_CM]
        return min(near, key=lambda b: dist(b, target)) if near else target

    def drive_to_ball(self):
        """
        PBVS loop. The camera drives the robot to the ball; the sonar says when it
        is in the arm. True (wheels stopped) when the sonar sees the ball in range.
        """
        target = self.pick_ball()
        if target is None:
            print("no ball visible")
            return False
        stop_cm = self.cfg["stop_cm"]
        arm_range = self.cfg["arm_range_cm"]
        aligned = 0
        wall_blocked = 0
        self.guard = None
        reply = self.server.sendStatus()

        for step in range(MAX_STEPS):
            if not self.game_running():
                self.server.sendStop()
                return False
            if not self.vision.fresh():
                raise RuntimeError("Camera feed lost")
            pose = self.localize(reply)
            if self.blind > MAX_BLIND_STEPS:
                raise RuntimeError("marker %d hidden for too long" % self.marker_id)
            target = self.track_ball(target)
            self.vision.target = target

            d, delta = get_error(pose, target)

            # # sonar: something is in the arm, and the camera agrees it is this ball
            if self.robot_id == 1 and (reply["sonar"] <= arm_range and d < stop_cm + NEAR_CM
                    and abs(math.degrees(delta)) < GRAB_ALIGN_DEG):
                self.server.sendStop()
                print("ball in the arm: sonar %.1f cm, d = %.1f cm, delta = %.1f deg"
                      % (reply["sonar"], d, math.degrees(delta)))
                return True

            # camera says we're there
            done = abs(d - stop_cm) < STOP_TOL_CM and abs(math.degrees(delta)) < ALIGN_DEG
            aligned = aligned + 1 if done else 0
            if aligned >= ALIGN_STEPS:
                print("camera: at the ball, d = %.1f cm, delta = %.1f deg" % (d, math.degrees(delta)))
                return True

            # the body would have to go into a wall to reach this ball: try another one
            blocked = self.guard is not None and self.guard.wall and self.guard.role != GIVE_WAY
            wall_blocked = wall_blocked + 1 if blocked else 0
            if wall_blocked >= WALL_GIVE_UP_STEPS:
                self.server.sendStop()
                self.skipped.append((target[0], target[1], time.time() + SKIP_BALL_S))
                print("wall in the way of the ball at (%.0f, %.0f), skipping it for %d s"
                      % (target[0], target[1], SKIP_BALL_S))
                return False

            reply = self.servo_step(pose, target, stop_cm, step)
        print("gave up")
        return False

    def servo_step(self, pose, goal, stop_cm, step):
        """One PBVS step toward goal: steer, send the wheel speeds, return the brick's reply."""
        d, delta = get_error(pose, goal)
        v, w = steer(d, delta, stop_cm)
        v, w, self.guard = self.avoid.filter(pose, v, w)     # collision avoidance
        left, right = wheel_speeds(v, w, self.turn_sign)
        if step % 5 == 0:
            note = ""
            if self.guard.wall:
                note += "  [wall]"
            if self.guard.robot:
                note += "  [robot: %s, gap %.1f cm]" % (self.guard.role, self.guard.gap)
            print("d %5.1f cm  delta %+6.1f deg  ->  v %+5.1f cm/s  w %+5.2f rad/s  ->  SPEED,%d,%d%s"
                  % (d, math.degrees(delta), v, w, left, right, note))
        reply = self.server.sendSpeeds(left, right)
        time.sleep(STEP_S)
        return reply

    def drive_to_point(self, goal, stop_cm, name):
        """
        PBVS to a fixed point (no ball tracking, no sonar). True when stop_cm away and
        facing it, or facing it with a wall stopping the body (as close as the walls allow).
        """
        self.vision.target = goal
        aligned = 0
        self.guard = None
        reply = self.server.sendStatus()
        for step in range(MAX_STEPS):
            if not self.game_running():
                self.server.sendStop()
                return False
            if not self.vision.fresh():
                raise RuntimeError("Camera feed lost")
            pose = self.localize(reply)
            if self.blind > MAX_BLIND_STEPS:
                raise RuntimeError("marker %d hidden for too long" % self.marker_id)

            d, delta = get_error(pose, goal)
            facing = abs(math.degrees(delta)) < BASKET_ALIGN_DEG
            at_wall = (self.guard is not None and self.guard.wall
                       and self.guard.role != GIVE_WAY and d > stop_cm)
            done = facing and (abs(d - stop_cm) < BASKET_TOL_CM or at_wall)
            aligned = aligned + 1 if done else 0
            if aligned >= ALIGN_STEPS:
                self.server.sendStop()
                print("at the %s: d = %.1f cm, delta = %.1f deg" % (name, d, math.degrees(delta)))
                return True

            reply = self.servo_step(pose, goal, stop_cm, step)
        self.server.sendStop()
        print("gave up on the %s" % name)
        return False

    def capture(self):
        """The sonar saw the ball in the arm: close it."""
        reply = self.server.sendGrab()
        if reply["status"] != "DONE":
            print("arm did not close: %s" % reply["status"])
            return False
        print("ball captured")
        return True

    def deliver(self):
        """Carry the ball to this robot's basket, let it go, and back away."""
        if not self.drive_to_point(self.cfg["basket"], self.cfg["drop_cm"], "basket"):
            return False
        if not self.game_running():
            return False
        self.server.sendRelease()
        if not self.game_running():
            return False
        self.vision.target = None
        self.back_off(BACK_OFF_CM)
        print("ball delivered")
        return True

    def back_off(self, distance_cm):
        """Reverse distance_cm, checking walls and the other robot on the way."""
        reply = self.server.sendStatus()
        start, stuck = None, 0
        for step in range(MAX_STEPS):
            if not self.game_running():
                break
            pose = self.localize(reply)
            if self.blind > MAX_BLIND_STEPS:
                raise RuntimeError("marker %d hidden for too long" % self.marker_id)
            if start is None:
                start = pose
            if dist(pose, start) >= distance_cm:
                break
            v, w, self.guard = self.avoid.filter(pose, -V_BACK, 0.0)
            stuck = stuck + 1 if (v == 0 and w == 0) else 0
            if stuck >= BACK_OFF_STUCK_STEPS:
                print("can't back off any farther (%s)" % ("wall" if self.guard.wall else "robot"))
                break
            left, right = wheel_speeds(v, w, self.turn_sign)
            reply = self.server.sendSpeeds(left, right)
            time.sleep(STEP_S)
        self.server.sendStop()

    def idle_step(self):
        """
        One loop of standing still. Still runs the collision filter, so a robot
        that has to give way backs off even while it isn't going anywhere.
        """
        reply = self.server.sendStatus()
        pose = self.localize(reply)
        v, w, self.guard = self.avoid.filter(pose, 0.0, 0.0)
        if v == 0 and w == 0:
            self.server.sendStop()
        else:
            left, right = wheel_speeds(v, w, self.turn_sign)
            self.server.sendSpeeds(left, right)
        time.sleep(STEP_S)

    def run(self):
        """Control thread."""
        try:
            self.start_ekf()
            self.server.sendStop()

            # wait for timer on lab cmput start
            if not self.wait_for_start():
                return
            while self.game_running():
                #check for balls
                if not self.vision.balls():
                    if not self.search_for_balls():#go to home to maybe uncover ballsbefore just ending
                        break
                    continue 

                if self.drive_to_ball():
                    self.server.sendStop()
                    if not self.game_running():#timer done
                        break

                    if self.capture() and self.game_running():#close arm ,timer check
                        if not self.deliver():
                            break
                else:
                    self.idle_step()
            print("game finished")
        except (RuntimeError, OSError, requests.RequestException) as e:
            print("Stopped: %s" % e)
        finally:
            try:
                self.server.sendStop()
            except (RuntimeError, OSError):
                pass

    # ---------------- game ----------------
    def get_timer(self):
        """Get the shared game timer from the lab computer.."""
        response = requests.get(TIMER_URL, timeout=1)
        response.raise_for_status()
        return response.json()

    def wait_for_start(self):
        """Wait until the global game timer starts."""
        print("Robot ready, waiting for game start...")
        response = requests.post(RESET_URL, timeout=3)
        response.raise_for_status()
        if self.robot_id == 1: # one computer start the timer
            input("Press ENTER when both robots are ready: ")
            if self.quit.is_set():
                return False
            response = requests.post(START_URL, timeout=3)
            response.raise_for_status()
        while not self.quit.is_set():
            timer = self.get_timer()

            if timer["running"]:
                print("Game started!")
                return True
            if timer["finished"]:
                return False
            time.sleep(0.1)
        return False

    def game_running(self):
        """Check whether the robot should continue playing."""
        if self.quit.is_set():
            return False
        timer = self.get_timer()
        return timer["running"]
    
    def search_for_balls(self):
        """
        If no balls are visible, return home to uncover
        potentially hidden balls instead of stopping the game at no detect
        """
        self.server.sendStop()
        self.vision.target = None

        # wait  in case a ball is temporarily hidden
        for _ in range(10):
            if not self.game_running():
                return False

            if self.vision.balls():
                return True

            self.idle_step()

        # make sure the camera is still working..
        if not self.vision.fresh(): 
            raise RuntimeError( "Camera feed lost")

        # return home to uncover hidden balls
        print("No balls visible, returning home")
        home = self.cfg["home"][: 2] 
  
        if not self.drive_to_point(home, 5, "home"):
            return False
        self.vision.target = None

        # wait at home for a couple secs
        for _ in range(20):
            if not self.game_running():
                return False
            if not self.vision.fresh():
                raise RuntimeError("Camera feed lost ")
            if self.vision.balls():
                return True   
            self.idle_step()
        print("No balls found after returning home, ending game")
        return False


def wait_for_markers(vision, marker_id):
    last_print = 0
    while not (vision.ready() and vision.robot_pose(marker_id) and vision.balls()):
        if time.time() - last_print > 2:
            last_print = time.time()
            print("waiting for: corners %s, robot %s, ball %s"
                  % (vision.ready(), vision.robot_pose(marker_id) is not None, bool(vision.balls())))
        vision.wait(0.1)


def connect(vision, port):
    """wait for the brick on another thread so the window keeps updating."""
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
    check_config()      # collision avoidance needs the measurements in config.py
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
