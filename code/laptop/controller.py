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
from avoidance import Avoidance, check_config, FREE, APART, PAUSE, X_MIN, X_MAX, Y_MIN, Y_MAX
from trajectory import TrajectoryLog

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
MAX_BLIND_STEPS = 100    # stop after this many loops without seeing the marker
TRACK_RADIUS_CM = 10    # a ball this close to the target is the same ball

# ---- capture: the sonar decides when to close the arm ----
GRAB_ALIGN_DEG = 10     # only close if the camera agrees the ball is straight ahead
NEAR_CM = 10            # and the ball is at most this much farther than stop_cm (not a wall)
LOST_STEPS = 10         # a ball the camera hasn't seen for this many loops (~1 s) while it is
                        # still far away is gone (rolled off, hidden, in the other robot's arm)
CLAIM_DEG = 30          # a ball within this angle of the other robot's heading, and inside its
                        # grab zone (its stop_cm + NEAR_CM), is the other robot's: don't chase it

# ---- delivery to the basket ----
BASKET_TOL_CM = 2.0     # the basket is 30 x 20 cm, so arriving can be looser than at a ball
BASKET_ALIGN_DEG = 10
BACK_OFF_CM = 20        # back away after letting go, so the ball stays in the basket

# ---- collision avoidance (avoidance.py does the checking) ----
WALL_GIVE_UP_STEPS = 20 # a wall stops us this many loops in a row on the way to a ball: skip that ball
SKIP_BALL_S = 10        # ... for this long
BACK_OFF_STUCK_STEPS = 10  # backing off stops early if blocked this many loops in a row

# ---- lining up for balls against a wall or in a corner ----
NEAR_WALL_CM = 8        # ball centre this close to a wall's inside face = "against the wall"
CORNER_CM = 10           # ball centre this close to TWO walls = a corner ball (diagonal approach)
LINEUP_EXTRA_CM = 15    # line-up point: stop_cm + this from the ball, straight out from the wall
LINEUP_TOL_CM = 3       # close enough to the line-up point
LINEUP_SKIP_DEG = 15    # already on the square approach line and facing along it (within
                        # this many degrees): skip lining up
LINEUP_TIMEOUT_S = 30   # give up lining up after this many seconds (stuck, or the other robot
                        # in the way): the ball is then skipped for SKIP_BALL_S, try another
BACK_OUT_CM = 15        # after grabbing a ball against a wall or in a corner, reverse this far
                        # straight back out before heading for the basket (room to turn)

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


def approach_direction(ball):
    """
    Which way to drive into a ball near a wall, as a unit vector pointing into
    the wall: None if the ball isn't near a wall (approach it normally).
      - within CORNER_CM of two walls: a corner ball, along the corner's diagonal
      - otherwise within NEAR_WALL_CM of a wall: square to that wall (the nearer
        one if it is near two walls)
    """
    x, y = ball
    dx = (x - X_MIN, -1) if x - X_MIN <= X_MAX - x else (X_MAX - x, 1)   # (distance, side)
    dy = (y - Y_MIN, -1) if y - Y_MIN <= Y_MAX - y else (Y_MAX - y, 1)
    if dx[0] < CORNER_CM and dy[0] < CORNER_CM:
        return dx[1] / math.sqrt(2), dy[1] / math.sqrt(2)
    if min(dx[0], dy[0]) >= NEAR_WALL_CM:
        return None
    return (dx[1], 0) if dx[0] <= dy[0] else (0, dy[1])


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
        self.ball_at_wall = False           # the ball being collected is against a wall / in a corner
        self.log = TrajectoryLog()          # EKF + camera poses, for the evaluation plots
        self.phase = "to ball"              # what the robot is doing, written with every pose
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
        new_picture = pose is not None and frame != self.last_frame
        if new_picture:
            self.ekf.update(pose)
            self.blind = 0
        else:
            self.blind += 1
        self.last_frame = frame
        self.log.record(self.phase, self.ekf.pose(), pose if new_picture else None)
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
        pose = self.ekf.pose()
        balls = [b for b in self.vision.balls(pose)
                 if all(dist(b, s) >= TRACK_RADIUS_CM for s in self.skipped)
                 and not self.claimed(b)]
        return min(balls, key=lambda b: dist(b, pose)) if balls else None

    def claimed(self, ball):
        """
        True if the other robot has this ball (in its box / claw) or is about to grab it:
        the other robot is facing it (within CLAIM_DEG) and it is inside that robot's
        grab zone (its stop_cm + NEAR_CM). False if the other robot isn't seen.
        """
        other = self.avoid.other_id
        pose = self.vision.robot_pose(ROBOTS[other]["marker_id"])
        if pose is None:
            return False
        d, delta = get_error(pose, ball)        # from the OTHER robot's point of view
        return d < ROBOTS[other]["stop_cm"] + NEAR_CM and abs(math.degrees(delta)) < CLAIM_DEG

    def track_ball(self, target):
        """Follow the same ball. Returns (position, seen); the last position if it isn't seen."""
        near = [b for b in self.vision.balls(self.ekf.pose()) if dist(b, target) < TRACK_RADIUS_CM]
        if near:
            return min(near, key=lambda b: dist(b, target)), True
        return target, False

    def drive_to_ball(self):
        """
        PBVS loop. The camera drives the robot to the ball; the sonar says when it
        is in the arm. True (wheels stopped) when the sonar sees the ball in range.
        """
        target = self.pick_ball()
        if target is None:
            print("no ball visible")
            return False
        self.ball_at_wall = approach_direction(target) is not None
        if not self.line_up(target):
            self.server.sendStop()
            if self.game_running():
                self.skipped.append((target[0], target[1], time.time() + SKIP_BALL_S))
                print("couldn't line up for the ball at (%.0f, %.0f), skipping it for %d s"
                      % (target[0], target[1], SKIP_BALL_S))
            return False
        stop_cm = self.cfg["stop_cm"]
        arm_range = self.cfg["arm_range_cm"]
        aligned = 0
        wall_blocked = 0
        lost = 0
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
            target, seen = self.track_ball(target)
            self.vision.target, self.vision.target_name = target, "ball"

            d, delta = get_error(pose, target)

            # haven't seen this ball for LOST_STEPS loops in a row: stop chasing it, and
            # run() calls drive_to_ball() again, which picks the next nearest visible ball.
            # Close to the ball our own box / claw covers it, so those loops don't count.
            close = d < stop_cm + NEAR_CM
            lost = 0 if (seen or close) else lost + 1
            if lost >= LOST_STEPS:
                self.server.sendStop()
                print("lost sight of the ball at (%.0f, %.0f), picking the next one"
                      % (target[0], target[1]))
                return False

            # the other robot has this ball now (or is about to grab it): pick another one
            if seen and not close and self.claimed(target):
                self.server.sendStop()
                print("robot %d has the ball at (%.0f, %.0f), picking the next one"
                      % (self.avoid.other_id, target[0], target[1]))
                return False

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
            blocked = (self.guard is not None and self.guard.wall and not self.guard.easing
                       and self.guard.state == FREE)
            wall_blocked = wall_blocked + 1 if blocked else 0
            if wall_blocked >= WALL_GIVE_UP_STEPS:
                self.server.sendStop()
                self.skipped.append((target[0], target[1], time.time() + SKIP_BALL_S))
                print("wall in the way of the ball at (%.0f, %.0f), skipping it for %d s"
                      % (target[0], target[1], SKIP_BALL_S))
                if self.ball_at_wall:
                    # still facing into the wall / corner: reverse straight out, for room to turn
                    print("backing out from the wall")
                    self.back_off(BACK_OUT_CM)
                    self.ball_at_wall = False
                return False

            reply = self.servo_step(pose, target, stop_cm, step)
        print("gave up")
        return False

    def line_up(self, ball, reach=None, name="ball"):
        """
        For a ball against a wall (or in a corner), or the basket opening: drive to
        a point straight out from the wall (on the corner's diagonal), then turn to
        face the target, so the robot drives in square and the box/claw ends up over
        the wall (or in the opening). reach = how far out the point is (default
        stop_cm + LINEUP_EXTRA_CM).
        True when lined up, or when there is nothing to do (target not near a wall,
        or the robot is already coming in nearly square). False if it couldn't.
        """
        u = approach_direction(ball)
        if u is None:
            return True
        pose = self.ekf.pose()
        to_ball = math.atan2(ball[1] - pose[1], ball[0] - pose[0])
        square = math.atan2(u[1], u[0])
        # already coming in square: on the line straight out from the wall AND facing that way
        if (abs(math.degrees(wrap(to_ball - square))) < LINEUP_SKIP_DEG
                and abs(math.degrees(wrap(pose[2] - square))) < LINEUP_SKIP_DEG):
            return True
        if reach is None:
            reach = self.cfg["stop_cm"] + LINEUP_EXTRA_CM
        point = (ball[0] - u[0] * reach, ball[1] - u[1] * reach)
        print("%s at (%.0f, %.0f) is against a wall: lining up at (%.0f, %.0f)"
              % (name, ball[0], ball[1], point[0], point[1]))

        deadline = time.time() + LINEUP_TIMEOUT_S   # for the whole line-up, both parts

        # 1) drive to the line-up point
        self.vision.target, self.vision.target_name = point, "line-up"
        self.guard = None
        reply = self.server.sendStatus()
        wall_blocked = 0
        step = 0
        while True:
            if time.time() > deadline:
                print("couldn't reach the line-up point in %d s" % LINEUP_TIMEOUT_S)
                return False
            if not self.game_running():
                return False
            if not self.vision.fresh():
                raise RuntimeError("Camera feed lost")
            pose = self.localize(reply)
            if self.blind > MAX_BLIND_STEPS:
                raise RuntimeError("marker %d hidden for too long" % self.marker_id)
            if dist(pose, point) < LINEUP_TOL_CM:
                break
            blocked = (self.guard is not None and self.guard.wall and not self.guard.easing
                       and self.guard.state == FREE)
            wall_blocked = wall_blocked + 1 if blocked else 0
            if wall_blocked >= WALL_GIVE_UP_STEPS:
                print("wall in the way of the line-up point")
                return False
            reply = self.servo_step(pose, point, 0.0, step)
            step += 1                           # only for how often servo_step prints

        # 2) turn on the spot to face the ball
        self.vision.target, self.vision.target_name = ball, name
        aligned = 0
        while time.time() <= deadline:
            if not self.game_running():
                return False
            pose = self.localize(reply)
            if self.blind > MAX_BLIND_STEPS:
                raise RuntimeError("marker %d hidden for too long" % self.marker_id)
            _, delta = get_error(pose, ball)
            aligned = aligned + 1 if abs(math.degrees(delta)) < ALIGN_DEG else 0
            if aligned >= ALIGN_STEPS:
                self.server.sendStop()
                print("lined up")
                return True
            w = max(-W_MAX, min(W_MAX, K1 * delta))
            v, w, self.guard = self.avoid.filter(pose, 0.0, w)
            left, right = wheel_speeds(v, w, self.turn_sign)
            reply = self.server.sendSpeeds(left, right)
            time.sleep(STEP_S)
        print("couldn't turn to face the %s in %d s" % (name, LINEUP_TIMEOUT_S))
        return False

    def waiting_on_robot(self):
        """True while moving apart from the other robot or pausing after that."""
        return self.guard is not None and self.guard.state in (APART, PAUSE)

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
                note += "  [robot: %s, gap %.1f cm]" % (self.guard.state, self.guard.gap)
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
        self.vision.target, self.vision.target_name = goal, name
        aligned = 0
        self.guard = None
        reply = self.server.sendStatus()
        step = 0
        while step < MAX_STEPS:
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
            at_wall = (self.guard is not None and self.guard.ahead
                       and self.guard.state == FREE and d > stop_cm)
            done = facing and (abs(d - stop_cm) < BASKET_TOL_CM or at_wall)
            aligned = aligned + 1 if done else 0
            if aligned >= ALIGN_STEPS:
                self.server.sendStop()
                print("at the %s: d = %.1f cm, delta = %.1f deg" % (name, d, math.degrees(delta)))
                return True

            reply = self.servo_step(pose, goal, stop_cm, step)
            if not self.waiting_on_robot():     # time spent giving way doesn't count
                step += 1
        self.server.sendStop()
        print("gave up on the %s" % name)
        return False

    def wiggle(self, direction=1, speed=100, repeats=3):
        """Wiggle forward (1), backward (-1), or in place (0). (for the win and lose behaviours lol)"""
        try:
            for _ in range(repeats):
                if self.quit.is_set():
                    break
                self.server.sendSpeeds(
                    direction * speed - 60,
                    direction * speed + 60)
                time.sleep(0.25)

                self.server.sendSpeeds(
                    direction * speed + 60,
                    direction * speed - 60)
                time.sleep(0.25)
        finally:
            self.server.sendStop()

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
        if self.ball_at_wall:
            # it was against a wall or in a corner: reverse straight out first, for room to turn
            print("backing out from the wall")
            self.back_off(BACK_OUT_CM)
            self.ball_at_wall = False
        # face the basket opening square before driving in (as for a ball against a wall)
        basket = self.cfg["basket"]
        if not self.line_up(basket, self.cfg["drop_cm"] + LINEUP_EXTRA_CM, "basket"):
            if not self.game_running():
                return False
            print("couldn't line up with the basket, driving straight to it")
        if not self.drive_to_point(self.cfg["basket"], self.cfg["drop_cm"], "basket"):
            return False
        if not self.game_running():
            return False
        into_basket = BACK_OFF_CM /2 #if self.robot_id == 2 else BACK_OFF_CM
        self.server.sendMove(0, into_basket)
        reply = self.server.sendRelease()
        self.localize(reply)                # also brings the MOVE above into the EKF
        self.log.record("drop", self.ekf.pose())
        self.phase = "back off"
        if not self.game_running():
            return False
        self.vision.target = None
        self.back_off(into_basket+BACK_OFF_CM)
        print("ball delivered")
        return True

    def back_off(self, distance_cm):
        """Reverse distance_cm, checking walls and the other robot on the way."""
        self.vision.target = None           # no cross while reversing: we aren't driving to anything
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
            self.log.start(self.ekf.pose())
            while self.game_running():
                self.phase = "to ball"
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
                        self.log.record("grab", self.ekf.pose())
                        self.phase = "to basket"
                        if not self.deliver():
                            break
                        self.log.next_loop()
                else:
                    self.idle_step()
            print("game finished")
            self.server.sendStop()
            if not self.quit.is_set():
                self.game_result()
        except (RuntimeError, OSError, requests.RequestException) as e:
            print("Stopped: %s" % e)
        finally:
            try:
                self.server.sendStop()
            except (RuntimeError, OSError):
                pass
            path = self.log.save(self.robot_id)
            if path:
                print("trajectory saved to %s" % path)

    # ---------------- game ----------------
    def get_timer(self):
        """Get the shared game timer from the lab computer.."""
        response = requests.get(TIMER_URL, timeout=1)
        response.raise_for_status()
        return response.json()

    def wait_for_start(self):
        """Wait until the global game timer starts."""
        print("Robot ready, waiting for game start...")
        self.server.sendSound("READY")
        response = requests.post(RESET_URL, timeout=3)
        response.raise_for_status()
        if self.robot_id == 2: # one computer start the timer
            input("Press ENTER when both robots are ready: ")
            if self.quit.is_set():
                return False
            response = requests.post(START_URL, timeout=3)
            response.raise_for_status()
        while not self.quit.is_set():
            timer = self.get_timer()

            if timer["running"]:
                print("Game started!")
                self.server.sendSound("START")
                return True
            if timer["finished"]:
                return False
            time.sleep(0.1)
        return False

    def game_result(self):
        """Manually enter the winner and play the result."""
        while not self.quit.is_set():
            winner = input("Winner (1, 2, or 0 for tie): ").strip()
            if self.quit.is_set():
                return
            if winner not in ("0", "1", "2"):
                continue
            if winner == "0":
                self.server.sendSound("TIE")
                self.wiggle(0, 100, 2)
            elif int(winner) == self.robot_id:
                self.server.sendSound("WIN")
                self.wiggle(1, 100, 3)
            else:
                self.server.sendSound("LOSE")
                self.wiggle(-1, 60, 3)
            return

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
        self.phase = "search"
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
        self.server.sendStop()
        self.server.sendSound("GIVEUP")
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
    check_config(robot_id)  # collision avoidance needs this robot's measurements in config.py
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
