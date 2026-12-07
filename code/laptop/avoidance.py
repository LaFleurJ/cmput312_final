#!/usr/bin/env python3
"""
Collision avoidance: robot <-> wall and robot <-> robot
RUN ON LAPTOP (imported by controller.py)

A safety filter that sits between steer() and wheel_speeds(). The controller
asks for (v, w); filter() predicts where that command puts the robot over the
next LOOKAHEAD_S and changes the command if it would

  - push the robot's BODY (chassis + wheels) past a wall. The box and the claw
    may hang over the 2 cm walls, so only the body counts for walls. The walls
    count as solid across the basket openings too: the body stays in the arena.
  - bring the two robots' OUTLINES (body + box / open claw) too close together.

Moves that make things better (away from a wall, away from the other robot)
are always allowed, so a robot that is already too close can always escape.

Robot <-> robot: no right of way. Each laptop decides for its own robot only:
  FREE     drive normally, never closer than ROBOT_MIN_GAP_CM.
  APART    when the outlines get closer than ROBOT_CLOSE_CM and the robots are in
           each other's way (this robot's next move would bring it closer, or the
           other robot is coming closer), BOTH robots move
           apart: each takes the short move (forward or back, straight or
           curving, turning on the spot) that best opens the gap, preferring to
           get out of the other robot's driving line, never into a wall. A robot
           with no such move (boxed in by walls) stays still, and the other robot
           does the moving. Side by side, no single move opens the gap (a turn
           swings one end of the robot toward the other), so it slides past:
           straight forward or back, away from the other robot's centre (a
           random direction if they are level, picked again if it isn't working).
           Until the gap is ROBOT_APART_CM.
  PAUSE    then it stands still for a random 0..PAUSE_MAX_STEPS loops (~0..2 s),
           drawn on each laptop separately, so the two robots almost never set
           off again at the same moment. Back to FREE afterwards (or APART again if
           the other robot comes closer than ROBOT_CLOSE_CM).
  Two robots that are close but NOT in each other's way (driving past or away
  from each other) just carry on, never closer than ROBOT_MIN_GAP_CM.
  A robot that is grabbing doesn't run this at all (its loop is busy), so it
  stays still and finishes grabbing while the other robot moves away.
  Two robots after the same ball: controller.py's claimed() sends the robot that
  isn't about to grab it to another ball.

Walls: if the robot needs to turn but a corner of its body would swing into a
wall (e.g. side-on against a wall), it tries a gentler turn, then makes room: the short move (forward
or back, straight or curving) that most increases the gap between body and
walls. If nothing makes room and it can't drive or turn, it reverses a little.

Robot sizes are in config.py (ROBOTS[...]["body_cm"] and ["outline_cm"]),
measured from the marker centre.
"""
import math
import random
import time

from config import *

# ---- prediction ----
LOOKAHEAD_S = 0.4         # how far ahead each command is checked (a few control loops)
SUBSTEPS = 4              # points checked along that path (catches corners swinging round)
EPS = 0.05                # cm: "no worse than now" tolerance (camera noise)

# ---- walls ----
WALL_MARGIN_CM = 0.5      # keep the body this far from the inside face of the walls (> camera noise)

# ---- robot <-> robot (gaps between the outlines, cm) ----
ROBOT_MIN_GAP_CM = 4.0    # nobody drives closer than this (each robot assumes the other stands
                          # still, so two robots closing at once can end up a bit under it)
ROBOT_CLOSE_CM = 10.0     # both robots move apart when the outlines are closer than this AND
                          # they are in each other's way (this robot's next move would bring it
                          # closer, or the gap shrank by CLOSING_CM since the last loop) ...
ROBOT_APART_CM = 15.0     # ... until they are at least this far apart
CLOSING_CM = 0.3          # the gap shrinking this much in one loop = the other robot is coming closer
PAUSE_MAX_STEPS = 20      # then each pauses a random 0..this many loops (~0..2 s) before going on
SLIDE_TIE_CM = 2.0        # side by side: the other robot within this of level counts as level
SLIDE_STALL_STEPS = 15    # sliding past but the gap hasn't grown for this many loops (~1.5 s):
                          # pick the slide direction again at random
ROBOT_OPEN_CM = 0.5       # under ROBOT_MIN_GAP_CM, a move must open the gap by this much
                          # (so camera noise can't let two robots creep closer)
OTHER_MAX_AGE_FRAMES = 10 # keep using the other robot's last pose this many frames after it was hidden
OTHER_SMOOTHING = 0.5     # 0..1: how much of each new camera pose of the other robot is used
                          # for the distance checks (1 = raw camera, smaller = steadier but laggier)

# ---- moving apart / escaping ----
ESCAPE_V = 5.0            # cm/s
ESCAPE_W = 0.8            # rad/s
MAKE_ROOM_MIN_W = 0.2     # rad/s: a turn at least this fast that a wall blocks -> make room first
SIDESTEP_WEIGHT = 1.0     # how much moving sideways (out of the other robot's driving
                          # line) counts compared to plain distance when moving apart

# arena: inside faces of the walls (cm, laptop frame)
X_MIN = -WALL_INSET_CM
X_MAX = WORKSPACE_WIDTH + WALL_INSET_CM
Y_MIN = -WALL_INSET_CM
Y_MAX = WORKSPACE_HEIGHT + WALL_INSET_CM
FREE, APART, PAUSE = "free", "moving apart", "pausing"


def sizes_known(robot_id, key):
    return all(v is not None for v in ROBOTS[robot_id][key].values())


def check_config(robot_id=None):
    """
    Raise if a measurement in config.py is still empty (None): this robot's sizes
    (every robot's if robot_id is None). The other robot's sizes are optional:
    without them there is no robot-to-robot avoidance (fine with one robot).
    """
    missing = []
    if WALL_INSET_CM is None:
        missing.append("WALL_INSET_CM")
    for rid, cfg in ROBOTS.items():
        if robot_id is not None and rid != robot_id:
            continue
        for key in ("body_cm", "outline_cm"):
            for side, value in cfg[key].items():
                if value is None:
                    missing.append('ROBOTS[%d]["%s"]["%s"]' % (rid, key, side))
    if missing:
        raise RuntimeError("collision avoidance needs these measured in config.py:\n  "
                           + "\n  ".join(missing))


# ---------------------------------------------------------------------------
# Geometry
# ---------------------------------------------------------------------------
def rectangle(pose, ext):
    """Corners of a rectangle around the marker: ext = cm to the front/back/left/right."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    corners = ((ext["front"], ext["left"]), (ext["front"], -ext["right"]),
               (-ext["back"], -ext["right"]), (-ext["back"], ext["left"]))
    # robot frame (forward, left) -> laptop frame
    return [(x + f * c - l * s, y + f * s + l * c) for f, l in corners]


def path(pose, v, w):
    """Poses along the next LOOKAHEAD_S for (v, w), starting with the current one."""
    x, y, th = pose
    dt = LOOKAHEAD_S / SUBSTEPS
    poses = [pose]
    for _ in range(SUBSTEPS):
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        poses.append((x, y, th))
    return poses


def wall_penetration(points):
    """How far (cm) the worst point is past the walls minus the margin; <= 0 is fine."""
    lo_x, hi_x = X_MIN + WALL_MARGIN_CM, X_MAX - WALL_MARGIN_CM
    lo_y, hi_y = Y_MIN + WALL_MARGIN_CM, Y_MAX - WALL_MARGIN_CM
    return max(max(lo_x - px, px - hi_x, lo_y - py, py - hi_y) for px, py in points)


def _point_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    px, py = p[0] - a[0], p[1] - a[1]
    length2 = ax * ax + ay * ay
    t = 0.0 if length2 == 0 else max(0.0, min(1.0, (px * ax + py * ay) / length2))
    return math.hypot(px - t * ax, py - t * ay)


def _overlap_depth(P, Q):
    """Separating axis test for convex polygons: how deep they overlap, or None if apart."""
    depth = float("inf")
    for poly in (P, Q):
        for i in range(len(poly)):
            ex, ey = poly[i][0] - poly[i - 1][0], poly[i][1] - poly[i - 1][1]
            n = math.hypot(ex, ey)
            if n == 0:
                continue
            nx, ny = -ey / n, ex / n
            p = [px * nx + py * ny for px, py in P]
            q = [qx * nx + qy * ny for qx, qy in Q]
            d = min(max(p), max(q)) - max(min(p), min(q))
            if d <= 0:
                return None
            depth = min(depth, d)
    return depth


def gap(P, Q):
    """Distance between two convex polygons (cm); negative = how deep they overlap."""
    depth = _overlap_depth(P, Q)
    if depth is not None:
        return -depth
    return min(min(_point_segment(p, Q[i - 1], Q[i]) for p in P for i in range(len(Q))),
               min(_point_segment(q, P[i - 1], P[i]) for q in Q for i in range(len(P))))


def wrap_angle(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ---------------------------------------------------------------------------
# The filter
# ---------------------------------------------------------------------------
class Guard:
    """What the filter did on the last step (the controller reads this)."""
    def __init__(self):
        self.wall = False       # the asked-for move would have pushed the body into a wall
        self.ahead = False      # driving straight ahead would push the body into a wall
        self.easing = False     # a wall changed the move, but the robot is still getting
                                # somewhere (slower, gentler turn, turning, making room): not stuck
        self.robot = False      # the asked-for move would have come too close to the other robot
        self.state = FREE       # FREE, APART or PAUSE (see the top of the file)
        self.gap = None         # cm between the outlines, None if the other robot isn't seen


class Avoidance:
    def __init__(self, robot_id, vision):
        check_config(robot_id)
        self.robot_id = robot_id
        self.vision = vision
        self.other_id = [rid for rid in ROBOTS if rid != robot_id][0]
        self.body = ROBOTS[robot_id]["body_cm"]
        self.outline = ROBOTS[robot_id]["outline_cm"]
        self.other_outline = ROBOTS[self.other_id]["outline_cm"]
        self.state = FREE
        self.pause_left = 0                 # loops of PAUSE still to go
        self.prev_gap = None                # gap on the last loop (is the other robot coming closer?)
        self.slide_sign = 1                 # side by side and level: 1 = slide forward, -1 = back
        self.apart_best = None              # best gap so far while moving apart ...
        self.apart_stall = 0                # ... and loops since it last grew
        self.last_warning = 0.0
        self.other_smooth = None            # smoothed pose of the other robot (distance checks)
        self.other_sized = sizes_known(self.other_id, "outline_cm")
        if not self.other_sized:
            print("avoid: robot %d's outline_cm isn't measured, so there is NO robot-to-robot "
                  "avoidance (fine with one robot on the arena)" % self.other_id)

    def other_pose(self):
        if not self.other_sized:
            return None
        return self.vision.robot_pose(ROBOTS[self.other_id]["marker_id"])

    def update_state(self, g, in_way):
        """
        FREE -> APART -> PAUSE -> FREE, from the gap between the outlines (None: not
        seen) and whether the robots are in each other's way.
        """
        if g is None:
            self.state = FREE
            return
        if self.state == FREE and g < ROBOT_CLOSE_CM and in_way:
            self.state = APART
            self.slide_sign = random.choice((1, -1))
            self.apart_best, self.apart_stall = g, 0
            print("avoid: robot %d close (gap %.1f cm), moving apart" % (self.other_id, g))
        elif self.state == APART and g >= ROBOT_APART_CM:
            self.state = PAUSE
            self.pause_left = random.randint(0, PAUSE_MAX_STEPS)
            print("avoid: apart (gap %.1f cm), pausing %d loops" % (g, self.pause_left))
        elif self.state == PAUSE:
            if g < ROBOT_CLOSE_CM and in_way:
                self.state = APART
                self.slide_sign = random.choice((1, -1))
                self.apart_best, self.apart_stall = g, 0
                print("avoid: robot %d close again (gap %.1f cm), moving apart" % (self.other_id, g))
            elif self.pause_left <= 0:
                self.state = FREE
                print("avoid: carrying on")
            else:
                self.pause_left -= 1

    def filter(self, pose, v, w):
        """
        Returns a safe (v, w) and a Guard. pose is this robot's (x, y, theta),
        v in cm/s, w in rad/s counter-clockwise (the same units steer() uses).
        """
        guard = Guard()
        pen_now = wall_penetration(rectangle(pose, self.body))

        other = self.other_pose()
        if other is None:
            self.other_smooth = None
        elif self.other_smooth is None:
            self.other_smooth = other
        else:
            a, (sx, sy, sth) = OTHER_SMOOTHING, self.other_smooth
            self.other_smooth = (sx + a * (other[0] - sx), sy + a * (other[1] - sy),
                                 wrap_angle(sth + a * wrap_angle(other[2] - sth)))
        them = rectangle(self.other_smooth, self.other_outline) if other is not None else None
        g_now = gap(rectangle(pose, self.outline), them) if them is not None else None
        if other is None and self.other_sized and time.time() - self.last_warning > 2:
            self.last_warning = time.time()
            print("avoid: can't see robot %d, not avoiding it" % self.other_id)
        def wall_ok(cmd):
            worst = max(wall_penetration(rectangle(p, self.body)) for p in path(pose, *cmd)[1:])
            return worst <= max(pen_now, 0.0) + EPS

        def gap_after(cmd):
            return min(gap(rectangle(p, self.outline), them) for p in path(pose, *cmd)[1:])

        def robot_ok(cmd):
            if them is None:
                return True
            g = gap_after(cmd)
            if g_now < ROBOT_MIN_GAP_CM:              # already too close: only clearly opening moves
                return g >= g_now + ROBOT_OPEN_CM
            if g >= g_now - EPS:                      # not getting closer: always fine
                return True
            if self.state != FREE:                    # moving apart / pausing: no closer
                return False
            return g >= ROBOT_MIN_GAP_CM

        # in each other's way: this move would bring us closer, or the other robot is coming closer
        in_way = them is not None and (
            gap_after((v, w)) < g_now - EPS
            or (self.prev_gap is not None and g_now < self.prev_gap - CLOSING_CM))
        self.prev_gap = g_now
        self.update_state(g_now, in_way)
        guard.state, guard.gap = self.state, g_now

        guard.wall = not wall_ok((v, w))
        guard.ahead = not wall_ok((ESCAPE_V, 0.0))
        guard.robot = not robot_ok((v, w))

        # pausing: stand still
        if self.state == PAUSE:
            guard.robot = True
            return 0.0, 0.0, guard

        # too close: move apart (stay still if no move opens the gap, e.g. boxed in)
        if self.state == APART:
            guard.robot = True
            ox, oy, oth = self.other_smooth
            ux, uy = math.cos(oth), math.sin(oth)

            def off_line(p):    # cm from the line the other robot is driving along
                return abs(ux * (p[1] - oy) - uy * (p[0] - ox))

            line_now = off_line(pose)
            best, best_score = (0.0, 0.0), EPS
            for cmd in ((-ESCAPE_V, 0.0), (ESCAPE_V, 0.0), (0.0, ESCAPE_W), (0.0, -ESCAPE_W),
                        (-ESCAPE_V, ESCAPE_W), (-ESCAPE_V, -ESCAPE_W),
                        (ESCAPE_V, ESCAPE_W), (ESCAPE_V, -ESCAPE_W)):
                if not wall_ok(cmd):
                    continue
                g = gap_after(cmd)
                if g < g_now + EPS:             # must open the gap
                    continue
                score = (g - g_now) + SIDESTEP_WEIGHT * (off_line(path(pose, *cmd)[-1]) - line_now)
                if score > best_score:
                    best, best_score = cmd, score
            if best != (0.0, 0.0):
                return best[0], best[1], guard

            # nothing opens the gap (side by side): slide past, straight forward or back
            if g_now > self.apart_best + 0.2:
                self.apart_best, self.apart_stall = g_now, 0
            else:
                self.apart_stall += 1
                if self.apart_stall >= SLIDE_STALL_STEPS:
                    self.slide_sign = random.choice((1, -1))
                    self.apart_stall = 0
            x, y, th = pose
            ahead = (ox - x) * math.cos(th) + (oy - y) * math.sin(th)   # other's centre ahead (+) / behind (-)
            sign = self.slide_sign if abs(ahead) <= SLIDE_TIE_CM else (-1 if ahead > 0 else 1)
            for cmd in ((sign * ESCAPE_V, 0.0), (-sign * ESCAPE_V, 0.0)):
                if wall_ok(cmd) and gap_after(cmd) >= g_now - EPS:
                    return cmd[0], cmd[1], guard
            return 0.0, 0.0, guard

        # otherwise: the asked-for move, slower, only its turn, or a gentler turn
        # (a gentle arc swings the back corners out less, so it fits along a wall)
        tries = ((v, w), (v / 2, w), (v / 4, w), (0.0, w), (v, w / 2), (v, w / 4), (v, w / 8))
        for i, cmd in enumerate(tries):
            if wall_ok(cmd) and robot_ok(cmd):
                still_moving = (abs(cmd[0]) > 0.5 and i != 3) or abs(cmd[1]) >= MAKE_ROOM_MIN_W
                guard.easing = guard.wall and still_moving
                return cmd[0], cmd[1], guard

        # the turn is what a wall blocks: make room to turn first
        if guard.wall and abs(w) >= MAKE_ROOM_MIN_W:
            def room(cmd):      # gap between body and walls along the move (bigger = better)
                return -max(wall_penetration(rectangle(p, self.body)) for p in path(pose, *cmd)[1:])
            # straight forward or back first; a curve only if it turns the way we want to turn
            # (a curve the other way would undo the turn and the robot would rock back and forth)
            turn = ESCAPE_W if w > 0 else -ESCAPE_W
            for group in (((-ESCAPE_V, 0.0), (ESCAPE_V, 0.0)), ((-ESCAPE_V, turn), (ESCAPE_V, turn))):
                best, best_room = None, -pen_now + EPS
                for cmd in group:
                    if wall_ok(cmd) and robot_ok(cmd):
                        r = room(cmd)
                        if r > best_room:
                            best, best_room = cmd, r
                if best is not None:
                    guard.easing = True
                    return best[0], best[1], guard

        # only its drive
        for cmd in ((v, 0.0), (v / 2, 0.0), (v / 4, 0.0)):
            if wall_ok(cmd) and robot_ok(cmd):
                return cmd[0], cmd[1], guard
        # trapped by a wall (can't drive or turn): reverse a little to make room
        if guard.wall and v >= 0:
            for cmd in ((-ESCAPE_V, w), (-ESCAPE_V, 0.0)):
                if wall_ok(cmd) and robot_ok(cmd):
                    guard.easing = True
                    return cmd[0], cmd[1], guard
        return 0.0, 0.0, guard
