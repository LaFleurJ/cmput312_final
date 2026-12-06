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

Right of way (robot <-> robot)
  depth = how far a robot's marker is into its OWN half (the half with its
          basket), in cm; negative when it is on the other robot's half.
  The deeper robot has right of way. That one rule covers:
    - one robot on its own half, the other not -> the one on its own half goes
    - both on their own halves                  -> the deeper one goes
    - both on the other's half                  -> the one closer to its own half goes
  Who goes is decided once, when the outlines first come within ROBOT_CLEAR_CM,
  and kept until they are more than ROBOT_APART_CM apart (no flip-flopping).
  The decision uses only the camera poses of both robots (not this laptop's
  EKF), so both laptops get the same numbers from the same picture and agree.

  Right of way: drive normally, but never closer than ROBOT_MIN_GAP_CM.
  Give way:     back away, out of the other robot's driving line if it can
                (so it isn't chased into a wall), until the gap is
                ROBOT_YIELD_CM, then wait: any move
                that doesn't bring it closer is still allowed. Free again once
                the gap is over ROBOT_APART_CM.
  Stand-off:    if the robot with right of way is held up by the other robot for
                ROW_PATIENCE_STEPS and the other robot has hardly moved in that
                time (boxed in against a wall, can't back off), it gives way
                itself and backs off to ROBOT_APART_CM. Then it waits there (any
                move that doesn't bring it closer is still allowed) until the other
                robot has moved CLEARED_CM from where it was, or WAIT_STEPS loops
                (~10 s) have passed, before going on with what it was doing.

Walls: if the robot needs to turn but a corner of its body would swing into a
wall (e.g. side-on against a wall), it tries a gentler turn, then makes room: the short move (forward
or back, straight or curving) that most increases the gap between body and
walls. If nothing makes room and it can't drive or turn, it reverses a little.

Robot sizes are in config.py (ROBOTS[...]["body_cm"] and ["outline_cm"]),
measured from the marker centre.
"""
import math
import time

from config import *

# ---- prediction ----
LOOKAHEAD_S = 0.4         # how far ahead each command is checked (a few control loops)
SUBSTEPS = 4              # points checked along that path (catches corners swinging round)
EPS = 0.05                # cm: "no worse than now" tolerance (camera noise)

# ---- walls ----
WALL_MARGIN_CM = 1.5      # keep the body this far from the inside face of the walls (> camera noise)

# ---- robot <-> robot (gaps between the outlines, cm) ----
ROBOT_MIN_GAP_CM = 4.0    # nobody drives closer than this (each robot assumes the other stands
                          # still, so two robots closing at once can end up a bit under it)
ROBOT_YIELD_CM = 10.0     # the robot giving way backs away until the gap is this
ROBOT_CLEAR_CM = 20.0     # an encounter starts when the gap drops below this
ROBOT_APART_CM = 25.0     # ... and ends when it is back over this (no flicker at the edge)
ROW_PATIENCE_STEPS = 30   # right of way, but the other robot has been in the way this many
                          # loops (~3 s) without getting out of it (it's boxed in):
                          # give way instead, back off to ROBOT_APART_CM
STUCK_MOVE_CM = 3.0       # "without getting out of it" = it moved less than this ...
STUCK_TURN_DEG = 15.0     # ... and turned less than this in that time
CLEARED_CM = 10.0         # after giving way in a stand-off, wait until the other robot has moved
                          # this far from where it was ...
WAIT_STEPS = 100          # ... or this many loops (~10 s) have passed, then carry on
TIE_MARGIN_CM = 2.0       # depths closer than this count as a tie
TIE_BREAK_ROBOT = 1       # robot id that goes on a tie  (TODO: confirm with the team)
ROBOT_OPEN_CM = 0.5       # under ROBOT_MIN_GAP_CM, a move must open the gap by this much
                          # (so camera noise can't let two robots creep closer)
OTHER_MAX_AGE_FRAMES = 10 # keep using the other robot's last pose this many frames after it was hidden
OTHER_SMOOTHING = 0.5     # 0..1: how much of each new camera pose of the other robot is used
                          # for the distance checks (1 = raw camera, smaller = steadier but laggier)

# ---- escaping when giving way ----
ESCAPE_V = 5.0            # cm/s
ESCAPE_W = 0.8            # rad/s
MAKE_ROOM_MIN_W = 0.2     # rad/s: a turn at least this fast that a wall blocks -> make room first
SIDESTEP_WEIGHT = 1.0     # how much backing away sideways (out of the other robot's
                          # driving line) counts compared to plain distance

# arena: inside faces of the walls (cm, laptop frame)
X_MIN = -WALL_INSET_CM
X_MAX = WORKSPACE_WIDTH + WALL_INSET_CM
Y_MIN = -WALL_INSET_CM
Y_MAX = WORKSPACE_HEIGHT + WALL_INSET_CM
MID_Y = WORKSPACE_HEIGHT / 2.0

FREE, RIGHT_OF_WAY, GIVE_WAY, WAITING = "free", "right of way", "give way", "waiting"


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


def depth_in_own_half(robot_id, y):
    """cm into this robot's own half (the one with its basket); negative on the other half."""
    return y - MID_Y if ROBOTS[robot_id]["basket"][1] > MID_Y else MID_Y - y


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
        self.role = FREE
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
        self.role = FREE
        self.back_off_cm = ROBOT_YIELD_CM   # how far to back off when giving way
        self.held_up = 0                    # loops with right of way but blocked by the robot
        self.held_from = None               # where the other robot was when that started
        self.swap_from = None               # where it was when we gave way in a stand-off
        self.wait_steps = 0                 # loops spent waiting after that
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

    def update_role(self, pose, other):
        """
        Decide who goes once per encounter (see the top of the file). Uses the
        camera for BOTH robots, so both laptops get the same numbers.
        """
        mine_pose = self.vision.robot_pose(ROBOTS[self.robot_id]["marker_id"]) or pose
        if other is None:
            g = None
        else:
            g = gap(rectangle(mine_pose, self.outline), rectangle(other, self.other_outline))
        # after a stand-off: wait for the other robot to move away (or for the time limit)
        if self.role == WAITING:
            self.wait_steps += 1
            moved = other is not None and math.hypot(other[0] - self.swap_from[0],
                                                     other[1] - self.swap_from[1]) >= CLEARED_CM
            if moved or self.wait_steps >= WAIT_STEPS:
                print("avoid: robot %d %s, carrying on" % (
                    self.other_id, "moved away" if moved else "still there after %d loops" % WAIT_STEPS))
                self.role = FREE
            elif g is not None and g <= ROBOT_CLEAR_CM:
                self.role = FREE            # it came close again: a new encounter, decided below
            else:
                return
        if g is None or (self.role == FREE and g > ROBOT_CLEAR_CM) or g > ROBOT_APART_CM:
            if self.role == GIVE_WAY and self.back_off_cm == ROBOT_APART_CM and g is not None:
                print("avoid: gave way to robot %d, waiting until it moves %.0f cm away (or %d loops)"
                      % (self.other_id, CLEARED_CM, WAIT_STEPS))
                self.role = WAITING
                self.wait_steps = 0
                self.back_off_cm = ROBOT_YIELD_CM
                self.held_up = 0
                return
            if self.role != FREE:
                print("avoid: robots apart again")
            self.role = FREE
            self.back_off_cm = ROBOT_YIELD_CM
            self.held_up = 0
            return
        if self.role != FREE:
            return
        mine = depth_in_own_half(self.robot_id, mine_pose[1])
        theirs = depth_in_own_half(self.other_id, other[1])
        if abs(mine - theirs) <= TIE_MARGIN_CM:
            self.role = RIGHT_OF_WAY if self.robot_id == TIE_BREAK_ROBOT else GIVE_WAY
        else:
            self.role = RIGHT_OF_WAY if mine > theirs else GIVE_WAY
        print("avoid: robot %d close (gap %.1f cm), depth me %.1f vs them %.1f -> %s"
              % (self.other_id, g, mine, theirs, self.role))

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
        self.update_role(pose, other)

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
            if self.role in (GIVE_WAY, WAITING):      # waiting: don't get any closer
                return False
            return g >= ROBOT_MIN_GAP_CM

        guard.wall = not wall_ok((v, w))
        guard.ahead = not wall_ok((ESCAPE_V, 0.0))
        guard.robot = not robot_ok((v, w))

        # stand-off: right of way, but the other robot can't get out of the way
        if self.role == RIGHT_OF_WAY:
            if not guard.robot:
                self.held_up = 0
            else:
                if self.held_up == 0:
                    self.held_from = other
                moved = math.hypot(other[0] - self.held_from[0], other[1] - self.held_from[1])
                turned = abs(math.degrees(wrap_angle(other[2] - self.held_from[2])))
                if moved > STUCK_MOVE_CM or turned > STUCK_TURN_DEG:
                    self.held_up, self.held_from = 0, other     # it is getting out of the way
                self.held_up += 1
            if self.held_up >= ROW_PATIENCE_STEPS:
                print("avoid: robot %d can't get out of the way, giving way instead" % self.other_id)
                self.role = GIVE_WAY
                self.back_off_cm = ROBOT_APART_CM
                self.swap_from = other
        guard.role, guard.gap = self.role, g_now

        # giving way and too close: back away from the other robot
        if self.role == GIVE_WAY and g_now < self.back_off_cm:
            guard.robot = True
            ox, oy, oth = other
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
                if g < g_now - EPS:             # never closer
                    continue
                score = (g - g_now) + SIDESTEP_WEIGHT * (off_line(path(pose, *cmd)[-1]) - line_now)
                if score > best_score:
                    best, best_score = cmd, score
            return best[0], best[1], guard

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
