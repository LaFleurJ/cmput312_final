"""
Laptop settings
RUN ON LAPTOP (imported by server.py, vision.py, localization.py, controller.py)

Everything the laptop programs need to agree on, in one place. The same file is
used on every laptop. Values marked MATCH must agree with brick/robot_config.py.

Laptop coordinate frame (cm): (0, 0) = bottom-left corner marker, x to the right,
y UP, theta counter-clockwise from +x.
"""
import math

# ---------------------------------------------------------------------------
# Laptop <-> brick connection (server.py)
# ---------------------------------------------------------------------------
HOST = ""                   # "" = listen on all of this laptop's network addresses
DEFAULT_PORT = 9999
REPLY_TIMEOUT_S = 15

# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
CAMERA_SOURCE = "http://localhost:8000/video"  # default camera, or a video file path
#CAMERA_SOURCE = 1
TIMER_URL = "http://localhost:8000/timer"
START_URL = "http://localhost:8000/start" #start the timer, only need run on one laptop
RESET_URL = "http://localhost:8000/reset" # for if game ends from no balls, need to reset the timer
# ---------------------------------------------------------------------------
# ArUco markers
# ---------------------------------------------------------------------------
ARUCO_DICT = "DICT_4X4_50"  # the dictionary the markers were printed from

# measured between the CENTRES of the corner markers
WORKSPACE_WIDTH = 100       # cm
WORKSPACE_HEIGHT = 100      # cm

# corner marker id -> where its centre is in the laptop frame (cm)
CORNER_MARKERS = {
    2: (0, WORKSPACE_HEIGHT),                  # top-left
    3: (WORKSPACE_WIDTH, WORKSPACE_HEIGHT),    # top-right
    4: (WORKSPACE_WIDTH, 0),                   # bottom-right
    5: (0, 0),                                 # bottom-left
}
# add the raised markers (height of the robot 10 cm apart from the workspace markers on the sides)
RAISED_MARKERS = {
    6: (-10, WORKSPACE_HEIGHT),                  # top-left
    7: (WORKSPACE_WIDTH + 10, WORKSPACE_HEIGHT),  # top-right
    8: (WORKSPACE_WIDTH + 10, 0),                 # bottom-right
    9: (-10, 0),                                # bottom-left
}

# Walls (collision avoidance): distance from the corner-marker centre line OUT to
# the inside face of the walls. 0 = the wall's inside face is on the marker centres.
WALL_INSET_CM = 0.0         # TODO: measure (thought to be on the marker centres)

# ---------------------------------------------------------------------------
# Robots
# ---------------------------------------------------------------------------
# Baskets are 30 cm long along their wall and 20 cm deep: robot 1's on the TOP
# wall, robot 2's on the BOTTOM wall. "basket" is the middle of the basket (cm);
# move it if the basket isn't centred on the wall.
#
# Collision avoidance sizes, all in cm, measured FROM THE MARKER CENTRE along the
# direction the robot drives (front/back) and across it (left/right):
#   "body_cm":    chassis + wheels only. Must stay inside the walls.
#   "outline_cm": everything, including the box / the claw when open.
#                 Used to keep the two robots apart (the box and claw may hang
#                 over the 2 cm walls, so they don't count for the walls).
# None = not measured yet; controller.py refuses to start until these are filled in.
ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "port": DEFAULT_PORT,
        "basket": (WORKSPACE_WIDTH / 2.0, WORKSPACE_HEIGHT + 10),        # top wall, middle, on the corner-marker line
        "drop_cm": 10,           # marker centre to basket point when the box is over the basket
        "stop_cm": 10.5,            # marker centre to ball centre when the arm can grab
        "arm_range_cm": 7,       # sonar distance that closes the arm
        "home": (WORKSPACE_WIDTH / 2.0, WORKSPACE_HEIGHT + 10, -math.pi / 2),  # top wall, middle, facing down
        "body_cm":    {"front": 8, "back": 10.5, "left": 7.5, "right": 7.5},  # TODO: measure
        "outline_cm": {"front": 12.5, "back": 10.5, "left": 7.5, "right": 7.5},  # TODO: measure
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "port": DEFAULT_PORT,
        "basket": (WORKSPACE_WIDTH / 2.0, -10),                    # bottom wall, middle, on the corner-marker line
        "drop_cm": 10,           # TODO
        "stop_cm": 17.5,
        "arm_range_cm": 11,       # Not needed
        "home": (WORKSPACE_WIDTH / 2.0, -10, math.pi / 2),  # bottom wall, middle, facing up
        "body_cm":    {"front": 7.5, "back": 11.5, "left": 7.5, "right": 7.5},  # TODO: measure
        "outline_cm": {"front": 23, "back": 11.5, "left": 7.5, "right": 7.5},  # TODO: measure
    },
}

# ---------------------------------------------------------------------------
# Wheels (for the EKF's encoder prediction)
# ---------------------------------------------------------------------------
WHEEL_DIAMETER = 5.5                               # cm, use your calibrated value
WHEEL_BASE = 12.0                                  # cm
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi     # cm
FULL_DEGREE = 360

# ---------------------------------------------------------------------------
# Balls (HSV colour thresholding)
# ---------------------------------------------------------------------------
BALL_HSV_LOW = (132, 102, 0)
BALL_HSV_HIGH = (179, 255, 255)
BALL_MIN_PX = 7
BALL_MAX_PX = 60
CLUSTER_MIN_PX = 15
CLUSTER_DEPTH_CM = 2.0  # aim this far in from a cluster's near edge, whatever its size
                        # (bigger = greedier, but more pushing)
