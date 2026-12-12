"""
Laptop settings, imported by the other laptop scripts.

Field frame (cm): origin at the bottom-left corner marker, x to the right, y up,
theta counter-clockwise from +x.
"""
import math

# ---- laptop <-> brick connection ----
HOST = ""                   # listen on all interfaces
DEFAULT_PORT = 9999
REPLY_TIMEOUT_S = 15

# ---- camera and game timer (camera_server.py) ----
CAMERA_SOURCE = "http://localhost:8000/video"  # stream, or a camera index for a local camera
#CAMERA_SOURCE = 1
TIMER_URL = "http://localhost:8000/timer"
START_URL = "http://localhost:8000/start"  # only one laptop starts the timer
RESET_URL = "http://localhost:8000/reset"  # reset before each game

# ---- ArUco markers ----
ARUCO_DICT = "DICT_4X4_50"  # the dictionary the markers were printed from

# measured between the centres of the corner markers
WORKSPACE_WIDTH = 100       # cm
WORKSPACE_HEIGHT = 100      # cm

# corner marker id -> where its centre is in the laptop frame (cm)
CORNER_MARKERS = {
    2: (0, WORKSPACE_HEIGHT),                  # top-left
    3: (WORKSPACE_WIDTH, WORKSPACE_HEIGHT),    # top-right
    4: (WORKSPACE_WIDTH, 0),                   # bottom-right
    5: (0, 0),                                 # bottom-left
}
# raised markers, at the height of the robot markers, 10 cm out from the corners
RAISED_MARKERS = {
    6: (-10, WORKSPACE_HEIGHT),                  # top-left
    7: (WORKSPACE_WIDTH + 10, WORKSPACE_HEIGHT),  # top-right
    8: (WORKSPACE_WIDTH + 10, 0),                 # bottom-right
    9: (-10, 0),                                # bottom-left
}

WALL_INSET_CM = 0.0         # cm from the corner-marker centres out to the inside of the walls

# ---- robots ----
# body_cm / outline_cm: cm from the marker centre to each side of the robot

ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "port": DEFAULT_PORT,
        "basket": (WORKSPACE_WIDTH / 2.0, WORKSPACE_HEIGHT + 10),        # behind the middle of the top wall
        "drop_cm": 10,           # marker centre to basket point when the box is over the basket
        "stop_cm": 10.5,            # marker centre to ball centre when the arm can grab
        "arm_range_cm": 6,       # sonar distance that closes the arm
        "home": (WORKSPACE_WIDTH / 2.0, WORKSPACE_HEIGHT + 10, -math.pi / 2),  # top wall, middle, facing down
        "body_cm":    {"front": 8, "back": 10.5, "left": 7.5, "right": 7.5},  # chassis + wheels only
        "outline_cm": {"front": 12.5, "back": 10.5, "left": 7.5, "right": 7.5}, # everything, including the box
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "port": DEFAULT_PORT,
        "basket": (WORKSPACE_WIDTH / 2.0, -10),                    # behind the middle of the bottom wall
        "drop_cm": 10,           # TODO
        "stop_cm": 17.5,
        "arm_range_cm": 11,       # Not needed
        "home": (WORKSPACE_WIDTH / 2.0, -10, math.pi / 2),  # bottom wall, middle, facing up
        "body_cm":    {"front": 7.5, "back": 11.5, "left": 7.5, "right": 7.5}, # chassis + wheels only
        "outline_cm": {"front": 23, "back": 11.5, "left": 7.5, "right": 7.5},  # everything, including the open claw
    },
}

# ---- wheels (EKF prediction), must match brick/robot_config.py ----
WHEEL_DIAMETER = 5.5                               # cm
WHEEL_BASE = 12.0                                  # cm
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi     # cm
FULL_DEGREE = 360

# ---- balls (HSV colour thresholding) ----
BALL_HSV_LOW = (132, 102, 0)
BALL_HSV_HIGH = (179, 255, 255)
BALL_MIN_PX = 7
BALL_MAX_PX = 60
CLUSTER_MIN_PX = 15
CLUSTER_DEPTH_CM = 2.0  # aim this far inside the near edge of a cluster of balls
