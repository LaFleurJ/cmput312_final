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

# ---------------------------------------------------------------------------
# Robots
# ---------------------------------------------------------------------------
# Baskets are 30 cm long along their wall and 20 cm deep: robot 1's on the TOP
# wall, robot 2's on the BOTTOM wall. "basket" is the middle of the basket (cm);
# move it if the basket isn't centred on the wall.
ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "port": DEFAULT_PORT,
        "basket": (WORKSPACE_WIDTH / 2.0, WORKSPACE_HEIGHT + 10),        # top wall, middle, on the corner-marker line
        "drop_cm": 10,           # marker centre to basket point when the box is over the basket
        "stop_cm": 10,            # marker centre to ball centre when the arm can grab
        "arm_range_cm": 7,       # sonar distance that closes the arm
        "home": (WORKSPACE_WIDTH / 2.0, WORKSPACE_HEIGHT + 10, -math.pi / 2),  # top wall, middle, facing down
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "port": DEFAULT_PORT,
        "basket": (WORKSPACE_WIDTH / 2.0, -10),                    # bottom wall, middle, on the corner-marker line
        "drop_cm": 10,           # TODO
        "stop_cm": 16,
        "arm_range_cm": 11,       # Not needed
        "home": (WORKSPACE_WIDTH / 2.0, -10, math.pi / 2),  # bottom wall, middle, facing up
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
BALL_HSV_LOW = (75, 211, 0)
BALL_HSV_HIGH = (179, 255, 255)
BALL_MIN_PX = 5
BALL_MAX_PX = 35
