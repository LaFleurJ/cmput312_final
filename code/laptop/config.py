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
REPLY_TIMEOUT_S = 15        # seconds to wait for the brick's reply to one command

# ---------------------------------------------------------------------------
# Camera
# ---------------------------------------------------------------------------
# 0, 1, ... = camera plugged into this laptop
# later: "http://<ip>:8080/video" for a shared stream
CAMERA_SOURCE = 0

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

# ---------------------------------------------------------------------------
# Robots
# ---------------------------------------------------------------------------
ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "port": DEFAULT_PORT,
        "basket": (50, 95),       # TODO: cm, where this robot drops its balls
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "port": DEFAULT_PORT,
        "basket": (50, 5),        # TODO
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
BALL_HSV_LOW = (5, 100, 100)
BALL_HSV_HIGH = (20, 255, 255)
