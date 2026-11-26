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
# later: "http://<ip>:8080/video" for a shared stream
CAMERA_SOURCE = 1

#CAMERA_SOURCE = "http://localhost:8000/video"  # default camera, or a video file path
# ---------------------------------------------------------------------------
# ArUco markers
# ---------------------------------------------------------------------------
ARUCO_DICT = "DICT_4X4_50"  # the dictionary the markers were printed from

# measured between the CENTRES of the corner markers
WORKSPACE_WIDTH = 50       # cm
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
ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "port": DEFAULT_PORT,
        "basket": (50, 95),       # TODO: cm, where this robot drops its balls
        "stop_cm": 7,            # TODO: marker centre to ball centre when the arm can grab
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "port": DEFAULT_PORT,
        "basket": (50, 5),        # TODO
        "stop_cm": 15,            # TODO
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
BALL_HSV_LOW = (75, 50, 0)
BALL_HSV_HIGH = (179, 255, 255)
BALL_MIN_PX = 10
BALL_MAX_PX = 35
