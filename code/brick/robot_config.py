#!/usr/bin/python3       
"""
RUN ON BRICK (imported by vehicle.py and client.py)

Per-robot settings. Both robots have the same drive hardware; only the grabber
is different, so everything that differs between them lives here instead of in
two copies of the vehicle class.

    python3 client.py 1     -> box robot
    python3 client.py 2     -> claw robot
"""
import math

WHEEL_DIAMETER = 5.5    # cm
WHEEL_BASE = 12.0       # cm, distance between the two wheel centres
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi #cm
FULL_DEGREE = 360       # degrees

ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "laptop_ip": "169.254.205.115", # TODO: IP of the laptop this brick is plugged into
        "laptop_port": 9999,
        "left_port": "outC",
        "right_port": "outD",
        "ultrasonic_port": "in1",
        # Arm: box goes DOWN over the ball, UP to release
        "arm_port": "outB",
        "arm_angle": -90,              # degrees from the release position
        "release_angle": 0,
        "arm_speed": 100,              # deg/s
        "release_speed": 100,
        "arm_range_cm": 6,             # ultrasonic distance that triggers a grab
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "laptop_ip": "169.254.205.115", # TODO: IP of the laptop this brick is plugged into
        "laptop_port": 9999,
        "left_port": "outA",
        "right_port": "outB",
        "ultrasonic_port": "in1",
        # Arm: claw CLOSES around the ball, OPENS to release
        "arm_port": "outC",
        "arm_angle": -600,
        "release_angle": 0,
        "arm_speed": 250,
        "release_speed": 200,
        "arm_range_cm": 11,
    },
}

def dist_to_wheel_deg(cm):
    """
    How many degrees a wheel must rotate to roll cm along the fllor
    """
    return cm / WHEEL_CIRCUMFERENCE * FULL_DEGREE


