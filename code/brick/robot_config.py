#!/usr/bin/python3
"""
Settings for each robot, imported by vehicle.py and client.py.
Robot 1 is the box, robot 2 is the claw. The wheel values must match laptop/config.py.
"""
import math

WHEEL_DIAMETER = 5.5    # cm
WHEEL_BASE = 12.0       # cm, distance between the two wheel centres
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi  # cm
FULL_DEGREE = 360       # degrees

ROBOTS = {
    1: {
        "name": "box",
        "marker_id": 0,
        "laptop_ip": "192.168.0.2", # IP of the laptop this brick is plugged into
        "laptop_port": 9999,
        "left_port": "outC",
        "right_port": "outD",
        "ultrasonic_port": "in1",
        # box: goes down over the ball, up to release
        "arm_port": "outB",
        "arm_angle": -70,              # degrees from the release position
        "release_angle": 0,
        "arm_speed": 100,              # deg/s
        "release_speed": 100,
        "arm_range_cm": 6,             # ultrasonic distance that triggers a grab
    },
    2: {
        "name": "claw",
        "marker_id": 1,
        "laptop_ip": "192.168.0.2", # IP of the laptop this brick is plugged into
        "laptop_port": 9999,
        "left_port": "outA",
        "right_port": "outB",
        "ultrasonic_port": "in1",
        # claw: closes around the ball, opens to release
        "arm_port": "outC",
        "arm_angle": -600, # 11 cm apart
        "release_angle": 0,
        "arm_speed": 400,
        "release_speed": 400,
        "arm_range_cm": 5,
    },
}

def dist_to_wheel_deg(cm):
    """
    How many degrees a wheel must rotate to roll cm along the floor
    """
    return cm / WHEEL_CIRCUMFERENCE * FULL_DEGREE


