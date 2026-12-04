#!/usr/bin/env python3

import math
import numpy as np
from config import *

# camera noise: variances (cm^2, cm^2, rad^2)
R = np.diag([1.0 ** 2, 1.0 ** 2, math.radians(3) ** 2])

# wheel noise added at every predict
Q = np.diag([0.3 ** 2, 0.3**2, math.radians(1) ** 2])

I3 = np.eye(3)

def wrap(angle):
    """Keep an angle in [-pi, pi)."""
    return (angle + math.pi) % (2 * math.pi) - math.pi

class PoseEKF:
    def __init__(self, turn_sign=1):
        self.turn_sign = turn_sign
        self.x = None # [x, y, theta]
        self.P = None # covariance
        self.last_enc = None

    def predict(self, encL, encR):
        """Prediction from the wheel encoders. Call with every brick reply."""
        last, self.last_enc = self.last_enc, (encL, encR)
        if last is None or self.x is None:
            return

        # how far each wheel rolled and convert to distance and turn of the robot
        left = (encL - last[0]) / FULL_DEGREE * WHEEL_CIRCUMFERENCE
        right = (encR - last[1]) / FULL_DEGREE * WHEEL_CIRCUMFERENCE
        ds = (left + right) / 2.0
        dth = self.turn_sign * (right - left) / WHEEL_BASE

        # predicted state
        theta = self.x[2]
        self.x = self.x + np.array([ds*math.cos(theta),
                                    ds*math.sin(theta),
                                    dth])
        self.x[2] = wrap(self.x[2])

        # motion Jacobian
        F = np.array([[1, 0, -ds * math.sin(theta)],
                      [0, 1, ds*math.cos(theta)],
                      [0, 0, 1]])

        # covariance prediction
        self.P = F @ self.P @ F.T + Q

    def update(self, z):
        """Correction from the camera pose z = (x, y, theta). Skip it if the marker is hidden."""
        z = np.array(z, dtype=float)
        if self.x is None:
            self.x, self.P = z, R.copy()
            return
        if self.P is None:
            return

        y = z - self.x #innovation
        y[2] = wrap(y[2])
        K = self.P @ np.linalg.inv(self.P + R) # kalman gain
        self.x = self.x + K@y #corrected state
        self.x[2] = wrap(self.x[2])
        self.P = (I3 - K) @ self.P # corrected covariance

    def pose(self):
        """(x, y, theta), or None before the first camera pose."""
        return None if self.x is None else tuple(float(v) for v in self.x)

