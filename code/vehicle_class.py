#!/usr/bin/env python3
from ev3dev.ev3 import *
import time
import math

"""
References: 
- https://ev3dev-lang.readthedocs.io/projects/python-ev3dev/en/stable/sensors.html#ev3dev2.sensor.lego.GyroSensor.reset
- https://medium.com/@nahmed3536/wheel-odometry-model-for-differential-drive-robotics-91b85a012299
- https://ev3dev-lang.readthedocs.io/projects/python-ev3dev/en/stable/sensors.html
"""

WHEEL_DIAMETER = 5.5 #cm
# wheels 3 cm thick, distance across is 3cm -> halfway 1.5 so 
# wheel distance for base is 13 - 1.5*2 = 10cm
WHEEL_BASE = 10.5 #cm
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi
FULL_DEGREE = 360 # degrees
SPEEDS = [200, 400, 700]
TRIALS = 3

class Vehicle:
    def __init__(self):
        """Initialize the differential-drive robot"""
        self.setup_motors()
        #self.setup_gyro()
        self.setup_ultrasonic()
        self.start_left = 0   # degrees, tacho count at last zero_encoders()
        self.start_right = 0

    def setup_motors(self):
        """Attach the left/right large motors to appropriate ports"""
        self.mL = LargeMotor(OUTPUT_C); self.mL.stop_action = 'hold'
        self.mR = LargeMotor(OUTPUT_D); self.mR.stop_action = 'hold'
        #medium motor for arm
        self.mA = MediumMotor(OUTPUT_B); self.mA.stop_action = 'hold'
        try:
            self.mL.speed_regulation_enabled = 'on'
            self.mR.speed_regulation_enabled = 'on'
        except AttributeError:
            pass

    def setup_ultrasonic(self):
        """
        Attach the ultrasonic sensor on correct port
        """
        self.ultrasonic = UltrasonicSensor(INPUT_1)

    def setup_gyro(self):
        """
        Attach the gyro sensor on correct port, measured in degrees
        """
        self.gyro = GyroSensor(INPUT_2); self.gyro.mode = 'GYRO-ANG' # in degrees

    def zero_encoders(self):
        """
        Record the current motor positions as the starting measures for the next encoder calculation
        """
        self.start_left = self.mL.position   # degrees
        self.start_right = self.mR.position  # degrees

    def zero_gyro(self):
        """
        Reset the gyro angle to zero
        """
        self.gyro.mode = 'GYRO-RATE'
        self.gyro.mode = 'GYRO-ANG'
        time.sleep(0.05)

    def get_gyro_angle(self):
        """
        Return the robot's heading change since the last zero_gyro(), in degrees.
        """
        return self.gyro.angle # degrees

    def get_wheel_distance(self):
        """
        Return the arc length travelled in each wheel after the last zero_encoders()
        """
        left_arc = ((self.mL.position - self.start_left) / FULL_DEGREE) * WHEEL_CIRCUMFERENCE # cm -> arc length
        right_arc = ((self.mR.position - self.start_right) / FULL_DEGREE) * WHEEL_CIRCUMFERENCE
        return left_arc, right_arc

    def get_encoder_angle(self):
        """
        Return the encoder-estimated heading change in degree:
        theta = (d_R - d_L) / wheel_base
        """
        left_arc, right_arc = self.get_wheel_distance() #cm, cm
        angle = (right_arc - left_arc) / WHEEL_BASE # radians
        return math.degrees(angle)

    def get_straight_distance(self):
        """
        Return the encoder-estimated straight-line distance in cm:
        d = (d_R + d_L) / 2
        """
        left_arc, right_arc = self.get_wheel_distance()
        return (left_arc + right_arc) / 2

    def drive_straight(self, distance_cm=100, speed=250):
        """
        Command both wheels forward the same distance
        """
        angle = (distance_cm / WHEEL_CIRCUMFERENCE) * FULL_DEGREE # degrees
        self.mL.run_to_rel_pos(position_sp=round(angle), speed_sp=round(speed)) # degree, degree/s
        self.mR.run_to_rel_pos(position_sp=round(angle), speed_sp=round(speed)) # degree, degree/s
        self.wait()

    def turn(self, angle_deg=90, speed=250):
        """
        Rotate the robot in place by angle_deg (positive -> right, negative ->
        left)
        """
        arc = (WHEEL_BASE / 2) * math.radians(angle_deg) #cm
        wheel_rotation = (arc / WHEEL_CIRCUMFERENCE) * FULL_DEGREE # degrees
        self.mL.run_to_rel_pos(position_sp=round(-wheel_rotation), speed_sp=round(speed)) # degree, degree/s
        self.mR.run_to_rel_pos(position_sp=round(wheel_rotation), speed_sp=round(speed)) # degree, degree/s
        self.wait()

    def wait(self):
        """
        Block until both motors have finished their current motion.
        """
        self.mL.wait_while('running')
        self.mR.wait_while('running')

    def stop(self):
        """
        Stop both motors immediately.
        """
        self.mL.stop()
        self.mR.stop()

    def move_arm(self, angle_deg=90, speed=100):
        """
        Move the arm to a specific angle
        """
        self.mA.run_to_rel_pos(position_sp=round(angle_deg), speed_sp=round(speed)) # degree, degree/s
        self.mA.wait_while('running')

def main():
    veh = Vehicle()
    # move the arm up and down and then move straight 10 cm
    veh.move_arm(angle_deg=90, speed=100)
    veh.move_arm(angle_deg=-100, speed=100)
    veh.drive_straight(distance_cm=10, speed=250)

    veh.stop()

if __name__ == "__main__":
    main()
