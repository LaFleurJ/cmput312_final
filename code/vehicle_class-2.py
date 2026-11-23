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
#TODO: Check final proj vehicles measures
#Wheel
WHEEL_DIAMETER = 5.5 #cm
WHEEL_BASE = 12 #cm
WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER * math.pi
FULL_DEGREE = 360 # degrees

# arm - need to check these for each design
ARM_RANGE = 11
ARM_OPEN_ANGLE = 0
ARM_CLOSE_ANGLE = -600

#aruco 
MARKER_ID = 1

class Vehicle2:
    """
    Vehicle two is the one with the claw arm
    """
    def __init__(self):
        """Initialize the differential-drive robot"""
        self.setup_motors()
        # for collection
        self.setup_ultrasonic()
        self.arm_range = ARM_RANGE
        self.arm_closed = False
        
        self.start_left = 0 
        self.start_right = 0
        self.marker_id = MARKER_ID

    def setup_motors(self):
        """Attach the left/right large motors to appropriate ports"""
        self.mL = LargeMotor(OUTPUT_A); self.mL.stop_action = 'hold'
        self.mR = LargeMotor(OUTPUT_B); self.mR.stop_action = 'hold'
        #medium motor for arm
        self.mA = MediumMotor(OUTPUT_C); self.mA.stop_action = 'coast'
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

    def zero_encoders(self):
        """
        Record the current motor positions as the starting measures for the next encoder calculation
        """
        self.start_left = self.mL.position   # degrees
        self.start_right = self.mR.position  # degrees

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

    def set_wheel_speeds(self, left_speed, right_speed):
        """
        run forever would probably work best with visual servoing - which can update speeds
        """
        self.mL.run_forever(speed_sp=round(left_speed))
        self.mR.run_forever(speed_sp=round(right_speed))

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

    def move_arm(self, angle_deg=0, speed=100):
        """
        Move the arm to a specific angle
        """
        self.mA.run_to_abs_pos(position_sp=round(angle_deg), speed_sp=round(speed))
        self.mA.wait_while('running')

    def initialize_arm(self):
        """
        Set the current arm position as the open position.
        """
        self.mA.position = 0
        self.arm_closed = False
        self.mA.stop_action = 'hold'

    def close_arm(self):
        if not self.arm_closed:
            self.move_arm(angle_deg=ARM_CLOSE_ANGLE, speed=250)
            self.arm_closed = True

    def close_arm_if_in_range(self):
        """
        Close the arm if an object is within the collection range.
        Return True if closure was triggered.
        """
        distance = self.ultrasonic.distance_centimeters

        if distance <= self.arm_range:
            self.close_arm()
            return True

        return False
    
    def open_arm(self):
        """Open the collection arm."""
        self.move_arm(angle_deg=ARM_OPEN_ANGLE, speed=200)
        self.arm_closed = False

    def release_arm(self):
        """Release the arm motor so it can be moved manually."""
        self.mA.stop_action = 'coast'
        self.mA.stop()

def main():
    veh = Vehicle2()
    try:
        veh.release_arm()
        print("Position the robot with its arms OPEN.")
        input("Press Enter when ready to start ")
        veh.initialize_arm()

        #testin fstuff for when in lab
        start_time = time.time()
        veh.set_wheel_speeds(150, 150)
        while time.time() - start_time < 5:
            distance = veh.ultrasonic.distance_centimeters
            print("Distance:", distance, "cm")

            if distance <= veh.arm_range:
                veh.stop()
                veh.close_arm()
                print("Arm closed")
                break

            time.sleep(0.05)

    finally:
        veh.stop()
        veh.open_arm()

if __name__ == "__main__":
    main()
