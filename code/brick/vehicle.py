#!/usr/bin/python3       
import math
import sys
import time

from ev3dev.ev3 import *
from robot_config import *

ARM_EXTRA_S = 1.0       # wait this much longer than an arm move should take (the claw can stall on the ball)

class Vehicle(object):
    def __init__(self, robot_id):
        cfg = ROBOTS[robot_id]
        self.robot_id = robot_id
        self.name = cfg["name"]
        self.marker_id = cfg["marker_id"]
        self.setup(cfg)

    def setup(self, cfg):
        self.mL = LargeMotor(cfg["left_port"])
        self.mR = LargeMotor(cfg["right_port"])
        self.mL.stop_action = 'hold'
        self.mR.stop_action = 'hold'
        try:
            self.mL.speed_regulation_enabled = 'on'
            self.mR.speed_regulation_enabled = 'on'
        except AttributeError:
            pass

        self.mA = MediumMotor(cfg["arm_port"])
        self.mA.stop_action = 'hold'        # keep the arm where we put it
        self.ultrasonic = UltrasonicSensor(cfg["ultrasonic_port"])

        # arm settings from robot_config.py
        self.arm_angle = cfg["arm_angle"]
        self.release_angle = cfg["release_angle"]
        self.arm_speed = cfg["arm_speed"]
        self.release_speed = cfg["release_speed"]
        self.arm_range_cm = cfg["arm_range_cm"]

    ##### Sensors #######
    def dist_to_ultrasonic(self):
        """Ultrasonic distance in cm (what's straight ahead)."""
        return self.ultrasonic.distance_centimeters

    def encoders(self):
        """Total wheel rotation in degrees since the program started"""
        return self.mL.position, self.mR.position

    ##### Driving behaviours ######
    def turn(self, angle_deg, speed=200):
        """
        Rotate in place by angle_deg.
        Each wheel travels an arc of radius WHEEL_BASE/2:
            arc = (WHEEL_BASE / 2) * angle_in_radians
        Left wheel backward, right wheel forward, so a POSITIVE angle should
        turn the robot LEFT (counter-clockwise from above).
        """
        wheel = dist_to_wheel_deg((WHEEL_BASE / 2.0) * math.radians(angle_deg))
        self.mL.run_to_rel_pos(position_sp=round(-wheel), speed_sp=round(speed))
        self.mR.run_to_rel_pos(position_sp=round(wheel), speed_sp=round(speed))
        self.wait()

    def drive(self, distance_cm, speed=200):
        """Drive straight, negative distance = backwards"""
        wheel = dist_to_wheel_deg(distance_cm)
        self.mL.run_to_rel_pos(position_sp=round(wheel), speed_sp=round(speed))
        self.mR.run_to_rel_pos(position_sp=round(wheel), speed_sp=round(speed))
        self.wait()

    def set_wheel_speeds(self, left_speed, right_speed):
        """Spin each wheel at deg/s until the next command"""
        self.mL.run_forever(speed_sp=round(left_speed))
        self.mR.run_forever(speed_sp=round(right_speed))

    ##### Arm (from main: vehicle_class-1.py / vehicle_class-2.py) #####
    def free_arm(self):
        """Let the arm go slack so it can be moved by hand (main: release_arm)."""
        self.mA.stop_action = 'coast'
        self.mA.stop()
        self.mA.stop_action = 'hold'

    def zero_arm(self):
        """Call with the arm in its release position: that becomes 0 (main: initialize_arm)."""
        self.mA.position = 0

    def move_arm(self, angle, speed):
        """
        Move the arm to an absolute angle, measured from the release position.
        Waits about as long as the move should take, so a stalled claw can't hang us.
        """
        travel_s = abs(angle - self.mA.position) / float(speed)
        self.mA.run_to_abs_pos(position_sp=round(angle), speed_sp=round(speed))
        self.mA.wait_while('running', timeout=int((travel_s + ARM_EXTRA_S) * 1000))

    def grab(self):
        self.move_arm(self.arm_angle, self.arm_speed)

    def release(self):
        self.move_arm(self.release_angle, self.release_speed)

    def ball_in_range(self):
        return self.dist_to_ultrasonic() <= self.arm_range_cm

    def grab_when_in_range(self, timeout_s=10):
        """
        Menu test (main's lab test without driving): hold a ball in front of the
        sonar; the arm closes once it is within arm_range_cm. True if it closed.
        """
        end = time.time() + timeout_s
        while time.time() < end:
            if self.ball_in_range():
                self.grab()
                return True
            time.sleep(0.05)
        return False

    ###### Helpers #####
    def wait(self):
        """Block until both wheels have finished their move"""
        self.mL.wait_while('running')
        self.mR.wait_while('running')

    def stop(self):
        self.mL.stop()
        self.mR.stop()

HELP = """Commands:
  t <deg>      turn in place               (t 90 -> should turn LEFT)
  d <cm>       drive straight              (d 20, d -10)
  v <l> <r>    wheel speeds deg/s for 1 s  (v 200 100)
  u            print ultrasonic distance
  e            print wheel encoders
  a            close the arm once a ball is held within arm range (10 s)
  c            close the arm (grab)
  o            open the arm (release)
  q            quit"""
def main():
    if len(sys.argv) > 1:
        robot_id = int(sys.argv[1])
    else:
        robot_id = int(input("Robot id (1 or 2): "))

    veh = Vehicle(robot_id)
    print("Robot %d: %s, marker %d" % (robot_id, veh.name, veh.marker_id))
    print(HELP)

    veh.free_arm()
    input("Move the arm to its RELEASE position by hand, then press Enter ")
    veh.zero_arm()

    try:
        while True:
            parts = input("> ").split()
            if not parts:
                continue
            c = parts[0]
            try:
                if c == "t":
                    veh.turn(float(parts[1]))
                elif c == "d":
                    veh.drive(float(parts[1]))
                elif c == "v":
                    veh.set_wheel_speeds(float(parts[1]), float(parts[2]))
                    time.sleep(1)
                    veh.stop()
                elif c == "u":
                    print("ultrasonic: %.1f cm" % veh.dist_to_ultrasonic())
                elif c == "e":
                    print("encoders: L=%d R=%d" % veh.encoders())
                elif c == "a":
                    print("closed" if veh.grab_when_in_range() else "nothing in range")
                elif c == "c":
                    veh.grab()
                elif c == "o":
                    veh.release()
                elif c == "q":
                    break
                else:
                    print(HELP)
            except (ValueError, IndexError):
                print("Bad command, e.g. [t 90] or [d 20]")
    finally:
        veh.stop()

if __name__ == "__main__":
    main()
