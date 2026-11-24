#!/usr/bin/python3       
import math
import sys
import time

from ev3dev.ev3 import *
from robot_config import *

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
        self.ultrasonic = UltrasonicSensor(cfg["ultrasonic_port"])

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
  q            quit"""
def main():
    if len(sys.argv) > 1:
        robot_id = int(sys.argv[1])
    else:
        robot_id = int(input("Robot id (1 or 2): "))

    veh = Vehicle(robot_id)
    print("Robot %d: %s, marker %d" % (robot_id, veh.name, veh.marker_id))
    print(HELP)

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
                elif c == "q":
                    break;
                else:
                    print(HELP)
            except (ValueError, IndexError):
                print("Bad command, e.g. [t 90] or [d 20]")
    finally:
        veh.stop()

if __name__ == "__main__":
    main()
