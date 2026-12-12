#!/usr/bin/python3
"""
Brick side of the laptop <-> brick connection.
Run on the brick: python3 client.py <robot_id>   (1 = box, 2 = claw)

Each message from the laptop is "NAME,arg1,arg2" and gets one reply,
"STATUS,encL,encR,sonar", where STATUS is DONE or ERR and sonar is in cm.

  MOVE,turn_deg,drive_cm   turn in place, then drive straight (blocking)
  SPEED,left,right         wheel speeds in deg/s until the next command
  STOP                     stop the wheels
  STATUS                   just reply
  GRAB / RELEASE           close / open the arm (blocking)
  ARM,angle,speed          move the arm to angle (deg from release) at speed (deg/s)
  READY, START, GIVEUP     play a sound
  WIN, LOSE, TIE           stop and play a sound
  EXIT                     quit (no reply)
"""

import socket
import sys
import os

from robot_config import *
from vehicle import *
# sounds.py is one folder up
sys.path.append(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import sounds

# if the laptop sends nothing for this long, stop the wheels
WATCHDOG_S = 0.4

class Client:
    def __init__(self, host, port):
        print("Setting up client\nAddress: " + host + "\nPort: " + str(port))
        self.s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.s.connect((host, port))
        self.s.settimeout(WATCHDOG_S)

    def pollData(self):
        """
        Wait for one message from the laptop
        Returns the message, None if nothing arrived within WATCHDOG_S,
        or "" if the laptop disconnects.
        """
        try:
            return self.s.recv(128).decode("UTF-8")
        except socket.timeout:
            return None

    def send(self, text):
        self.s.send(text.encode("UTF-8"))

    def close(self):
        self.s.close()

def handle(veh: Vehicle, parts):
    """Run one command. Returns the status word for the reply"""
    name = parts[0]

    if name == "MOVE":
        turn_deg = float(parts[1])
        drive_cm = float(parts[2])
        if abs(turn_deg) >= 1:
            veh.turn(turn_deg)
        if abs(drive_cm) >= 0.5:
            veh.drive(drive_cm)
    elif name == "SPEED":
        veh.set_wheel_speeds(float(parts[1]), float(parts[2]))
    elif name == "STOP":
        veh.stop()
    elif name == "STATUS":
        pass
    elif name == "GRAB":
        veh.grab()
        sounds.capture()
    elif name == "RELEASE":
        veh.release()
        sounds.delivery()
    elif name == "ARM":
        veh.move_arm(float(parts[1]), float(parts[2]))
    elif name == "READY":
        sounds.ready()
    elif name == "START":
        sounds.start()
    elif name == "GIVEUP":
        sounds.give_up()
    elif name == "WIN":
        veh.stop()
        sounds.win()
    elif name == "LOSE":
        veh.stop()
        sounds.lose()
    elif name == "TIE":
        veh.stop()
        sounds.tie()
    else:
        return "ERR"

    return "DONE"

def main():
    if len(sys.argv) > 1:
        robot_id = int(sys.argv[1])
    else:
        robot_id = int(input("Robot id (1 or 2): "))

    cfg = ROBOTS[robot_id]
    veh = Vehicle(robot_id)
    print("Robot %d: %s, marker %d" % (robot_id, cfg["name"], cfg["marker_id"]))

    veh.free_arm()
    input("Move the arm to its RELEASE position by hand, then press Enter ")
    veh.zero_arm()

    client = Client(cfg["laptop_ip"], cfg["laptop_port"])
    try:
        while True:
            message = client.pollData()
            if message is None:
                veh.stop()
                continue
            message = message.strip()
            if message == "" or message == "EXIT":
                break
            try:
                status = handle(veh, message.split(","))
            except (ValueError, IndexError):
                status = "ERR"

            encL, encR = veh.encoders()
            sonar = veh.dist_to_ultrasonic()
            client.send("%s,%d,%d,%.1f" % (status, encL, encR, sonar))
    finally:
        veh.stop()
        client.close()
        print("Client closed")

if __name__ == "__main__":
    main()
