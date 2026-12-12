#!/usr/bin/env python3

from config import *

import socket
import sys

class Server:
    def __init__(self, host, port):
        self.serversocket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        print("Setting up Server\nAddress: " + host + "\nPort: " + str(port))

        self.serversocket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.serversocket.bind((host, port))
        self.serversocket.listen(5)
        print("Waiting for the brick to connect...")
        self.cs, addr = self.serversocket.accept()
        self.cs.settimeout(REPLY_TIMEOUT_S)     # don't wait forever for a reply
        print ("Connected to: " + str(addr))

    def sendCommand(self, *parts):
        """
        Send "NAME,a,b" and wait for the brick's reply.
        Returns the reply as a dictionary, e.g. {"status": "DONE", "encL": 221, "encR": 613, "sonar": 12.3}
        """
        msg = ",".join(str(p) for p in parts)
        self.cs.send(msg.encode("UTF-8"))
        try:
            reply = self.cs.recv(128).decode("UTF-8")
        except socket.timeout:
            raise RuntimeError("Brick does not reply to " + msg)
        if reply == "":
            raise RuntimeError("Brick disconnected")
        return self.parseReply(reply)

    @staticmethod
    def parseReply(reply):
        p = reply.strip().split(",")
        return {
            "status": p[0],
            "encL": int(p[1]),
            "encR": int(p[2]),
            "sonar": float(p[3])        # cm straight ahead of the ultrasonic
        }

    def sendMove(self, turn_deg, drive_cm):
        """Turn in place, then drive straight. Returns when the robot has stopped."""
        return self.sendCommand("MOVE", "%.1f" %turn_deg, "%.1f" % drive_cm)

    def sendSpeeds(self, left, right):
        """Wheel speeds in deg/s until the next command"""
        return self.sendCommand("SPEED", int(left), int(right))

    def sendStop(self):
        return self.sendCommand("STOP")

    def sendStatus(self):
        """Do nothing, just get the encoders"""
        return self.sendCommand("STATUS")

    def sendGrab(self):
        """Close the arm. Returns when it has closed."""
        return self.sendCommand("GRAB")

    def sendRelease(self):
        """Open the arm"""
        return self.sendCommand("RELEASE")

    def sendArm(self, angle, speed):
        """Move the arm to angle (deg, measured from the release position) at speed (deg/s).
        Returns when it has stopped."""
        return self.sendCommand("ARM", "%.0f" % angle, "%.0f" % speed)
    
    def sendSound(self, sound):
        """Play a sound on the brick."""
        return self.sendCommand(sound)
    
    def sendTermination(self):
        """Tell the brick to quit. The only message without a reply"""
        try:
            self.cs.send("EXIT".encode("UTF-8"))
        except OSError:
            pass
        finally:
            self.cs.close()
            self.serversocket.close()

HELP = """Commands:
  m <turn_deg> <drive_cm>   MOVE    e.g.  m 90 0   m 0 20   m 0 -10
  s                         STATUS  (prints the encoders and sonar)
  g                         GRAB    (close the arm)
  r                         RELEASE (open the arm)
  a <angle> <speed>         ARM     e.g.  a -600 250   a 0 200
  x                         STOP
  q                         quit"""

def main():
    ### for testing
    port = int(sys.argv[1]) if len(sys.argv) > 1 else DEFAULT_PORT
    server = Server(HOST, port)
    print(HELP)
    try:
        while True:
            parts = input("> ").split()
            if not parts:
                continue
            try:
                if parts[0] == "m":
                    print(server.sendMove(float(parts[1]), float(parts[2])))
                elif parts[0] == "s":
                    print(server.sendStatus())
                elif parts[0] == "g":
                    print(server.sendGrab())
                elif parts[0] == "r":
                    print(server.sendRelease())
                elif parts[0] == "a":
                    print(server.sendArm(float(parts[1]), float(parts[2])))
                elif parts[0] == "x":
                    print(server.sendStop())
                elif parts[0] == "q":
                    break
                else:
                    print(HELP)
            except (ValueError, IndexError):
                print("Bad command, e.g. m 90 0")

    finally:
        server.sendTermination()
        print("Server closed")


if __name__ == "__main__":
    main()
