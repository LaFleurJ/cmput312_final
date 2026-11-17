#!/usr/bin/python3       
# RUN ON BRICK
"""
edits: 
add our prev move to angles function and imports needed
"""
import socket
import os
import time

from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_D

J1 = LargeMotor(OUTPUT_A)
J2 = LargeMotor(OUTPUT_D)

J1.polarity = LargeMotor.POLARITY_INVERSED


# This class handles the client side of communication. It has a set of predefined messages to send to the server as well as functionality to poll and decode data.
class Client:
    def __init__(self, host, port):
        # We need to use the ipv4 address that shows up in ipconfig in the computer for the USB. Ethernet adapter handling the connection to the EV3
        print("Setting up client\nAddress: " + host + "\nPort: " + str(port))
        self.s = socket.socket(socket.AF_INET, socket.SOCK_STREAM) 
        self.s.connect((host, port))                               
        
    # Block until a message from the server is received. When the message is received it will be decoded and returned as a string.
    # Output: UTF-8 decoded string containing the instructions from server.
    def pollData(self):
        print("Waiting for Data")
        data = self.s.recv(128).decode("UTF-8")
        print("Data Received")
        return data
    
    # Sends a message to the server letting it know that the movement of the motors was executed without any inconvenience.
    def sendDone(self):
        self.s.send("DONE".encode("UTF-8"))

    # Sends a message to the server letting it know that there was an isse during the execution of the movement (obstacle avoided) and that the initial jacobian should be recomputed (Visual servoing started from scratch)
    def sendReset(self):
        self.s.send("RESET".encode("UTF-8"))

def move_to_angles(theta1, theta2):
    """
    from prev lab
    """
    J1.run_to_abs_pos(
        position_sp=round(theta1),
        speed_sp=45,
        stop_action=LargeMotor.STOP_ACTION_HOLD
    )
    J2.run_to_abs_pos(
        position_sp=round(theta2),
        speed_sp=45,
        stop_action=LargeMotor.STOP_ACTION_HOLD
    )

    J1.wait_until_not_moving()
    J2.wait_until_not_moving()


def initialize_angles():
    """
    Initialize motor positions at the known starting configuration.
    """
    J1.position = 0
    J2.position = 0
    # Move away from the straight-arm singularity
    move_to_angles(0, 90)

    
if __name__ == "__main__":
    """
    # example:
    host = "192.168.0.2"
    port = 9999
    client = Client(host, port)
    i = 0
    while True:
        print(client.pollData())
        time.sleep(1)
        client.sendDone()
    """
    input("Put the arm straight along +x, then press Enter")
    initialize_angles()

    client = Client("169.254.205.115", 9999)  # example, may need updata for ip?

    while True:
        message = client.pollData()

        if message == "EXIT":
            break
        # received "theta1,theta2"
        theta1, theta2 = map(float, message.split(","))
        # use our previous lab's motor function
        move_to_angles(theta1, theta2)

        # tell server movement is complete
        client.sendDone()

    client.s.close()
