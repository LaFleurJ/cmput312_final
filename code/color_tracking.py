#################################################################################################################################
### This file implements color specific sphere tracking. It can potentially be used for tracking recovery by object detection ###
#################################################################################################################################

#Requires refactoring. This is just a "proof of concept" implementation

import cv2
import numpy as np
import threading
import time

#####HSV Colour Ranges#################
#If the ball is red (0-10) or (170-180)
redLowMask = (0,50,50)
redHighMask = (10, 255, 255)

#If the ball is blue
blueLowMask = (100, 206, 0)
blueHighMask = (111, 255, 255)

#If the ball is orange
orangeLowMask = (5, 50, 50)
orangeHighMask = (20, 255, 255)

yellowLowMask = (22, 116, 101)
yellowHighMask = (35, 255, 255)

#If the ball is green
greenLowMask= (90, 50, 50)
greenHighMask= (150, 255, 255)
########################################

class Tracker:

    def __init__(self, pointColor, goalColor):
        self.point = (0,0,0)
        self.goal = (0,0,0)
        self.point_visible = False # whether the point was detected in the latest frame
        self.goal_visible = False # whether the goal was detected in the latest frame
        self.frame = None # latest frame with the circles drawn, shown by show()
        self.frame_count = 0 # number of frames processed, to tell when a reading is new
        thread = threading.Thread(target=self.TrackerThread, args=(pointColor, goalColor), daemon=True)
        thread.start()

    def TrackerThread(self, pointColor, goalColor):
        print("Tracker Started")
        # Get the camera
        vc = cv2.VideoCapture(0) 
        # if using firewire, 
        # vc = cv2.VideoCapture(0, cv2.CAP_DC1394)
        if vc.isOpened(): # try to get the first frame
            rval, frame = vc.read()
        else:
            rval = False
        while rval:
            # Handle current frame
            rval, frame = vc.read()
            circlesPoint = self.GetLocation(frame, pointColor)
            circlesGoal = self.GetLocation(frame, goalColor)
            self.DrawCircles(frame, circlesPoint, (255, 0, 0))
            self.DrawCircles(frame, circlesGoal, (0, 0, 255))
            self.DrawLabel(frame, "end effector", circlesPoint, 50, (255, 0, 0))
            self.DrawLabel(frame, "target", circlesGoal, 100, (0, 0, 255))

            if circlesPoint is not None:
                self.point = circlesPoint[0]
            
            if circlesGoal is not None:
                self.goal = circlesGoal[0]
            self.point_visible = circlesPoint is not None
            self.goal_visible = circlesGoal is not None

            # macOS only allows opencv windows on the main thread, so the frame is
            # stored here and drawn by show() instead
            self.frame = frame
            self.frame_count += 1

        vc.release()
        print("Tracker Ended")

    # Shows the latest image with the detected circles drawn. Must be called from the main thread.
    def show(self):
        if self.frame is not None:
            cv2.imshow("Result", self.frame)
        cv2.waitKey(1)

    # Sleeps for the given number of seconds while keeping the window updated
    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.show()
            time.sleep(0.01)

    def GetLocation(self, frame, color):
        # Uncomment for gaussian blur
        #blurred = cv2.GaussianBlur(frame, (11, 11), 0)
        blurred = cv2.medianBlur(frame,11)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        if color == 'r':
            # Red Tracking
            mask = cv2.inRange(hsv, redLowMask, redHighMask)
        if color == 'o':
            # Orange Tracking
            mask = cv2.inRange(hsv, orangeLowMask, orangeHighMask)
        if color == 'b':
            # Blue Tracking
            mask = cv2.inRange(hsv, blueLowMask, blueHighMask)
        if color == 'g':
            # Green Tracking
            mask = cv2.inRange(hsv, greenLowMask, greenHighMask)
        if color == 'y':
            mask = cv2.inRange(hsv, yellowLowMask, yellowHighMask)
        # Perform erosion and dilation in the image (in 11x11 pixels squares) in order to reduce the "blips" on the mask
        mask = cv2.erode(mask, np.ones((11, 11),np.uint8), iterations=2)
        mask = cv2.dilate(mask, np.ones((11, 11),np.uint8), iterations=5)
        # Mask the blurred image so that we only consider the areas with the desired colour
        masked_blurred = cv2.bitwise_and(blurred,blurred, mask= mask)
        # masked_blurred = cv2.bitwise_and(frame,frame, mask= mask)
        # Convert the masked image to gray scale (Required by HoughCircles routine)
        result = cv2.cvtColor(masked_blurred, cv2.COLOR_BGR2GRAY)
        # Detect circles in the image using Canny edge and Hough transform
        circles = cv2.HoughCircles(result, cv2.HOUGH_GRADIENT, 1.5, 300, param1=100, param2=20, minRadius=5, maxRadius=200)
        return circles
            
    # Writes the position of the first detected circle (in pixels) at the top of the frame
    def DrawLabel(self, frame, name, circles, y, color):
        if circles is None:
            text = name + ": not detected"
        else:
            u, v, r = circles[0][0]
            text = name + ": (%d, %d)" % (u, v)
        cv2.putText(frame, text, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 1.2, color, 3)

    def DrawCircles(self, frame, circles, dotColor):
        # ensure at least some circles were found
        if circles is not None:
            # convert the (x, y) coordinates and radius of the circles to integers
            circles = np.round(circles[0, :]).astype("int")
            # loop over the (x, y) coordinates and radius of the circles
            for (x, y, r) in circles:
                #print("Circle: " + "("+str(x)+","+str(y)+")")
                # draw the circle in the output image, then draw a rectangle corresponding to the center of the circle
                # The circles and rectangles are drawn on the original image.
                cv2.circle(frame, (x, y), r, (0, 255, 0), 4)
                cv2.rectangle(frame, (x - 5, y - 5), (x + 5, y + 5), dotColor, -1)
        
            
        

if __name__ == "__main__":
    # example
    print("Tracker Setup")
    tracker = Tracker('y', 'b')
    print("Moving on")
    while True:
        print("Point is at: "+str(tracker.point))
        print("Goal is at: "+str(tracker.goal))
        tracker.wait(2)
