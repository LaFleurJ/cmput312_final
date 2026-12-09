#!/usr/bin/env python3

from config import *

import math
import threading
import time
 
import cv2
import numpy as np

ROBOT_IDS = [robot["marker_id"] for robot in ROBOTS.values()]
BALL_MARGIN_CM = 5
FONT = cv2.FONT_HERSHEY_SIMPLEX
POSE_MAX_AGE_FRAMES = 2  # smaller than the controller's newframes (3)
STALE_S = 0.5            # camera frozen during this time
# target cross colours (OpenCV colours are BGR); both stand out on a neon pink ball
BALL_TARGET_COLOUR = (0, 255, 255)   # yellow: the ball being collected
POINT_TARGET_COLOUR = (0, 255, 0)    # green: a point to drive to (line-up point, basket, home)
def pixel_to_workspace(point, H):
    """
    Use for localization of the point of the robot using the homography matrix
    point(x,y) in img coord
    """
    x, y = cv2.perspectiveTransform(np.float32([[point]]), H)[0][0]
    return float(x), float(y)

def get_homography(corners, marker_ids, corner_markers=CORNER_MARKERS):
    """
    find the markers, get their centers 
    use the coordiantes real world with the workspace size we intend 

    return H the homography matrix
    """
    if marker_ids is None:
        print("Markers not detected.")
        return None
    marker_centers = {}

    for corner, marker_id in zip(corners, marker_ids):
        marker_id = int(np.asarray(marker_id).item())
        if marker_id in corner_markers:
            marker_centers[marker_id] = corner.reshape(4, 2).mean(axis=0)

    # Need all 4 workspace markers
    if len(marker_centers) != len(corner_markers):
        return None

    ids = sorted(corner_markers)
    # camera pixel coordinates with the aruco markers
    src = np.float32([marker_centers[i] for i in ids])

    # Workspace coordinates in cm
    dest = np.float32([corner_markers[i] for i in ids])

    # take image points, and the destination points and get the homography transform
    H = cv2.getPerspectiveTransform(src, dest)

    return H

def get_robot_positions(corners, marker_ids, H):
    """
    Get robot marker centers in pixels and workspace coordinates (cm).
    """
    robot_positions = {}

    if marker_ids is None or H is None:
        return robot_positions

    for corner, marker_id in zip(corners, marker_ids):
        marker_id = int(np.asarray(marker_id).item())
        if marker_id not in ROBOT_IDS:
            continue
        corner = corner.reshape(4, 2)
        top_left, top_right, _, _ = corner
        cx, cy = pixel_to_workspace(corner.mean(axis=0), H)
        fx, fy = pixel_to_workspace((top_left + top_right) / 2, H)
        robot_positions[marker_id] = (cx, cy, math.atan2(fy - cy, fx - cx))
    return robot_positions

def cluster_target(centre, size, near):
    """
    Where to aim at a cluster of radius `size` cm: CLUSTER_DEPTH_CM in from its edge,
    on the side facing `near` (the robot).
    """
    dx, dy = near[0] - centre[0], near[1] - centre[1]
    n = math.hypot(dx, dy)
    if n == 0:
        return centre
    offset = max(0.0, size - CLUSTER_DEPTH_CM)     # from the centre, toward the robot
    step = min(offset, n)                           # never past the robot
    return centre[0] + dx / n * step, centre[1] + dy / n * step

class Vision:
    def __init__(self, source=CAMERA_SOURCE, start=True):
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, ARUCO_DICT))
        self.detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        self.H = None          # pixels -> cm
        self.H_inv = None      # cm -> pixels
        self.H_raised = None       # raised plane pixels -> cm
        self.H_raised_inv = None   # cm -> raised plane pixels
        self._robots = {}      # marker_id -> (pose, frame number it was seen in)
        self._balls = []       # [((x, y), size), ...] in cm; size = cluster radius, None for one ball
        self._balls_pixels = []  # [(u, v, r), ...] for drawing
        self.target = None     # (x, y) cm the robot is driving to, drawn as a cross; None = none
        self.target_name = None  # "ball" (yellow cross), or "line-up", "basket", "home" (green)
        self.frame = None
        self.frame_count = 0
        self.last_frame_time = 0.0
        if start:
            threading.Thread(target=self._loop, args=(source,), daemon=True).start()

    def _loop(self, source):
        """Camera thread: read forever, reconnect if the camera drops"""
        while True:
            vc = cv2.VideoCapture(source)
            if not vc.isOpened():
                print("Vision: could not open camera %r, retrying..." % (source,))
                time.sleep(1)
                continue
            if isinstance(source, int):
                # a camera on this laptop: ask for 4:3 (16:9 crops the sensor). A stream
                # from camera_server.py already has its size, set there.
                vc.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
                vc.set(cv2.CAP_PROP_FRAME_HEIGHT, 1440)
                print("Vision: camera %dx%d" % (vc.get(cv2.CAP_PROP_FRAME_WIDTH),
                                                vc.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            while True:
                ok, frame = vc.read()
                if not ok or frame is None:
                    break
                self.process(frame)
            vc.release()
            print("Vision: camera stopped, reconnecting...")
            time.sleep(0.5)

    def process(self, frame):
        n = self.frame_count + 1
        corners, ids, _ = self.detector.detectMarkers(frame)

        if self.H is None:
            H = get_homography(corners, ids)
            if H is not None:
                self.H_inv = np.linalg.inv(H)
                self.H = H
                print("Vision: workspace caliberated")
        # calibrate the raised plane (markers 6-9, at the robot marker's height) for robot localization
        if self.H_raised is None:
            H_raised = get_homography(corners, ids, RAISED_MARKERS)
            if H_raised is not None:
                self.H_raised_inv = np.linalg.inv(H_raised)
                self.H_raised = H_raised
                print("Vision: raised plane calibrated")

        if self.H is not None and self.H_raised is not None:
            robots = dict(self._robots)
            # robot markers are on the raised plane, balls stay on the floor plane (self.H)
            for marker_id, pose in get_robot_positions(corners, ids, self.H_raised).items():
                robots[marker_id] = (pose, n)
            self._robots = robots
            self._find_balls(frame)

        self._draw(frame, corners, ids, n)
        self.frame = frame
        self.last_frame_time = time.time()
        self.frame_count = n

    def _find_balls(self, frame):
        """HSV threshold -> blobs -> centres in cm."""
        hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array(BALL_HSV_LOW), np.array(BALL_HSV_HIGH))
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        balls, pixels = [], []
        for c in contours:
            (u, v), r = cv2.minEnclosingCircle(c)
            if not BALL_MIN_PX <= r <= BALL_MAX_PX:
                continue
            x, y = pixel_to_workspace((u, v), self.H)
            if (-BALL_MARGIN_CM <= x <= WORKSPACE_WIDTH + BALL_MARGIN_CM
                and -BALL_MARGIN_CM <= y <= WORKSPACE_HEIGHT + BALL_MARGIN_CM):
                size = None
                if r >= CLUSTER_MIN_PX:
                    # several balls touching: its radius in cm, from a circle with the same area
                    r_area = math.sqrt(cv2.contourArea(c) / math.pi)
                    ex, ey = pixel_to_workspace((u + r_area, v), self.H)
                    size = math.hypot(ex - x, ey - y)
                balls.append(((x, y), size))
                pixels.append((u, v, r))
        self._balls, self._balls_pixels = balls, pixels

    def _draw(self, frame, corners, ids, n):
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        if self.H is None:
            cv2.putText(frame, "Waiting for all corner markers", (20, 40), FONT, 1.0, (0, 0, 255), 2)
            return
        for u, v, r in self._balls_pixels:
            cv2.circle(frame, (int(u), int(v)), int(r), (0, 255, 0), 2)
            cv2.putText(frame, "r=%.0f" % r, (int(u + r) + 5, int(v)), FONT, 0.5, (0, 255, 0), 1)
        for marker_id, ((x, y, th), seen) in self._robots.items():
            if n - seen > POSE_MAX_AGE_FRAMES:
                continue
            start = self.world_to_pixels(x, y, True)
            tip = self.world_to_pixels(x + 10 * math.cos(th), y + 10 * math.sin(th), True)
            cv2.arrowedLine(frame, start, tip, (255, 0, 0), 2)
            cv2.putText(frame, "id %d (%.0f, %.0f) %.0f deg" % (marker_id, x, y, math.degrees(th)), 
                        (start[0] + 10, start[1] - 10), FONT, 0.6, (255, 0, 0), 2)
        if self.target is not None:
            # what the robot is driving to: yellow = the ball, green = a point; labelled
            colour = BALL_TARGET_COLOUR if self.target_name == "ball" else POINT_TARGET_COLOUR
            u, v = self.world_to_pixels(*self.target)
            cv2.drawMarker(frame, (u, v), colour, cv2.MARKER_CROSS, 30, 3)
            if self.target_name:
                cv2.putText(frame, self.target_name, (u + 18, v - 18), FONT, 0.6, colour, 2)

    def world_to_pixels(self, x, y, raised=False):
        if raised:
            H_inv = self.H_raised_inv
        else:
            H_inv = self.H_inv
        u, v = cv2.perspectiveTransform(np.float32([[[x, y]]]), H_inv)[0][0]
        return int(round(u)), int(round(v))

    def ready(self):
        return self.H is not None and self.H_raised is not None

    def fresh(self):
        """False if the camera has frozen."""
        return time.time() - self.last_frame_time < STALE_S

    def robot_pose(self, marker_id):
        """(x, y, theta), or None if the marker isn't visible right now."""
        entry = self._robots.get(marker_id)
        if entry is None or not self.fresh():
            return None
        if self.frame_count - entry[1] > POSE_MAX_AGE_FRAMES:
            return None
        return entry[0]

    def balls(self, near=None):
        """
        [(x, y), ...] in cm from the latest frame. Touching balls make one blob (a
        cluster) whose centre can't be reached; with near = the robot's (x, y), a
        cluster gives the point CLUSTER_DEPTH_CM in from its edge facing the robot instead.
        """
        if not self.fresh():
            return []
        found = self._balls
        if near is None:
            return [centre for centre, size in found]
        return [centre if size is None else cluster_target(centre, size, near)
                for centre, size in found]

    def wait_for_new_frames(self, count, timeout=2.0):
        """Lab 3's NEW_FRAMES wait. False if the camera didn't deliver in time."""
        start, end = self.frame_count, time.time() + timeout
        while self.frame_count < start + count:
            if time.time() > end:
                return False
            time.sleep(0.01)
        return True

    def show(self):
        """Main thread only. Returns the key pressed."""
        if self.frame is not None:
            cv2.imshow("Vision", self.frame)
        return cv2.waitKey(1) & 0xFF

    def wait(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.show()
            time.sleep(0.01)

def main():
    vision = Vision()
    print("Press q in the camera window to quit")
    last_print = 0
    while vision.show() != ord("q"):
        if time.time() - last_print > 1:
            last_print = time.time()
            if not vision.ready():
                print("waiting for the corner markers...")
            else:
                for marker_id in ROBOT_IDS:
                    pose = vision.robot_pose(marker_id)
                    if pose is not None:
                        print("robot marker %d: x=%.1f y=%.1f theta=%.0f deg"
                              % (marker_id, pose[0], pose[1], math.degrees(pose[2])))
                print("balls:", ["(%.1f, %.1f)" % b for b in vision.balls()])
        time.sleep(0.03)
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()
