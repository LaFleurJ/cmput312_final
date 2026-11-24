"""
use the 4 corner markers to define the workspace
homography - https://docs.opencv.org/4.13.0/d9/dab/tutorial_homography.html
    for perspective removal
"""

# aruco marker ids
CORNER1_ID = 2 #top left
CORNER2_ID = 3 # top right
CORNER3_ID = 4 # bottom right
CORNER4_ID = 5 # bottom left

WORKSPACE_HEIGHT= 100 # cm
WORKSPACE_WIDTH = 100

import cv2
import numpy as np

def get_homography(corners, marker_ids):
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

        if marker_id in [CORNER1_ID, CORNER2_ID, CORNER3_ID, CORNER4_ID]:
            corner = corner.reshape(4, 2)
            center = corner.mean(axis=0)
            marker_centers[marker_id] = center

    # Need all 4 workspace markers
    if len(marker_centers) != 4:
        print(f"Only {len(marker_centers)} markers detected. ID: {list(marker_centers.keys())}")
        return None

    # camera pixel coordinates with the aruco markers
    src_points = np.float32([
        marker_centers[CORNER1_ID],
        marker_centers[CORNER2_ID],
        marker_centers[CORNER3_ID],
        marker_centers[CORNER4_ID]
    ])

    # Workspace coordinates in cm
    dst_points = np.float32([
        [0, 0], # corner 1
        [WORKSPACE_WIDTH, 0], # corner 2
        [WORKSPACE_WIDTH, WORKSPACE_HEIGHT], # corner 3
        [0, WORKSPACE_HEIGHT] # corner 4
    ])

    # https://docs.opencv.org/4.13.0/da/d54/group__imgproc__transform.html#ga20f62aa3235d869c9956436c870893ae:~:text=s)%20it%20accepts.-,%E2%97%86%C2%A0,getPerspectiveTransform()%20%5B2/2%5D,-Mat%20cv%3A%3AgetPerspectiveTransform
    # take image points, and the destination points and get the homography transform
    H = cv2.getPerspectiveTransform(src_points, dst_points)

    return H

def pixel_to_workspace(point, H):
    """
    Use for localization of the point of the robot using the homography matrix
    point(x,y) in img coord
    """
    # convert the point to matrix shape for open CV
    point = np.float32([[point]])

    # use homography matrix to conver point to real world coordinate
    workspace_point = cv2.perspectiveTransform(point, H)
    return tuple(workspace_point[0][0])


    
