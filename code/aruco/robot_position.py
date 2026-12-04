"""


"""
import numpy as np
from workspace import get_homography, pixel_to_workspace

# robot marker ids
ROBOT1_ID = 0
ROBOT2_ID = 1


def get_robot_positions(corners, marker_ids, H):
    """
    Get robot marker centers in pixels and workspace coordinates (cm).
    """
    robot_positions = {}

    if marker_ids is None or H is None:
        return robot_positions

    for corner, marker_id in zip(corners, marker_ids):
        marker_id = int(np.asarray(marker_id).item())

        if marker_id in [ROBOT1_ID, ROBOT2_ID]:
            corner = corner.reshape(4, 2)

            center = corner.mean(axis=0)
            pixel_point = tuple(center)



            workspace_point = pixel_to_workspace(pixel_point, H)

            #orientation test
            # use the top edge of the marker to find its forward direction 
            top_left, top_right, bottom_right, bottom_left = corner
            front = (top_left + top_right) / 2
            # convert the front of the marker into workspace coordinates
            front_workspace = pixel_to_workspace(front, H)

            # direction from marker center to its center front, use to get theta
            dir_x = front_workspace[0] - workspace_point[0]
            dir_y = front_workspace[1] - workspace_point[1]

            # orientation in deg
            theta = np.degrees(np.arctan2(dir_y, dir_x))

            robot_positions[marker_id] = {
                "pixel": pixel_point,
                "workspace": workspace_point, 
                "theta": theta
            }

    return robot_positions