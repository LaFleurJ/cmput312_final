"""
test idea for in lab:

place the workspace ArUco markers in corners
then put the robots/aruco for them somewhere in the workspace
prints the location in the physical and img coordinates
"""


import cv2
import numpy as np
from workspace import get_homography, pixel_to_workspace

# robot marker ids
ROBOT1_ID = 0
ROBOT2_ID = 1

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(dictionary, parameters)


def get_robot_positions(corners, marker_ids, H):
    """
    Get robot marker centers in pixels and workspace coordinates (cm).
    """
    robot_positions = {}

    if marker_ids is None or H is None:
        return robot_positions

    for corner, marker_id in zip(corners, marker_ids):
        marker_id = int(marker_id[0])

        if marker_id in [ROBOT1_ID, ROBOT2_ID]:
            corner = corner.reshape(4, 2)

            center = corner.mean(axis=0)
            pixel_point = tuple(center)

            workspace_point = pixel_to_workspace(pixel_point, H)

            robot_positions[marker_id] = {
                "pixel": pixel_point,
                "workspace": workspace_point
            }

    return robot_positions


def main():
    cap = cv2.VideoCapture(0)

    if not cap.isOpened():
        print("Could not open camera")
        return

    try:
        while True:
            ret, frame = cap.read()

            if not ret:
                break

            corners, marker_ids, rejected = detector.detectMarkers(frame)

            H = get_homography(corners, marker_ids)

            if H is not None:
                positions = get_robot_positions(corners, marker_ids, H)

                for marker_id, position in positions.items():
                    pixel_x, pixel_y = position["pixel"]
                    x_cm, y_cm = position["workspace"]

                    print(
                        f"Robot {marker_id}: "
                        f"pixel=({pixel_x:.1f}, {pixel_y:.1f}), "
                        f"workspace=({x_cm:.1f}, {y_cm:.1f}) cm"
                    )

                    cv2.circle(frame,(int(pixel_x), int(pixel_y)), 5,(0, 0, 255), -1)

                    cv2.putText(frame,f"Robot {marker_id}: ({x_cm:.1f}, {y_cm:.1f}) cm",(int(pixel_x), int(pixel_y) - 15),cv2.FONT_HERSHEY_PLAIN,1.2, (255, 0, 255),2)

            cv2.imshow("Robot Localization Test", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
