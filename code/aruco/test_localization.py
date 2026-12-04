"""
test idea for in lab:

place the workspace ArUco markers in corners
then put the robots/aruco for them somewhere in the workspace
prints the location in the physical and img coordinates
"""


import cv2
import numpy as np
from workspace import get_homography, pixel_to_workspace
from robot_position import get_robot_positions

# robot marker ids
ROBOT1_ID = 0
ROBOT2_ID = 1

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(dictionary, parameters)

def main():
    # ssh tunnel get feed on ssh terminal then
    # use "http://localhost:8000/video" instead of 0
    cap = cv2.VideoCapture("http://localhost:8000/video")

    if not cap.isOpened():
        print("Could not open camera")
        return

    try:
        while True:
            ret, frame = cap.read()

            if not ret:
                break

            corners, marker_ids, rejected = detector.detectMarkers(frame)
            if marker_ids is not None:
                print("IDs:", marker_ids)
                print("Shape:", marker_ids.shape)
                print("Type:", type(marker_ids))
                cv2.aruco.drawDetectedMarkers(frame, corners, marker_ids)

            H = get_homography(corners, marker_ids)

            if H is not None:
                positions = get_robot_positions(corners, marker_ids, H)

                for marker_id, position in positions.items():
                    pixel_x, pixel_y = position["pixel"]
                    x_cm, y_cm = position["workspace"]
                    theta = position["theta"]

                    print(
                        f"Robot {marker_id}: "
                        f"pixel=({pixel_x:.1f}, {pixel_y:.1f}), "
                        f"workspace=({x_cm:.1f}, {y_cm:.1f}) cm, "
                        f"theta={theta:.1f} degrees"
                    )

                    cv2.circle(frame,(int(pixel_x), int(pixel_y)), 5,(0, 0, 255), -1)

                    cv2.putText(frame,f"Robot {marker_id}: ({x_cm:.1f}, {y_cm:.1f}) cm, {theta:.1f} deg",(int(pixel_x), int(pixel_y) - 15),cv2.FONT_HERSHEY_PLAIN,1.2, (255, 0, 255),2)

            cv2.imshow("Robot Localization Test", frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break

    finally:
        cap.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
