"""

references:
https://towardsdev.com/aruco-marker-generation-and-detection-with-opencv-python-with-newer-updated-version-f801d7dcf211

"""


import cv2
import numpy as np

def main():

    # ArUco dictionary
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    parameters = cv2.aruco.DetectorParameters()
    detector = cv2.aruco.ArucoDetector(dictionary, parameters)

    cap = cv2.VideoCapture(0)

    if not cap.isOpened():
        print("Could not open camera")
        exit()

    while True:
        ret, frame = cap.read()

        if not ret:
            break

        # Detect ArUco markers
        corners, marker_ids, rejected = detector.detectMarkers(frame)

        if marker_ids is not None:
            for corner, marker_id in zip(corners, marker_ids):

                # Draw marker corners 
                cv2.polylines(frame, [corner.astype(np.int32)], True, (0, 255, 255), 2, cv2.LINE_AA)

                corner = corner.reshape(4, 2)
                corner = corner.astype(int)
                # extracting the corner of marker
                top_right, top_left, bottom_right, bottom_left = corner

                # Display marker ID
                cv2.putText(frame,f"ID: {marker_id[0]}",tuple(corner[0]),cv2.FONT_HERSHEY_PLAIN,1.3,(255, 0, 255),2)

                # Calculate marker centre
                center_x = int(corner[:, 0].mean())
                center_y = int(corner[:, 1].mean())

                cv2.circle(frame, (center_x, center_y), 5, (0, 0, 255), -1)

        cv2.imshow("ArUco Detection", frame)

        if cv2.waitKey(1) & 0xFF == ord('q'):
            break

    cap.release()
    cv2.destroyAllWindows()

if __name__ == "__main__":
    main()