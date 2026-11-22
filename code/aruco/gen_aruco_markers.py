"""
https://docs.opencv.org/4.13.0/d5/dae/tutorial_aruco_detection.html
https://pyimagesearch.com/2020/12/14/generating-aruco-markers-with-opencv-and-python/
"""


import cv2
import os

aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
output_dir = os.path.join(os.path.dirname(__file__), "../../media/aruco")
os.makedirs(output_dir, exist_ok=True)


# Generate 6 unique markers
# 2 vehicles (1 - v1, 2- v2)
# 4 corners
for marker_id in range(6):
    marker = cv2.aruco.generateImageMarker(aruco_dict, marker_id, 400)
    cv2.imwrite(f"{output_dir}/aruco_{marker_id+1}-2.png", marker)

print("Markers generated!")
