import cv2

# Test camera indices (0, 1, 2, etc.) to find your iPhone
for index in range(5):
  cap = cv2.VideoCapture(index)
  if cap.isOpened():
    print(f'Camera index {index} is available')
    ret, frame = cap.read()
    if ret:
      # Optional: show a preview to confirm it's the iPhone
      cv2.imshow(f'Index {index}', frame)
      cv2.waitKey(1000)
      cv2.destroyAllWindows()
    cap.release()
