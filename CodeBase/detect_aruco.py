import cv2

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)   # 5x5 family
parameters = cv2.aruco.DetectorParameters()
detector = cv2.aruco.ArucoDetector(dictionary, parameters)

cap = cv2.VideoCapture(0)          # 0 = receiver (drone camera)

while True:
    ok, frame = cap.read()
    if not ok:
        print("No frame")
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    corners, ids, rejected = detector.detectMarkers(gray)

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        print("Found marker IDs:", ids.flatten())

    cv2.imshow("ArUco detection", frame)
    if cv2.waitKey(1) == 27:       # Esc to quit
        break

cap.release()
cv2.destroyAllWindows()
