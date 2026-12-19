import cv2                      # load OpenCV

cap = cv2.VideoCapture(0)       # 0 = your Mac's built-in camera

while True:
    ok, frame = cap.read()      # grab one picture
    if not ok:
        print("Could not read from camera")
        break
    cv2.imshow("My camera", frame)      # show it in a window
    if cv2.waitKey(1) == 27:            # press Esc to quit
        break

cap.release()
cv2.destroyAllWindows()
