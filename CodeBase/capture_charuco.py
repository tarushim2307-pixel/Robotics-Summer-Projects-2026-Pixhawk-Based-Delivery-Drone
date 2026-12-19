import cv2, os

# ---- YOUR BOARD ----
SQUARES_X = 7
SQUARES_Y = 9
SQUARE_LEN = 0.042
MARKER_LEN = 0.032
DICT = cv2.aruco.DICT_5X5_1000
# --------------------

dictionary = cv2.aruco.getPredefinedDictionary(DICT)
board = cv2.aruco.CharucoBoard((SQUARES_X, SQUARES_Y), SQUARE_LEN, MARKER_LEN, dictionary)

det_params = cv2.aruco.DetectorParameters()
det_params.adaptiveThreshWinSizeMin = 3
det_params.adaptiveThreshWinSizeMax = 53
det_params.adaptiveThreshWinSizeStep = 4
det_params.polygonalApproxAccuracyRate = 0.05

ch_params = cv2.aruco.CharucoParameters()
ch_params.tryRefineMarkers = True

detector = cv2.aruco.CharucoDetector(board, ch_params, det_params)
clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

os.makedirs("calib_images", exist_ok=True)
cap = cv2.VideoCapture(0)
count = 0

while True:
    ok, frame = cap.read()
    if not ok:
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)   # 1. convert to grayscale
    gray = cv2.GaussianBlur(gray, (3, 3), 0)         # 2. smooth analog noise
    gray = clahe.apply(gray)                         # 3. boost contrast

    ch_corners, ch_ids, m_corners, m_ids = detector.detectBoard(gray)

    show = frame.copy()
    n_markers = 0 if m_ids is None else len(m_ids)
    n_corners = 0
    if ch_corners is not None and ch_ids is not None and len(ch_corners) == len(ch_ids):
        n_corners = len(ch_ids)

    if n_markers > 0:
        cv2.aruco.drawDetectedMarkers(show, m_corners)
    for c in (ch_corners if n_corners > 0 else []):
        x, y = c.ravel()
        cv2.circle(show, (int(x), int(y)), 4, (0, 0, 255), -1)

    cv2.putText(show, f"markers: {n_markers}  corners: {n_corners}  saved: {count}",
                (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    cv2.imshow("ChArUco capture", show)

    key = cv2.waitKey(1)
    if key == ord('s') and n_corners >= 15:
        cv2.imwrite(f"calib_images/img_{count:02d}.png", frame)
        count += 1
        print("Saved", count)
    elif key == 27:
        break

cap.release()
cv2.destroyAllWindows()
