import cv2
import numpy as np

MARKER_SIZE = 0.29          # black square edge-to-edge in METRES (measure carefully!)
TARGET_ID = None

# ---- load calibration ----
calib = np.load("fisheye_calib.npz")
K, D = calib["K"], calib["D"]

# ---- marker detector ----
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
params = cv2.aruco.DetectorParameters()
params.adaptiveThreshWinSizeMin = 3
params.adaptiveThreshWinSizeMax = 53
params.adaptiveThreshWinSizeStep = 4
params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX   # more precise corners
detector = cv2.aruco.ArucoDetector(dictionary, params)
clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

# marker corners in its own frame (order: top-left, top-right, bottom-right, bottom-left)
h = MARKER_SIZE / 2
obj_pts = np.array([[-h,  h, 0],
                    [ h,  h, 0],
                    [ h, -h, 0],
                    [-h, -h, 0]], dtype=np.float64)

# points for drawing the 3D axes on the marker
axis = np.array([[0, 0, 0], [h, 0, 0], [0, h, 0], [0, 0, h]], dtype=np.float64).reshape(-1, 1, 3)

cap = cv2.VideoCapture(0)

while True:
    ok, frame = cap.read()
    if not ok:
        break

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    gray = clahe.apply(gray)
    corners, ids, _ = detector.detectMarkers(gray)

    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)

        for c, marker_id in zip(corners, ids.flatten()):
            if TARGET_ID is not None and marker_id != TARGET_ID:
                continue

            # 1. remove fisheye distortion from the 4 corner points
            undist = cv2.fisheye.undistortPoints(c.astype(np.float64), K, D, P=K)

            # 2. solve for the marker's 3D position
            ok_pnp, rvec, tvec = cv2.solvePnP(obj_pts, undist.reshape(-1, 2), K, None,
                                              flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok_pnp:
                continue

            X, Y, Z = tvec.ravel()
            dist = np.linalg.norm(tvec)

            # 3. draw axes (red = X right, green = Y, blue = Z out of marker)
            pts, _ = cv2.fisheye.projectPoints(axis, rvec, tvec, K, D)
            pts = pts.reshape(-1, 2).astype(int)
            o = tuple(pts[0])
            cv2.line(frame, o, tuple(pts[1]), (0, 0, 255), 2)
            cv2.line(frame, o, tuple(pts[2]), (0, 255, 0), 2)
            cv2.line(frame, o, tuple(pts[3]), (255, 0, 0), 2)

            cv2.putText(frame, f"X={X:+.2f}  Y={Y:+.2f}  Z={Z:.2f} m", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
            cv2.putText(frame, f"distance = {dist:.2f} m", (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    cv2.imshow("Marker pose", frame)
    if cv2.waitKey(1) == 27:
        break

cap.release()
cv2.destroyAllWindows()
