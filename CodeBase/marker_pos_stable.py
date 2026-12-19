import cv2
import numpy as np
import time

MARKER_SIZE = 0.29      # metres - same value you used in marker_pose.py
TARGET_ID = None        # None = any marker, or a number like 2

ALPHA = 0.3             # smoothing: 0.1 = very smooth/slow, 0.6 = fast/jittery
MAX_JUMP = 0.5          # metres - bigger jumps in one frame are treated as bad frames
LOST_TIMEOUT = 0.5      # seconds without a good reading -> LOST

# ---- calibration ----
calib = np.load("fisheye_calib.npz")
K, D = calib["K"], calib["D"]

# ---- detector ----
dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)
params = cv2.aruco.DetectorParameters()
params.adaptiveThreshWinSizeMin = 3
params.adaptiveThreshWinSizeMax = 53
params.adaptiveThreshWinSizeStep = 4
params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
detector = cv2.aruco.ArucoDetector(dictionary, params)
clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))

h = MARKER_SIZE / 2
obj_pts = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)
axis = np.array([[0, 0, 0], [h, 0, 0], [0, h, 0], [0, 0, h]], dtype=np.float64).reshape(-1, 1, 3)


def estimate_pose(corner):
    """Return (ok, rvec, tvec) for one marker's 4 corners."""
    undist = cv2.fisheye.undistortPoints(corner.astype(np.float64), K, D, P=K)
    return cv2.solvePnP(obj_pts, undist.reshape(-1, 2), K, None,
                        flags=cv2.SOLVEPNP_IPPE_SQUARE)


def draw_axes(img, rvec, tvec):
    pts, _ = cv2.fisheye.projectPoints(axis, rvec, tvec, K, D)
    pts = pts.reshape(-1, 2).astype(int)
    o = tuple(pts[0])
    cv2.line(img, o, tuple(pts[1]), (0, 0, 255), 2)
    cv2.line(img, o, tuple(pts[2]), (0, 255, 0), 2)
    cv2.line(img, o, tuple(pts[3]), (255, 0, 0), 2)


smooth = None           # smoothed [X, Y, Z]
last_seen = 0.0         # time of last good reading
rejected = 0            # count of rejected bad frames
fps = 0.0
prev = time.time()

cap = cv2.VideoCapture(0)

while True:
    ok, frame = cap.read()
    if not ok:
        break

    now = time.time()
    fps = 0.9 * fps + 0.1 * (1.0 / max(now - prev, 1e-6))
    prev = now

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    gray = clahe.apply(gray)
    corners, ids, _ = detector.detectMarkers(gray)

    raw = None
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(frame, corners, ids)
        for c, mid in zip(corners, ids.flatten()):
            if TARGET_ID is not None and mid != TARGET_ID:
                continue
            ok_pnp, rvec, tvec = estimate_pose(c)
            if ok_pnp:
                raw = tvec.ravel()
                draw_axes(frame, rvec, tvec)
                break

    if raw is not None:
        tracking = smooth is not None and (now - last_seen) < LOST_TIMEOUT
        if not tracking:
            smooth = raw.copy()                       # (re)start from this reading
            last_seen = now
        elif np.linalg.norm(raw - smooth) > MAX_JUMP:
            rejected += 1                             # bad frame - ignore it
        else:
            smooth = ALPHA * raw + (1 - ALPHA) * smooth
            last_seen = now

    tracking = smooth is not None and (now - last_seen) < LOST_TIMEOUT

    if tracking:
        X, Y, Z = smooth
        cv2.putText(frame, "TRACKING", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.putText(frame, f"X={X:+.2f} Y={Y:+.2f} Z={Z:.2f} m", (10, 52),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        if raw is not None:
            cv2.putText(frame, f"raw Z={raw[2]:.2f}", (10, 76),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)
    else:
        cv2.putText(frame, "LOST", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)

    cv2.putText(frame, f"{fps:.0f} fps  rejected: {rejected}", (10, frame.shape[0] - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

    cv2.imshow("Marker pose (stable)", frame)
    if cv2.waitKey(1) == 27:
        break

cap.release()
cv2.destroyAllWindows()
