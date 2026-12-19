import cv2, glob
import numpy as np

# ---- same board as capture ----
SQUARES_X, SQUARES_Y = 7, 9
SQUARE_LEN, MARKER_LEN = 0.042, 0.032
DICT = cv2.aruco.DICT_5X5_1000
# -------------------------------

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

obj_pts, img_pts = [], []
files = sorted(glob.glob("calib_images/*.png"))

for f in files:
    img = cv2.imread(f)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    gray = clahe.apply(gray)
    ch_corners, ch_ids, _, _ = detector.detectBoard(gray)
    if ch_ids is None or len(ch_ids) < 10:
        print(f"{f}: skipped (too few corners)")
        continue
    obj, imgp = board.matchImagePoints(ch_corners, ch_ids)
    obj_pts.append(obj.reshape(-1, 1, 3).astype(np.float64))
    img_pts.append(imgp.reshape(-1, 1, 2).astype(np.float64))
    image_size = (gray.shape[1], gray.shape[0])
    print(f"{f}: {len(ch_ids)} corners")

print(f"\nUsing {len(obj_pts)} of {len(files)} images")

K = np.zeros((3, 3))
D = np.zeros((4, 1))
flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_FIX_SKEW + cv2.fisheye.CALIB_FIX_K3 + cv2.fisheye.CALIB_FIX_K4)
criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)

rms, K, D, rvecs, tvecs = cv2.fisheye.calibrate(
    obj_pts, img_pts, image_size, K, D, flags=flags, criteria=criteria)

print(f"\nReprojection error (RMS): {rms:.3f} pixels")
print("K =\n", K)
print("D =", D.ravel())
theta = np.linspace(0, 1.15, 200)          # 0 to ~66 degrees (half of the 130 degree FOV)
k = D.ravel()
td = theta * (1 + k[0]*theta**2 + k[1]*theta**4 + k[2]*theta**6 + k[3]*theta**8)
print("Lens model OK" if np.all(np.diff(td) > 0) else "WARNING: lens model folds back")

np.savez("fisheye_calib.npz", K=K, D=D, size=image_size)
print("\nSaved fisheye_calib.npz")

# ---- preview: original vs undistorted ----
img = cv2.imread(files[0])
newK = K.copy()
newK[0, 0] *= 0.7      # zoom out a little so the edges stay visible
newK[1, 1] *= 0.7
map1, map2 = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), newK, image_size, cv2.CV_16SC2)
undist = cv2.remap(img, map1, map2, cv2.INTER_LINEAR)
cv2.imshow("Original (left)  |  Undistorted (right)", np.hstack([img, undist]))
cv2.waitKey(0)
cv2.destroyAllWindows()
