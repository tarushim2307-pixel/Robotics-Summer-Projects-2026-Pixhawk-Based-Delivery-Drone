"""Marker detection and pose estimation for the drone's fisheye camera."""

import cv2
import numpy as np

DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_1000)

_clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))


def preprocess(frame):
    """Return a grey image with less analogue noise and more contrast."""
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    return _clahe.apply(cv2.GaussianBlur(gray, (3, 3), 0))


def detector_parameters():
    params = cv2.aruco.DetectorParameters()
    params.adaptiveThreshWinSizeMin = 3
    params.adaptiveThreshWinSizeMax = 53
    params.adaptiveThreshWinSizeStep = 4
    return params


class MarkerPoseEstimator:
    """Finds markers and their positions in the camera frame.

    Positions are metres from the camera: x right, y down, z forward.
    """

    def __init__(self, calibration_file, marker_size):
        with np.load(calibration_file) as calibration:
            self.K, self.D = calibration["K"], calibration["D"]
        params = detector_parameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self._detector = cv2.aruco.ArucoDetector(DICTIONARY, params)
        h = self._half = marker_size / 2
        # Top left, top right, bottom right, bottom left.
        self._corners_3d = np.array(
            [[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float64)

    def detect(self, frame):
        """Return a list of (marker id, corners, rvec, tvec)."""
        corners, ids, _ = self._detector.detectMarkers(preprocess(frame))
        found = []
        for corner, marker_id in zip(corners, [] if ids is None else ids.ravel()):
            undistorted = cv2.fisheye.undistortPoints(
                corner.astype(np.float64), self.K, self.D, P=self.K)
            ok, rvec, tvec = cv2.solvePnP(
                self._corners_3d, undistorted.reshape(-1, 2), self.K, None,
                flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                found.append((int(marker_id), corner, rvec, tvec.ravel()))
        return found

    def draw(self, frame, detections):
        """Outline markers and draw their axes: x red, y green, z blue."""
        h = self._half
        axes = np.array([[0, 0, 0], [h, 0, 0], [0, h, 0], [0, 0, h]], dtype=np.float64)
        for marker_id, corner, rvec, tvec in detections:
            cv2.aruco.drawDetectedMarkers(frame, [corner], np.array([[marker_id]]))
            points, _ = cv2.fisheye.projectPoints(
                axes.reshape(-1, 1, 3), rvec, tvec.reshape(3, 1), self.K, self.D)
            origin, *ends = (tuple(int(v) for v in p) for p in points.reshape(-1, 2))
            for end, colour in zip(ends, ((0, 0, 255), (0, 255, 0), (255, 0, 0))):
                cv2.line(frame, origin, end, colour, 2)
