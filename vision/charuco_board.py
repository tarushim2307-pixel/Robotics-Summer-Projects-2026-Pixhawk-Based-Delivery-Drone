"""The printed ChArUco calibration board. Edit this if you print a different one."""

import cv2

from vision.markers import DICTIONARY, detector_parameters

SQUARES_X, SQUARES_Y = 7, 9
SQUARE_LENGTH = 0.042  # m
MARKER_LENGTH = 0.032  # m

BOARD = cv2.aruco.CharucoBoard(
    (SQUARES_X, SQUARES_Y), SQUARE_LENGTH, MARKER_LENGTH, DICTIONARY)


def create_detector():
    params = detector_parameters()
    params.polygonalApproxAccuracyRate = 0.05
    charuco_params = cv2.aruco.CharucoParameters()
    charuco_params.tryRefineMarkers = True
    return cv2.aruco.CharucoDetector(BOARD, charuco_params, params)
