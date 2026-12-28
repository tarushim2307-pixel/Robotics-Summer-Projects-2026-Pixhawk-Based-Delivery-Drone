"""Check marker poses and calibration on images rendered through a fisheye lens."""

import sys

import cv2
import numpy as np
import pytest

from vision import calibrate_camera
from vision.aruco_detector import ArucoDetector
from vision.charuco_board import BOARD, SQUARE_LENGTH, SQUARES_X, SQUARES_Y
from vision.marker_pose_live import PositionFilter
from vision.markers import DICTIONARY, MarkerPoseEstimator

K = np.array([[320.0, 0, 320], [0, 320, 240], [0, 0, 1]])
D = np.array([[-0.02], [0.005], [0.0], [0.0]])
SIZE = (640, 480)


def render(image, pixels_per_metre, rotation, translation):
    """Photograph a flat image. Its centre is at `translation` from the camera."""
    grid = np.stack(np.meshgrid(np.arange(SIZE[0]), np.arange(SIZE[1])), -1)
    rays = cv2.fisheye.undistortPoints(
        grid.reshape(-1, 1, 2).astype(np.float64), K, D).reshape(-1, 2)
    rays = np.column_stack([rays, np.ones(len(rays))])
    normal = rotation[:, 2]
    depth = (normal @ translation) / (rays @ normal)
    on_plane = (rays * depth[:, None] - translation) @ rotation
    height, width = image.shape
    u = on_plane[:, 0] * pixels_per_metre + width / 2 - 0.5
    v = on_plane[:, 1] * pixels_per_metre + height / 2 - 0.5
    view = cv2.remap(image, u.reshape(SIZE[::-1]).astype(np.float32),
                     v.reshape(SIZE[::-1]).astype(np.float32),
                     cv2.INTER_LINEAR, borderValue=200)
    return cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)


def marker_photo(marker_id, size, translation):
    marker = cv2.aruco.generateImageMarker(DICTIONARY, marker_id, 280)
    padded = cv2.copyMakeBorder(marker, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
    return render(padded, 280 / size, np.eye(3), np.array(translation, dtype=float))


@pytest.fixture
def calibration(tmp_path):
    path = tmp_path / "calibration.npz"
    np.savez(path, K=K, D=D, size=SIZE)
    return path


@pytest.mark.parametrize("position", [(0, 0, 1), (0.5, 0.3, 1.5), (-1, 0.4, 2), (1.5, 0, 2)])
def test_marker_position(calibration, position):
    found = MarkerPoseEstimator(calibration, 0.29).detect(marker_photo(2, 0.29, position))
    assert [d[0] for d in found] == [2]
    assert found[0][3] == pytest.approx(position, abs=0.04)


def test_landing_detector_angles_and_id_filter(calibration):
    detector = ArucoDetector.__new__(ArucoDetector)  # skip opening a camera
    detector.estimator = MarkerPoseEstimator(calibration, 0.2)
    frame = marker_photo(0, 0.2, (0.5, -0.25, 1.0))  # right of and above the centre
    detector.marker_id = 7
    assert detector.detect(frame) == []
    detector.marker_id = 0
    found = detector.detect(frame)
    assert found[0]["angle_x"] == pytest.approx(np.arctan(0.5), abs=0.02)
    assert found[0]["angle_y"] == pytest.approx(-np.arctan(0.25), abs=0.02)
    detector.annotate_frame(frame, found)


def test_position_filter_rejects_jumps_and_recovers():
    f = PositionFilter()
    f.update(np.array([0.0, 0.0, 2.0]), 1.0)
    f.update(np.array([3.0, 0.0, 2.0]), 1.1)
    assert f.rejected == 1 and f.position[0] == 0.0
    f.update(np.array([3.0, 0.0, 2.0]), 2.0)     # lost for a while, so accept it
    assert f.position[0] == 3.0


def test_calibration_recovers_the_lens(tmp_path, monkeypatch):
    pixels = 60
    board = BOARD.generateImage((SQUARES_X * pixels, SQUARES_Y * pixels))
    board = cv2.copyMakeBorder(board, 30, 30, 30, 30, cv2.BORDER_CONSTANT, value=255)
    images = tmp_path / "images"
    images.mkdir()
    poses = [((0.3, 0, 0), (0, 0, 0.3)), ((-0.3, 0.2, 0), (0.1, 0, 0.3)),
             ((0, 0.4, 0.1), (-0.12, 0, 0.3)), ((0, -0.4, 0), (0.1, 0.08, 0.32)),
             ((0.3, 0.3, 0.2), (-0.1, -0.08, 0.3)), ((-0.3, -0.3, 0), (0, 0.05, 0.27)),
             ((0.1, -0.2, 1.5), (0.05, 0, 0.3)), ((-0.4, 0, 1.6), (-0.1, 0, 0.3))]
    for i, (rotation, translation) in enumerate(poses):
        photo = render(board, pixels / SQUARE_LENGTH,
                       cv2.Rodrigues(np.array(rotation, dtype=float))[0], np.array(translation))
        cv2.imwrite(str(images / f"img_{i:02d}.png"), photo)
    output = tmp_path / "result.npz"
    monkeypatch.setattr(sys, "argv", [
        "calibrate", "--images", str(images), "--output", str(output), "--no-preview"])
    calibrate_camera.main()
    result = np.load(output)
    assert result["K"][0, 0] == pytest.approx(320, rel=0.03)
    assert result["K"][1, 1] == pytest.approx(320, rel=0.03)


def test_calibration_without_images_explains_what_to_do(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["calibrate", "--images", str(tmp_path)])
    with pytest.raises(SystemExit, match="usable images"):
        calibrate_camera.main()
