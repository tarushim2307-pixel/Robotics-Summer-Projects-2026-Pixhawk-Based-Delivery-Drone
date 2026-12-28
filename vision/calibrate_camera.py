"""Calibrate the fisheye camera from the saved ChArUco photos."""

import argparse
from pathlib import Path

import cv2
import numpy as np

from vision.charuco_board import BOARD, create_detector
from vision.markers import preprocess

MIN_CORNERS = 10
MIN_IMAGES = 5
HALF_FIELD_OF_VIEW = 1.15  # rad, about 66 degrees


def find_corners(files):
    """Return object points, image points and the image size."""
    detector = create_detector()
    object_points, image_points, size = [], [], None
    for file in files:
        image = cv2.imread(str(file))
        if image is None:
            print(f"{file}: skipped (not readable)")
            continue
        image_size = (image.shape[1], image.shape[0])
        if size not in (None, image_size):
            raise SystemExit(f"{file} has a different size from the other images")
        size = image_size
        corners, ids, _, _ = detector.detectBoard(preprocess(image))
        if ids is None or len(ids) < MIN_CORNERS:
            print(f"{file}: skipped (too few corners)")
            continue
        obj, img = BOARD.matchImagePoints(corners, ids)
        object_points.append(obj.reshape(-1, 1, 3).astype(np.float64))
        image_points.append(img.reshape(-1, 1, 2).astype(np.float64))
        print(f"{file}: {len(ids)} corners")
    return object_points, image_points, size


def calibrate(object_points, image_points, size):
    """Return the RMS error in pixels, the camera matrix and the distortion."""
    flags = (cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC + cv2.fisheye.CALIB_FIX_SKEW
             + cv2.fisheye.CALIB_FIX_K3 + cv2.fisheye.CALIB_FIX_K4)
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 100, 1e-6)
    rms, K, D, _, _ = cv2.fisheye.calibrate(
        object_points, image_points, size, np.zeros((3, 3)), np.zeros((4, 1)),
        flags=flags, criteria=criteria)
    return rms, K, D


def lens_model_is_valid(D):
    """Check that image radius keeps growing with angle across the field of view."""
    t = np.linspace(0, HALF_FIELD_OF_VIEW, 200)
    k = D.ravel()
    radius = t * (1 + k[0] * t**2 + k[1] * t**4 + k[2] * t**6 + k[3] * t**8)
    return bool(np.all(np.diff(radius) > 0))


def show_preview(file, K, D):
    image = cv2.imread(str(file))
    size = (image.shape[1], image.shape[0])
    zoomed_out = K.copy()
    zoomed_out[0, 0] *= 0.7
    zoomed_out[1, 1] *= 0.7
    maps = cv2.fisheye.initUndistortRectifyMap(K, D, np.eye(3), zoomed_out, size, cv2.CV_16SC2)
    undistorted = cv2.remap(image, *maps, cv2.INTER_LINEAR)
    cv2.imshow("Original | Undistorted - any key to close", np.hstack([image, undistorted]))
    cv2.waitKey(0)
    cv2.destroyAllWindows()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--images", default="calib_images", help="folder of photos")
    parser.add_argument("--output", default="fisheye_calib.npz", help="calibration file to write")
    parser.add_argument("--no-preview", action="store_true", help="do not open a window")
    args = parser.parse_args()

    files = sorted(Path(args.images).glob("*.png"))
    object_points, image_points, size = find_corners(files)
    print(f"\nUsing {len(object_points)} of {len(files)} images")
    if len(object_points) < MIN_IMAGES:
        raise SystemExit(
            f"Need at least {MIN_IMAGES} usable images in {args.images}. "
            "Run: python3 -m vision.capture_calibration_images")

    rms, K, D = calibrate(object_points, image_points, size)
    print(f"Reprojection error: {rms:.3f} pixels\nK =\n{K}\nD = {D.ravel()}")
    if not lens_model_is_valid(D):
        print("WARNING: the lens model folds back. Take more photos near the image edges.")
    np.savez(args.output, K=K, D=D, size=size)
    print("Saved", args.output)
    if not args.no_preview:
        show_preview(files[0], K, D)


if __name__ == "__main__":
    main()
