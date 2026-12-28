"""Show ArUco markers and their IDs. No calibration needed."""

import cv2

from vision import live_view
from vision.markers import DICTIONARY


def main():
    args = live_view.camera_parser(__doc__).parse_args()
    detector = cv2.aruco.ArucoDetector(DICTIONARY, cv2.aruco.DetectorParameters())

    def process(frame):
        corners, ids, _ = detector.detectMarkers(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(frame, corners, ids)
            print("Marker IDs:", ids.ravel())
        return frame

    live_view.run(args.camera, "Marker detection - Esc to quit", process)


if __name__ == "__main__":
    main()
