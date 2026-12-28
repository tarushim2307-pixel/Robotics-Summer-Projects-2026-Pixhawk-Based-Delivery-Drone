"""Save photos of the ChArUco board for calibration.

Press S to save a frame (needs 15 visible corners) and Esc to finish. Take 20 or
more, with the board at different angles and in every corner of the image.
"""

from pathlib import Path

import cv2

from vision import live_view
from vision.charuco_board import create_detector
from vision.markers import preprocess

MIN_CORNERS = 15


class Capture:
    def __init__(self, folder):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.detector = create_detector()
        self.frame = None
        self.corner_count = 0
        # Continue the numbering, so an earlier session is never overwritten.
        numbers = [int(p.stem[4:]) for p in self.folder.glob("img_*.png") if p.stem[4:].isdigit()]
        self.next_number = max(numbers, default=-1) + 1

    def process(self, frame):
        self.frame = frame
        corners, ids, marker_corners, marker_ids = self.detector.detectBoard(preprocess(frame))
        self.corner_count = 0 if ids is None else len(ids)
        view = frame.copy()
        if marker_ids is not None:
            cv2.aruco.drawDetectedMarkers(view, marker_corners)
        if self.corner_count:
            for x, y in corners.reshape(-1, 2):
                cv2.circle(view, (int(x), int(y)), 4, (0, 0, 255), -1)
        cv2.putText(view, f"corners: {self.corner_count}  saved: {self.next_number}", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        return view

    def on_key(self, key):
        if key == ord("s") and self.corner_count >= MIN_CORNERS:
            path = self.folder / f"img_{self.next_number:02d}.png"
            cv2.imwrite(str(path), self.frame)
            self.next_number += 1
            print("Saved", path)


def main():
    parser = live_view.camera_parser(__doc__)
    parser.add_argument("--images", default="calib_images", help="output folder")
    args = parser.parse_args()
    capture = Capture(args.images)
    live_view.run(args.camera, "Calibration capture - S to save, Esc to quit",
                  capture.process, capture.on_key)


if __name__ == "__main__":
    main()
