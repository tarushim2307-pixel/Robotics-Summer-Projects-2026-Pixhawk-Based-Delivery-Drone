"""Show a marker's position live, smoothed and with bad readings rejected."""

import time

import cv2
import numpy as np

from vision import live_view
from vision.markers import MarkerPoseEstimator

SMOOTHING = 0.3      # 0.1 is very smooth but slow, 0.6 is fast but jittery
MAX_JUMP = 0.5       # m, a bigger jump in one frame is a bad reading
LOST_TIMEOUT = 0.5   # s without a good reading


class PositionFilter:
    def __init__(self):
        self.position = None
        self.rejected = 0
        self._last_good = 0.0

    def tracking(self, now):
        return self.position is not None and now - self._last_good < LOST_TIMEOUT

    def update(self, raw, now):
        if not self.tracking(now):
            self.position = np.array(raw, dtype=float)
        elif np.linalg.norm(raw - self.position) > MAX_JUMP:
            self.rejected += 1
            return
        else:
            self.position = SMOOTHING * raw + (1 - SMOOTHING) * self.position
        self._last_good = now


def main():
    parser = live_view.camera_parser(__doc__)
    parser.add_argument("--calibration", default="fisheye_calib.npz", help="calibration file")
    parser.add_argument("--marker-size", type=float, default=0.29, help="marker side in metres")
    parser.add_argument("--marker-id", type=int, help="marker to follow (default: any)")
    args = parser.parse_args()
    estimator = MarkerPoseEstimator(args.calibration, args.marker_size)
    position_filter = PositionFilter()

    def process(frame):
        now = time.monotonic()
        detections = [d for d in estimator.detect(frame) if args.marker_id in (None, d[0])][:1]
        if detections:
            position_filter.update(detections[0][3], now)
        estimator.draw(frame, detections)
        if position_filter.tracking(now):
            x, y, z = position_filter.position
            text, colour = f"X={x:+.2f} Y={y:+.2f} Z={z:.2f} m", (0, 255, 0)
        else:
            text, colour = "LOST", (0, 0, 255)
        cv2.putText(frame, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, colour, 2)
        cv2.putText(frame, f"rejected: {position_filter.rejected}", (10, frame.shape[0] - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
        return frame

    live_view.run(args.camera, "Marker position - Esc to quit", process)


if __name__ == "__main__":
    main()
