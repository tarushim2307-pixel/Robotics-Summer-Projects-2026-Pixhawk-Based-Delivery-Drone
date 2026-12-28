"""Camera and marker detection for the precision landing in mavlink_tools."""

import math

import cv2

from vision.markers import MarkerPoseEstimator


class ArucoDetector:
    def __init__(self, calibration_file, marker_size, camera=0, marker_id=None):
        self.estimator = MarkerPoseEstimator(calibration_file, marker_size)
        self.marker_id = marker_id    # None accepts any marker
        self.capture = cv2.VideoCapture(camera)
        if not self.capture.isOpened():
            raise RuntimeError(f"Could not open camera {camera}")

    def get_frame(self):
        return self.capture.read()

    def detect(self, frame):
        """Return the wanted markers, nearest first."""
        detections = []
        for marker_id, corners, rvec, tvec in self.estimator.detect(frame):
            if self.marker_id is not None and marker_id != self.marker_id:
                continue
            x, y, z = (float(v) for v in tvec)
            detections.append({
                "id": marker_id,
                "position": (x, y, z),
                "distance": math.sqrt(x * x + y * y + z * z),
                "angle_x": math.atan2(x, z),
                "angle_y": math.atan2(y, z),
                "raw": (marker_id, corners, rvec, tvec),
            })
        return sorted(detections, key=lambda d: d["distance"])

    def annotate_frame(self, frame, detections):
        self.estimator.draw(frame, [d["raw"] for d in detections])
        if detections:
            x, y, z = detections[0]["position"]
            cv2.putText(frame, f"X={x:+.2f} Y={y:+.2f} Z={z:.2f} m", (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

    def release(self):
        self.capture.release()
