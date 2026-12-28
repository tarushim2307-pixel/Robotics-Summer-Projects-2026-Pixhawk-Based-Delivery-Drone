"""Guide PX4's precision landing with marker positions from the camera."""

import logging
import threading
import time

from mavlink_tools import px4_link
from mavlink_tools.px4_link import mavlink

log = logging.getLogger("landing")


class PrecisionLander:
    """Streams LANDING_TARGET messages in the background.

    PX4 uses them only in precision landing mode, which start() requests.
    """

    def __init__(self, master, rate_hz=20.0, lost_timeout=0.5):
        self.master = master
        self.interval = 1.0 / rate_hz
        self.lost_timeout = lost_timeout
        self._lock = threading.Lock()
        self._latest = None      # (time seen, detection)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._stream, daemon=True)

    def start(self):
        """Begin streaming and return True if PX4 starts a precision landing."""
        self._thread.start()
        return px4_link.set_mode(self.master, "PRECLAND")

    def stop(self):
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2)

    def update_detection(self, detection):
        """Give the newest detection, or None if this frame had no marker."""
        if detection is not None:
            with self._lock:
                self._latest = (time.time(), detection)

    def _stream(self):
        while not self._stop.wait(self.interval):
            with self._lock:
                latest = self._latest
            # Never repeat an old position: PX4 would steer toward it.
            if latest is not None and time.time() - latest[0] < self.lost_timeout:
                self._send(latest[1])

    def _send(self, detection):
        """Angles are in radians: x is right of the image centre, y is below it.

        PX4's LTEST_SENS_ROT parameter must match how the camera is mounted.
        """
        self.master.mav.landing_target_send(
            int(time.time() * 1e6), 0, mavlink.MAV_FRAME_BODY_FRD,
            detection["angle_x"], detection["angle_y"], detection["distance"], 0.0, 0.0)
