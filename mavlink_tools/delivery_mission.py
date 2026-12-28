"""Fly a GPS mission to an ArUco marker and precision land on it.

    python3 -m mavlink_tools.delivery_mission                      # simulator
    python3 -m mavlink_tools.delivery_mission /dev/ttyUSB0 57600   # telemetry radio
"""

import argparse
import logging
import sys

import cv2

from mavlink_tools import px4_link
from mavlink_tools.mission_planner import MissionPlanner
from mavlink_tools.precision_landing import PrecisionLander
from vision.aruco_detector import ArucoDetector

log = logging.getLogger("main")


def read_waypoints():
    """Ask for GPS positions. The last one is the marker."""
    print("\nEnter waypoints as  lat,lon  - the LAST one must be the ArUco marker.")
    print("Press Enter on an empty line to finish.\n")
    waypoints = []
    while True:
        text = input(f"  Waypoint {len(waypoints) + 1}: ").strip()
        if not text:
            if waypoints:
                return waypoints
            print("  Enter at least the marker position.")
            continue
        try:
            lat, lon = (float(part) for part in text.split(","))
            if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                raise ValueError
            waypoints.append((lat, lon))
        except ValueError:
            print("  Use the form  28.704060, 77.102493")


def fly_to_marker(master, waypoints):
    planner = MissionPlanner(master)
    if not planner.plan_and_upload(waypoints):
        return False
    if input("Start the flight? [y/N]: ").strip().lower() != "y":
        return False
    if not planner.start_mission():
        return False
    final_seq = len(waypoints)  # takeoff is item 0
    return planner.wait_until_near_marker(waypoints[-1], final_seq)


def land_on_marker(master, detector):
    lander = PrecisionLander(master)
    try:
        if not lander.start():
            log.error("Precision landing did not start. PX4 is holding at the last waypoint")
            return False
        log.info("Landing. Press Q in the video window to stop and hover")
        while True:
            ok, frame = detector.get_frame()
            if ok:
                detections = detector.detect(frame)
                lander.update_detection(detections[0] if detections else None)
                detector.annotate_frame(frame, detections)
                cv2.imshow("Precision landing", frame)

            msg = master.recv_match(type="HEARTBEAT", blocking=False)
            if (msg and px4_link.is_vehicle_heartbeat(master, msg)
                    and not px4_link.is_armed(msg)):
                log.info("Landed and disarmed")
                return True
            if cv2.waitKey(1) & 0xFF == ord("q"):
                px4_link.set_mode(master, "LOITER")
                return False
    finally:
        lander.stop()


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    px4_link.add_connection_arguments(parser)
    parser.add_argument("--calibration", default="fisheye_calib.npz", help="camera calibration file")
    parser.add_argument("--marker-size", type=float, default=0.2, help="marker side in metres")
    parser.add_argument("--marker-id", type=int, default=0, help="marker to land on")
    parser.add_argument("--camera", type=int, default=0, help="camera number")
    args = parser.parse_args()
    px4_link.setup_logging()

    # Open the camera first: a missing camera should stop us before takeoff.
    detector = ArucoDetector(args.calibration, args.marker_size, args.camera, args.marker_id)
    try:
        master = px4_link.connect(args.connection, args.baud)
        if not fly_to_marker(master, read_waypoints()):
            log.error("Did not reach the marker, so no landing was started")
            return 1
        return 0 if land_on_marker(master, detector) else 1
    finally:
        detector.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main())
