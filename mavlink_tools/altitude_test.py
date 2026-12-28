"""Climb straight up, hold, report the altitude error, then land.

    python3 -m mavlink_tools.altitude_test                      # simulator
    python3 -m mavlink_tools.altitude_test /dev/ttyUSB0 57600   # telemetry radio

Press Ctrl+C at any time to return to launch.
"""

import argparse
import logging
import math
import sys
import time

from mavlink_tools import px4_link

log = logging.getLogger("altitude")

HOLD_TIME = 10.0         # s
REACHED_TOLERANCE = 0.5  # m
HEARTBEAT_TIMEOUT = 5.0  # s


class FlightAborted(Exception):
    """The test cannot continue and the drone should return to launch."""


def altitudes(master):
    """Yield the altitude above home until the drone disarms."""
    last_heartbeat = time.time()
    while True:
        msg = master.recv_match(
            type=["GLOBAL_POSITION_INT", "HEARTBEAT", "STATUSTEXT"], blocking=True, timeout=1.0)
        if msg is not None:
            kind = msg.get_type()
            if kind == "GLOBAL_POSITION_INT":
                yield msg.relative_alt / 1000.0
            elif kind == "STATUSTEXT":
                log.info("PX4: %s", msg.text.strip())
            elif px4_link.is_vehicle_heartbeat(master, msg):
                last_heartbeat = time.time()
                if not px4_link.is_armed(msg):
                    return
        if time.time() - last_heartbeat > HEARTBEAT_TIMEOUT:
            raise FlightAborted("heartbeat lost")


def climb(master, target):
    for altitude in altitudes(master):
        log.info("Climbing: %.2f / %.1f m", altitude, target)
        if altitude >= target - REACHED_TOLERANCE:
            return
    raise FlightAborted("disarmed during the climb")


def hold(master, target):
    log.info("Holding for %.0f s", HOLD_TIME)
    end = time.time() + HOLD_TIME
    for altitude in altitudes(master):
        log.info("Holding: %.2f m, error %+.2f m", altitude, altitude - target)
        if time.time() >= end:
            return
    raise FlightAborted("disarmed during the hold")


def wait_for_disarm(master):
    while True:
        try:
            for altitude in altitudes(master):
                log.info("Coming down: %.2f m", altitude)
            log.info("Landed and disarmed")
            return
        except FlightAborted:
            log.error("No heartbeat. Still listening; press Ctrl+C to quit")


def run_test(master, target):
    """Return True if the whole test completed."""
    if not px4_link.arm(master):
        return False
    try:
        # The takeoff command selects PX4's takeoff mode by itself.
        if not px4_link.takeoff(master, target):
            px4_link.disarm(master)
            return False
        climb(master, target)
        hold(master, target)
        if not px4_link.set_mode(master, "LAND"):
            raise FlightAborted("landing was rejected")
        completed = True
    except (FlightAborted, KeyboardInterrupt) as reason:
        log.warning("Returning to launch: %s", reason or "stopped by user")
        px4_link.set_mode(master, "RTL")
        completed = False
    wait_for_disarm(master)
    return completed


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    px4_link.add_connection_arguments(parser)
    args = parser.parse_args()
    px4_link.setup_logging()
    master = px4_link.connect(args.connection, args.baud)

    try:
        target = float(input("Target altitude in metres above the ground: "))
    except ValueError:
        target = math.nan
    if not (math.isfinite(target) and target > 0):
        print("The altitude must be a positive number.")
        return 1
    if input(f"Climb to {target:.1f} m and land? [y/N]: ").strip().lower() != "y":
        return 1
    return 0 if run_test(master, target) else 1


if __name__ == "__main__":
    sys.exit(main())
