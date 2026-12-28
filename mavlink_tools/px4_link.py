"""Connection, command and mode helpers shared by the MAVLink tools."""

import logging
import math
import time

from pymavlink import mavutil

mavlink = mavutil.mavlink
log = logging.getLogger("px4")

# (base mode, PX4 main mode, PX4 sub mode). pymavlink does not list precision landing.
PX4_MODES = {**mavutil.px4_map, "PRECLAND": (29, 4, 9)}

DEFAULT_CONNECTION = "udp:127.0.0.1:14550"
DEFAULT_BAUD = 57600


def setup_logging():
    logging.basicConfig(
        level=logging.INFO, format="%(asctime)s  %(name)-10s  %(message)s", datefmt="%H:%M:%S")


def add_connection_arguments(parser):
    parser.add_argument(
        "connection", nargs="?", default=DEFAULT_CONNECTION,
        help="MAVLink address or serial port (default: %(default)s, the simulator)")
    parser.add_argument(
        "baud", nargs="?", type=int, default=DEFAULT_BAUD, help="serial speed (default: %(default)s)")


def connect(connection, baud):
    log.info("Connecting to %s ...", connection)
    master = mavutil.mavlink_connection(connection, baud=baud)
    if master.wait_heartbeat(timeout=15) is None:
        raise ConnectionError(f"No heartbeat from PX4 at {connection}")
    log.info("Connected to system %d", master.target_system)
    return master


def is_vehicle_heartbeat(master, msg):
    """Ignore heartbeats from ground stations, cameras and other components."""
    return (msg.get_type() == "HEARTBEAT"
            and msg.get_srcSystem() == master.target_system
            and msg.autopilot != mavlink.MAV_AUTOPILOT_INVALID)


def is_armed(heartbeat):
    return bool(heartbeat.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


def send_command(master, command, *params, timeout=5.0):
    """Send a command and return True if PX4 accepts it. Missing params are 0."""
    params = list(params) + [0.0] * (7 - len(params))
    master.mav.command_long_send(
        master.target_system, master.target_component, command, 0, *params)
    deadline = time.time() + timeout
    while time.time() < deadline:
        ack = master.recv_match(type="COMMAND_ACK", blocking=True, timeout=0.5)
        if ack is None or ack.command != command or ack.result == mavlink.MAV_RESULT_IN_PROGRESS:
            continue
        if ack.result == mavlink.MAV_RESULT_ACCEPTED:
            return True
        log.error("PX4 rejected command %d (result %d)", command, ack.result)
        return False
    log.error("PX4 did not answer command %d", command)
    return False


def arm(master):
    log.info("Arming ...")
    return send_command(master, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)


def disarm(master):
    """Disarm. PX4 refuses this in the air, so it is safe to send."""
    return send_command(master, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0)


def set_mode(master, name):
    """Switch to a PX4 mode such as MISSION, LOITER, RTL, LAND or PRECLAND."""
    log.info("Selecting %s mode ...", name)
    base_mode, main_mode, sub_mode = PX4_MODES[name]
    return send_command(master, mavlink.MAV_CMD_DO_SET_MODE, base_mode, main_mode, sub_mode)


def takeoff(master, altitude):
    """Climb straight up by `altitude` metres from where the drone is now."""
    position = master.recv_match(type="GLOBAL_POSITION_INT", blocking=True, timeout=5)
    if position is None:
        log.error("No GPS position, so takeoff was not sent")
        return False
    # PX4 wants the altitude above sea level, and NaN for "current position".
    # Latitude and longitude of 0 would be flown to as a real destination.
    altitude_above_sea = position.alt / 1000.0 + altitude
    nan = math.nan
    return send_command(
        master, mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, nan, nan, nan, altitude_above_sea)
