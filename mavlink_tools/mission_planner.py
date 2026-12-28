"""Upload a GPS mission to PX4, start it and watch it until the marker is near."""

import logging
import math
import time

from mavlink_tools import px4_link
from mavlink_tools.px4_link import mavlink

log = logging.getLogger("mission")

TAKEOFF_ALTITUDE = 10.0  # m above home
CRUISE_ALTITUDE = 15.0
FINAL_ALTITUDE = 5.0     # above the marker
ACCEPT_RADIUS = 2.0      # m
NEAR_MARKER_RADIUS = 8.0  # m, horizontal
MIN_HANDOFF_ALTITUDE = 2.0  # m, never start landing below this


def haversine_distance(lat1, lon1, lat2, lon2):
    """Return the distance in metres between two GPS positions."""
    p = math.pi / 180
    a = (math.sin((lat2 - lat1) * p / 2) ** 2
         + math.cos(lat1 * p) * math.cos(lat2 * p) * math.sin((lon2 - lon1) * p / 2) ** 2)
    return 2 * 6_371_000 * math.asin(math.sqrt(a))


class MissionPlanner:
    def __init__(self, master):
        self.master = master

    def plan_and_upload(self, waypoints, takeoff_alt=TAKEOFF_ALTITUDE,
                        cruise_alt=CRUISE_ALTITUDE, final_alt=FINAL_ALTITUDE):
        """Upload takeoff, the waypoints and a low final waypoint over the marker."""
        items = self.build_mission(waypoints, takeoff_alt, cruise_alt, final_alt)
        for item in items:
            log.info("  [%d] cmd=%d lat=%.6f lon=%.6f alt=%.1f m",
                     item["seq"], item["command"], item["lat"], item["lon"], item["alt"])
        return self._upload(items)

    @staticmethod
    def build_mission(waypoints, takeoff_alt, cruise_alt, final_alt):
        """Return the mission items. PX4 missions start with takeoff, not a home item."""
        def item(command, position, alt, hold=0.0, radius=0.0, autocontinue=1):
            return {"command": command, "lat": position[0], "lon": position[1], "alt": alt,
                    "hold": hold, "radius": radius, "autocontinue": autocontinue}

        waypoint = mavlink.MAV_CMD_NAV_WAYPOINT
        items = [item(mavlink.MAV_CMD_NAV_TAKEOFF, waypoints[0], takeoff_alt)]
        items += [item(waypoint, p, cruise_alt, radius=ACCEPT_RADIUS) for p in waypoints[:-1]]
        items.append(item(waypoint, waypoints[-1], final_alt, hold=5.0,
                          radius=ACCEPT_RADIUS, autocontinue=0))
        for seq, entry in enumerate(items):
            entry["seq"] = seq
        return items

    def _upload(self, items):
        master = self.master
        master.mav.mission_count_send(
            master.target_system, master.target_component, len(items),
            mavlink.MAV_MISSION_TYPE_MISSION)
        deadline = time.time() + 30
        while time.time() < deadline:
            msg = master.recv_match(
                type=["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"],
                blocking=True, timeout=3)
            if msg is None:
                log.warning("Still waiting for PX4 to request mission items")
            elif msg.get_type() == "MISSION_ACK":
                if msg.type == mavlink.MAV_MISSION_ACCEPTED:
                    log.info("Mission uploaded")
                    return True
                log.error("PX4 rejected the mission (error %d)", msg.type)
                return False
            elif msg.seq >= len(items):
                log.error("PX4 requested unknown mission item %d", msg.seq)
                return False
            else:
                self._send_item(items[msg.seq])
        log.error("Mission upload timed out")
        return False

    def _send_item(self, item):
        master = self.master
        master.mav.mission_item_int_send(
            master.target_system, master.target_component, item["seq"],
            mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, item["command"],
            int(item["seq"] == 0), item["autocontinue"],
            item["hold"], item["radius"], 0, math.nan,
            round(item["lat"] * 1e7), round(item["lon"] * 1e7), item["alt"],
            mavlink.MAV_MISSION_TYPE_MISSION)

    def start_mission(self):
        master = self.master
        master.mav.mission_set_current_send(master.target_system, master.target_component, 0)
        time.sleep(0.3)
        return px4_link.arm(master) and px4_link.set_mode(master, "MISSION")

    def wait_until_near_marker(self, marker, final_seq, near_radius=NEAR_MARKER_RADIUS):
        """Return True once airborne, on the final leg and near the marker.

        Being near the marker is not enough: it may be right beside the takeoff
        point. Returns False if the drone disarms or the user presses Ctrl+C.
        """
        log.info("Flying. Waiting to come within %.0f m of the marker ...", near_radius)
        on_final_leg = False
        try:
            while True:
                msg = self.master.recv_match(
                    type=["GLOBAL_POSITION_INT", "MISSION_CURRENT", "HEARTBEAT", "STATUSTEXT"],
                    blocking=True, timeout=1.0)
                if msg is None:
                    log.warning("No messages from PX4")
                    continue
                kind = msg.get_type()
                if kind == "STATUSTEXT":
                    log.info("PX4: %s", msg.text.strip())
                elif kind == "MISSION_CURRENT":
                    on_final_leg = msg.seq >= final_seq
                elif kind == "GLOBAL_POSITION_INT":
                    distance = haversine_distance(msg.lat / 1e7, msg.lon / 1e7, *marker)
                    altitude = msg.relative_alt / 1000.0
                    log.info("%.1f m from marker at %.1f m altitude", distance, altitude)
                    if (on_final_leg and distance <= near_radius
                            and altitude >= MIN_HANDOFF_ALTITUDE):
                        return True
                elif (px4_link.is_vehicle_heartbeat(self.master, msg)
                      and not px4_link.is_armed(msg)):
                    log.error("The drone disarmed during the mission")
                    return False
        except KeyboardInterrupt:
            log.info("Stopped watching. The drone is still flying the mission")
            return False
