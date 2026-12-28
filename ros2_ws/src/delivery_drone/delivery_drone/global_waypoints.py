"""Fly to GPS waypoints as they are published at runtime.

Publish sensor_msgs/NavSatFix on /add_global_waypoint. The altitude field is
metres above the TAKEOFF POINT, not above sea level. An altitude <= 0.2 means
"fly over that spot and land".

Each GPS waypoint is converted to a local position from the drone's current GPS
and local positions. That avoids mixing up the two GPS altitude references:
MAVROS reports height above the ellipsoid, while PX4 expects height above sea
level, and the two differ by tens of metres.
"""

import math

from delivery_drone.dynamic_waypoints import DynamicWaypoints
from delivery_drone.offboard_mission import run
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix

EARTH_RADIUS = 6371000.0  # m


def gps_offset(from_lat, from_lon, to_lat, to_lon):
    """Return the (east, north) distance in metres between nearby GPS points."""
    north = math.radians(to_lat - from_lat) * EARTH_RADIUS
    east = (math.radians(to_lon - from_lon) * EARTH_RADIUS
            * math.cos(math.radians((from_lat + to_lat) / 2.0)))
    return east, north


class GlobalWaypoints(DynamicWaypoints):
    def __init__(self):
        self.gps = None
        super().__init__('global_waypoints')
        self.max_distance = self.declare_parameter('max_distance', 500.0).value

    def subscribe_to_waypoints(self):
        self.create_subscription(
            NavSatFix, '/mavros/global_position/global', self._on_gps,
            qos_profile_sensor_data)
        self.create_subscription(
            NavSatFix, '/add_global_waypoint', self._on_global_waypoint, 10)

    def _on_gps(self, msg):
        self.gps = (msg.latitude, msg.longitude)

    def _on_global_waypoint(self, msg):
        if not self._can_accept((msg.latitude, msg.longitude, msg.altitude)):
            return
        if self.gps is None:
            self.get_logger().warn('Waypoint ignored: no GPS position yet.')
            return
        east, north = gps_offset(*self.gps, msg.latitude, msg.longitude)
        if math.hypot(east, north) > self.max_distance:
            self.get_logger().error(
                f'Waypoint ignored: {math.hypot(east, north):.0f} m away, more than '
                f'max_distance ({self.max_distance:.0f} m).')
            return
        self.add_waypoint(self.position[0] + east, self.position[1] + north, msg.altitude)


def main(args=None):
    run(GlobalWaypoints, args)
