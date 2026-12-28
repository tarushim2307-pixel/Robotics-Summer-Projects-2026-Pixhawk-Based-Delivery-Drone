"""Hover, then fly to waypoints as they are published at runtime.

Publish geometry_msgs/Point on /add_waypoint, in metres relative to the takeoff
point. A waypoint with z <= 0.2 means "fly over that spot and land".
Call the /clear_waypoints service to stop and hover.
"""

from collections import deque
import math

from delivery_drone.offboard_mission import OffboardMission, Phase, run
from geometry_msgs.msg import Point
from std_srvs.srv import Trigger

LAND_BELOW = 0.2  # m


class DynamicWaypoints(OffboardMission):
    def __init__(self, name='dynamic_waypoints'):
        super().__init__(name)
        self.hover_altitude = self.declare_parameter('hover_altitude', 2.0).value
        self.cruise_altitude = self.declare_parameter('cruise_altitude', 5.0).value
        self.tolerance = self.declare_parameter('tolerance', 0.25).value
        self.queue = deque()     # (goal, land_after) pairs still to be flown
        self.active = None
        self.climbed = False     # waypoints wait until the takeoff climb is done
        self.subscribe_to_waypoints()
        self.create_service(Trigger, '/clear_waypoints', self._on_clear)

    def subscribe_to_waypoints(self):
        self.create_subscription(Point, '/add_waypoint', self._on_waypoint, 10)

    def _on_waypoint(self, msg):
        if self._can_accept((msg.x, msg.y, msg.z)):
            self.add_waypoint(self.home[0] + msg.x, self.home[1] + msg.y, msg.z)

    def _can_accept(self, values):
        if self.phase not in (Phase.FLYING, Phase.PAUSED):
            self.get_logger().warn(f'Waypoint ignored: mission is {self.phase.value}.')
            return False
        if not all(math.isfinite(v) for v in values):
            self.get_logger().warn('Waypoint ignored: values must be finite numbers.')
            return False
        return True

    def add_waypoint(self, x, y, altitude):
        """Queue a local x, y position, with altitude relative to takeoff."""
        land = altitude <= LAND_BELOW
        if not land:
            self.cruise_altitude = altitude
        self.queue.append(((x, y, self.home[2] + self.cruise_altitude), land))
        self.get_logger().info(
            f'Queued waypoint ({x:.1f}, {y:.1f}) at {self.cruise_altitude:.1f} m'
            + (', then land.' if land else '.'))

    def _on_clear(self, _request, response):
        self.queue.clear()
        self.active = None
        if self.phase is Phase.FLYING:
            self.goal = tuple(self.setpoint)
        elif self.phase is Phase.PAUSED:
            self.goal = self.position
        response.success = True
        response.message = 'Waypoints cleared.'
        return response

    def on_start(self):
        self.goal = self.from_home(0.0, 0.0, self.hover_altitude)

    def step(self):
        if not self.climbed:
            self.climbed = self.reached_goal(self.tolerance)
        elif self.active is None:
            if self.queue:
                self.active = self.queue.popleft()
                self.goal = self.active[0]
        elif self.reached_goal(self.tolerance):
            self.get_logger().info('Waypoint reached.')
            land = self.active[1]
            self.active = None
            if land:
                self.land()


def main(args=None):
    run(DynamicWaypoints, args)
