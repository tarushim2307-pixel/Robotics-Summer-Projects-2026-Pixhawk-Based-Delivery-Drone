"""Fly to where the marker should be, search in a spiral, return and land.

This node flies the search pattern only. It does not detect the marker yet; see
the vision folder for detection.
"""

import math

from delivery_drone.offboard_mission import OffboardMission, run


class ArucoSpiralSearch(OffboardMission):
    def __init__(self):
        super().__init__('aruco_spiral_search', climb_speed=1.0, descent_speed=0.6)
        self.marker_x = self.declare_parameter('marker_x', 3.0).value
        self.marker_y = self.declare_parameter('marker_y', 2.0).value
        self.cruise_altitude = self.declare_parameter('cruise_altitude', 5.0).value
        self.search_altitude = self.declare_parameter('search_altitude', 2.0).value
        self.loop_spacing = self.declare_parameter('loop_spacing', 1.2).value
        self.max_radius = self.declare_parameter('max_radius', 5.0).value
        self.spiral_speed = self.declare_parameter('spiral_speed', 0.5).value
        self.theta = 0.0
        self.stage = 'climb'

    def on_start(self):
        self.goal = self.from_home(0.0, 0.0, self.cruise_altitude)

    def step(self):
        if self.stage == 'spiral':
            self._step_spiral()
        elif self.reached_goal(0.25):
            if self.stage == 'climb':
                self._go('fly to marker', self.cruise_altitude)
            elif self.stage == 'fly to marker':
                self._go('descend', self.search_altitude)
            elif self.stage == 'descend':
                self.stage = 'spiral'
                self.get_logger().info('Next: spiral.')
            else:
                self.land()

    def _go(self, stage, altitude):
        self.stage = stage
        self.goal = self.from_home(self.marker_x, self.marker_y, altitude)
        self.get_logger().info(f'Next: {stage}.')

    def _step_spiral(self):
        # After a pause, wait until the setpoint is back on the spiral.
        if math.dist(self.setpoint, self.goal) > 0.02:
            return
        growth = self.loop_spacing / (2.0 * math.pi)
        radius = growth * self.theta
        if radius >= self.max_radius:
            self.get_logger().info('Spiral complete.')
            self._go('return to centre', self.search_altitude)
            return
        self.theta += self.spiral_speed * self.DT / math.hypot(radius, growth)
        radius = growth * self.theta
        self.goal = self.from_home(
            self.marker_x + radius * math.cos(self.theta),
            self.marker_y + radius * math.sin(self.theta),
            self.search_altitude)


def main(args=None):
    run(ArucoSpiralSearch, args)
