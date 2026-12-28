"""Fly a fixed list of waypoints, then land."""

from delivery_drone.offboard_mission import OffboardMission, run


class WaypointMission(OffboardMission):
    def __init__(self):
        super().__init__('waypoint_mission')
        # Flat list of x, y, z triples in metres, relative to the takeoff point.
        flat = self.declare_parameter('waypoints', [
            0.0, 0.0, 5.0,
            5.0, 0.0, 5.0,
            5.0, 5.0, 5.0,
            0.0, 5.0, 5.0,
            0.0, 0.0, 5.0,
        ]).value
        self.tolerance = self.declare_parameter('tolerance', 0.2).value
        if not flat or len(flat) % 3:
            raise ValueError('waypoints must be a non-empty list of x, y, z triples')
        self.waypoints = [tuple(flat[i:i + 3]) for i in range(0, len(flat), 3)]
        self.index = 0

    def on_start(self):
        self.goal = self.from_home(*self.waypoints[0])

    def step(self):
        if not self.reached_goal(self.tolerance):
            return
        self.get_logger().info(f'Reached waypoint {self.index + 1}/{len(self.waypoints)}.')
        self.index += 1
        if self.index == len(self.waypoints):
            self.land()
        else:
            self.goal = self.from_home(*self.waypoints[self.index])


def main(args=None):
    run(WaypointMission, args)
