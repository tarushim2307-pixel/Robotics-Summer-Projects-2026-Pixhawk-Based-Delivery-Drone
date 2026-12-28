"""Hover and fly to waypoints published on /add_waypoint."""

from delivery_drone.launch_common import mission_launch


def generate_launch_description():
    return mission_launch('dynamic_waypoints')
