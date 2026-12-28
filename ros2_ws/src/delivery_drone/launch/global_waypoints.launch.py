"""Hover and fly to GPS waypoints published on /add_global_waypoint."""

from delivery_drone.launch_common import mission_launch


def generate_launch_description():
    return mission_launch('global_waypoints')
