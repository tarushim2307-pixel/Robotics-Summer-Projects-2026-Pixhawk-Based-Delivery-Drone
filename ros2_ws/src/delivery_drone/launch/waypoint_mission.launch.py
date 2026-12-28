"""Fly the waypoint list from config/missions.yaml, then land."""

from delivery_drone.launch_common import mission_launch


def generate_launch_description():
    return mission_launch('waypoint_mission')
