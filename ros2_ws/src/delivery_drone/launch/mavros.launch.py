"""Start only MAVROS, connected to PX4."""

from delivery_drone.launch_common import mavros_actions
from launch import LaunchDescription


def generate_launch_description():
    return LaunchDescription(mavros_actions())
