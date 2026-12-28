"""Arm, climb, hold and land. The drone arms itself as soon as this starts."""

from delivery_drone.launch_common import mavros_actions
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = {
        'target_altitude': ('10.0', 'Metres above the takeoff point'),
        'hold_time': ('10.0', 'Seconds to hover before landing'),
    }
    return LaunchDescription([
        *mavros_actions(),
        *(DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in arguments.items()),
        Node(package='delivery_drone_cpp', executable='altitude_hold_node', output='screen',
             parameters=[{name: ParameterValue(LaunchConfiguration(name), value_type=float)
                          for name in arguments}]),
    ])
