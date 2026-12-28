"""Pick up a parcel and deliver it."""

from delivery_drone.launch_common import mission_launch
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Carries the simulated gripper's attach and detach messages to Gazebo.
    gripper_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[f'/parcel/{action}@std_msgs/msg/Empty]gz.msgs.Empty'
                   for action in ('attach', 'detach')],
        condition=IfCondition(LaunchConfiguration('simulation')))

    return mission_launch(
        'pick_and_place',
        float_args={
            'pick_x': (2.0, 'Pickup, metres east of takeoff'),
            'pick_y': (0.0, 'Pickup, metres north of takeoff'),
            'drop_x': (4.0, 'Drop-off, metres east of takeoff'),
            'drop_y': (2.0, 'Drop-off, metres north of takeoff'),
        },
        bool_args={'simulation': ('false', 'Also drive the Gazebo parcel and gripper')},
        extra_actions=[gripper_bridge])
