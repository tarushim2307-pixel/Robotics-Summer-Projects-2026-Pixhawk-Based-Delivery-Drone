"""Building blocks shared by the launch files."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def mavros_actions():
    """Return the MAVROS arguments and the action that starts MAVROS."""
    return [
        DeclareLaunchArgument(
            'fcu_url', default_value='udp://:14540@127.0.0.1:14557',
            description='Flight controller link. PX4 SITL by default; '
                        'for a USB Pixhawk use /dev/ttyACM0:57600'),
        DeclareLaunchArgument(
            'gcs_url', default_value='', description='Optional ground station link'),
        DeclareLaunchArgument(
            'start_mavros', default_value='true',
            description='Set to false if MAVROS is already running'),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(
                get_package_share_directory('mavros') + '/launch/px4.launch'),
            launch_arguments={
                'fcu_url': LaunchConfiguration('fcu_url'),
                'gcs_url': LaunchConfiguration('gcs_url'),
            }.items(),
            condition=IfCondition(LaunchConfiguration('start_mavros'))),
    ]


def mission_launch(executable, float_args=None, bool_args=None, extra_actions=()):
    """Return a launch description for MAVROS plus one mission node.

    float_args and bool_args map node parameters to (default, description), and
    become launch arguments. Everything else comes from the config file.
    """
    float_args = float_args or {}
    bool_args = {
        'auto_arm': ('false', 'Arm and switch to OFFBOARD automatically. '
                              'Meant for simulation; keep false on the real drone'),
        **(bool_args or {}),
    }
    arguments = {**float_args, **bool_args}
    overrides = {
        name: ParameterValue(
            LaunchConfiguration(name), value_type=float if name in float_args else bool)
        for name in arguments
    }
    default_config = get_package_share_directory('delivery_drone') + '/config/missions.yaml'
    return LaunchDescription([
        *mavros_actions(),
        DeclareLaunchArgument(
            'config', default_value=default_config, description='Mission parameter file'),
        *(DeclareLaunchArgument(name, default_value=str(default), description=text)
          for name, (default, text) in arguments.items()),
        *extra_actions,
        Node(
            package='delivery_drone', executable=executable, output='screen',
            parameters=[LaunchConfiguration('config'), overrides]),
    ])
