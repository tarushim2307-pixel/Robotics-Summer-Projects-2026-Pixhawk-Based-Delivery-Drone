"""Start the PX4 simulator with Gazebo and the x500 drone."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'px4_dir', default_value=str(Path.home() / 'PX4-Autopilot'),
            description='PX4-Autopilot source folder'),
        DeclareLaunchArgument('model', default_value='gz_x500', description='PX4 make target'),
        ExecuteProcess(
            cmd=['make', 'px4_sitl', LaunchConfiguration('model')],
            cwd=LaunchConfiguration('px4_dir'), output='screen', emulate_tty=True),
    ])
