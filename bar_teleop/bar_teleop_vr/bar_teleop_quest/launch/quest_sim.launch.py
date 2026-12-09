"""Quest input and RViz kinematic simulation, with hardware mode rejected."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    path = os.path.join(get_package_share_directory('bar_teleop_vr'), 'launch', 'vr.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='simulation', choices=['simulation']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(path),
            launch_arguments={'device': 'quest', 'mode': 'simulation'}.items()),
    ])
