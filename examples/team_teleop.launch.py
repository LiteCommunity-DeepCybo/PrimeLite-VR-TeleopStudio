"""Include the teleoperation stack from a team's own ROS 2 launch package."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('device', default_value='pico', choices=['pico', 'quest']),
        DeclareLaunchArgument(
            'mode', default_value='preview', choices=['preview', 'simulation', 'hardware']),
        DeclareLaunchArgument('start_device', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('publish_tf', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('tf_frame_prefix', default_value=''),
    ]
    teleop = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('bar_teleop_vr'), 'launch', 'vr.launch.py',
        ])),
        launch_arguments={
            key: LaunchConfiguration(key)
            for key in ('namespace', 'device', 'mode', 'start_device', 'rviz',
                        'publish_tf', 'tf_frame_prefix')
        }.items(),
    )
    return LaunchDescription([*arguments, teleop])
