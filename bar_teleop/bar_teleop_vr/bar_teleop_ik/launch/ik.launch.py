"""Start the independent MoveIt IK/FK services without robot hardware."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import xacro


def _launch(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    description = xacro.process_file(
        value('model'), mappings={'emit_ros2_control': 'false', 'mode': value('robot_mode')},
    ).toxml()
    return [Node(
        package='bar_teleop_ik', executable='ik_solver', name='ik_solver',
        namespace=value('namespace'), output='screen',
        parameters=[{
            'robot_description': ParameterValue(description, value_type=str),
            'base_link': value('base_link'),
            'left_tip': value('left_tip'),
            'right_tip': value('right_tip'),
            'use_sim_time': False,
        }],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('model', default_value=PathJoinSubstitution([
            FindPackageShare('lite_urdf'), 'urdf', 'lite.urdf.xacro'])),
        DeclareLaunchArgument(
            'robot_mode', default_value='arms_grippers', choices=['arms', 'arms_grippers']),
        DeclareLaunchArgument('base_link', default_value='world_root'),
        DeclareLaunchArgument('left_tip', default_value='left_gripper_tip_middle_link'),
        DeclareLaunchArgument('right_tip', default_value='right_gripper_tip_middle_link'),
        OpaqueFunction(function=_launch),
    ])
