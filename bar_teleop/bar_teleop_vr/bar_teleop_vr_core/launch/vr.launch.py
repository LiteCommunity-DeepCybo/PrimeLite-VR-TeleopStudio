"""PICO/Quest input -> canonical Lite IK -> RViz target / optional Lite MotionCommand."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import xacro
import yaml


def _value(context, name):
    return LaunchConfiguration(name).perform(context)


def _boolean(context, name):
    value = _value(context, name).lower()
    if value not in ('true', 'false'):
        raise ValueError(f'{name} must be true or false, got {value!r}')
    return value == 'true'


def _absolute_topic(namespace, topic):
    if topic.startswith('/'):
        return topic
    return '/' + '/'.join(part for part in (namespace, topic) if part)


def _topics(context, defaults):
    return {name: _value(context, name) or defaults[name] for name in (
        'input_topic', 'joint_states_topic', 'dynamic_joint_states_topic',
        'command_topic', 'preview_topic')}


def _preview_description(description, joint_names):
    # The isolated RSP/RViz model has no dynamics; keep the IK model intact.
    robot = ET.fromstring(description)
    for link in robot.findall('link'):
        for inertial in link.findall('inertial'):
            link.remove(inertial)
    # The arms-only inventory has no gripper JointState. Its display fingers
    # must therefore use static transforms at the model's zero opening; leaving
    # them movable would disconnect both the driven finger and its mimic in TF.
    # This is only the isolated visualization model, never the IK/collision model
    # or a fabricated hardware state. Controlled grippers retain their mimic.
    unobserved = {'left_gripper', 'right_gripper'} - set(joint_names)
    for joint in robot.findall('joint'):
        mimic = joint.find('mimic')
        if (joint.get('name') in unobserved
                or mimic is not None and mimic.get('joint') in unobserved):
            joint.set('type', 'fixed')
            for child in list(joint):
                if child.tag in ('axis', 'limit', 'mimic', 'dynamics'):
                    joint.remove(child)
    return ET.tostring(robot, encoding='unicode')


def _joint_names(config, hardware_config, robot_mode, canonical):
    arms = [name for name in canonical if name not in ('left_gripper', 'right_gripper')]
    grippers = ['left_gripper', 'right_gripper']
    expected = arms + (grippers if robot_mode == 'arms_grippers' else [])
    if hardware_config:
        with Path(hardware_config).expanduser().open(encoding='utf-8') as stream:
            hardware = yaml.safe_load(stream) or {}
        inventory = hardware.get('joints', {})
        selected = list(inventory.get('arm_joints', []))
        if robot_mode == 'arms_grippers':
            selected += list(inventory.get('gripper_joints', []))
    else:
        selected = list(config['joint_names'])
        if robot_mode == 'arms':
            selected = [name for name in selected if name not in grippers]
    if len(selected) != len(expected) or set(selected) != set(expected):
        raise ValueError(
            f'Configuration must contain exactly the canonical {robot_mode} joints; '
            f'expected {expected}, got {selected}')
    return selected


def _launch(context):
    package_share = Path(get_package_share_directory('bar_teleop_vr'))
    with (package_share / 'config' / 'vr.yaml').open(encoding='utf-8') as stream:
        defaults = yaml.safe_load(stream)['/**']['ros__parameters']
    config_path = Path(_value(context, 'config_file')).expanduser()
    with config_path.open(encoding='utf-8') as stream:
        configured = yaml.safe_load(stream)['/**']['ros__parameters']
    config = {**defaults, **configured}
    try:
        publish_rate = float(config['publish_rate_hz'])
    except (TypeError, ValueError) as exc:
        raise ValueError('publish_rate_hz must be finite and in [30, 200]') from exc
    if not math.isfinite(publish_rate) or not 30.0 <= publish_rate <= 200.0:
        raise ValueError('publish_rate_hz must be finite and in [30, 200]')
    auto_enable = (config['simulation_auto_enable']
                   if not _value(context, 'simulation_auto_enable')
                   else _boolean(context, 'simulation_auto_enable'))
    if not isinstance(auto_enable, bool):
        raise ValueError('simulation_auto_enable must be a YAML boolean or true/false argument')

    device = _value(context, 'device')
    mode = _value(context, 'mode')
    namespace = _value(context, 'namespace').strip('/')
    robot_mode = _value(context, 'robot_mode')
    joints = _joint_names(
        config, _value(context, 'hardware_config'), robot_mode, defaults['joint_names'])
    description = xacro.process_file(
        _value(context, 'model'),
        mappings={'emit_ros2_control': 'false', 'mode': robot_mode},
    ).toxml()

    topics = _topics(context, config)
    preview_tf = _absolute_topic(namespace, 'vr_preview/tf')
    preview_tf_static = _absolute_topic(namespace, 'vr_preview/tf_static')
    preview_description = _absolute_topic(namespace, 'vr_preview/robot_description')
    clock_params = {'use_sim_time': False} if mode == 'simulation' else {}
    retarget_params = {
        **topics,
        **clock_params,
        'mode': mode,
        'device': device,
        'enabled': False,
        'simulation_auto_enable': mode == 'simulation' and auto_enable,
        'joint_names': joints,
        'robot_description': ParameterValue(description, value_type=str),
    }
    actions = [
        LogInfo(msg=(
            f'[bar_teleop_vr] device={device} mode={mode} namespace=/{namespace}; '
            f'input={_absolute_topic(namespace, topics["input_topic"])}; '
            f'{"measured hardware display" if mode in ("hardware", "policy") else "target preview"}='
            f'{_absolute_topic(namespace, topics["preview_topic"])}')),
        Node(
            package='bar_teleop_vr', executable='vr_teleop', name='vr_teleop',
            namespace=namespace, output='screen',
            parameters=[str(package_share / 'config' / 'vr.yaml'), str(config_path),
                        retarget_params],
        ),
        # This TF tree is isolated from the live robot tree, even in hardware
        # mode. Hardware RViz shows authenticated measured positions, including
        # calibration faults; other modes show targets. Bringup owns live TF.
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='vr_preview_state_publisher', namespace=namespace, output='screen',
            parameters=[{
                **clock_params,
                'robot_description': ParameterValue(
                    _preview_description(description, joints), value_type=str),
                'frame_prefix': 'vr_preview/',
                # RSP is event-driven: this is an upper bound, not another
                # timer. A 2x ceiling lets every core frame through despite
                # timer jitter around the nominal period; source stamps stay intact.
                'publish_frequency': 2.0 * publish_rate,
            }],
            remappings=[
                ('joint_states', topics['preview_topic']),
                ('robot_description', preview_description),
                ('/tf', preview_tf),
                ('/tf_static', preview_tf_static),
            ],
        ),
    ]
    if _boolean(context, 'start_ik_service'):
        # External callers may reuse the same model through a ROS service.
        # The time-critical VR loop uses this package's library in process.
        actions.append(Node(
            package='bar_teleop_ik', executable='ik_solver', name='ik_solver',
            namespace=namespace, output='screen',
            parameters=[{
                **clock_params,
                'robot_description': ParameterValue(description, value_type=str),
                **{key: config[key] for key in ('base_link', 'left_tip', 'right_tip')},
            }],
        ))
    if _boolean(context, 'start_device'):
        device_params = {
            **clock_params, 'input_topic': topics['input_topic'],
            'head_pose_topic': _value(context, 'head_pose_topic'),
            'head_frame_id': _value(context, 'head_frame_id'),
            'publish_tf': _boolean(context, 'publish_tf'),
            'tf_frame_prefix': _value(context, 'tf_frame_prefix'),
        }
        if device == 'pico':
            device_params.update({
                'sdk_module': _value(context, 'pico_sdk_module'),
                'world_frame': _boolean(context, 'pico_world_frame'),
                'head_yaw_only': _boolean(context, 'pico_head_yaw_only'),
                'poll_rate_hz': float(_value(context, 'pico_poll_rate_hz')),
                'source_timeout_s': float(_value(context, 'pico_source_timeout_s')),
            })
        else:
            device_params.update({
                'serial': _value(context, 'quest_serial'),
                'keep_awake': _boolean(context, 'quest_keep_awake'),
                'head_reference_mode': _value(context, 'quest_head_reference_mode'),
            })
        actions.append(Node(
            package=f'bar_teleop_{device}', executable=f'{device}_input',
            name=f'{device}_input', namespace=namespace, output='screen',
            parameters=[device_params],
        ))
    if _boolean(context, 'rviz'):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='vr_preview_rviz',
            namespace=namespace, output='screen',
            parameters=[clock_params],
            arguments=['-d', _value(context, 'rviz_config')],
            remappings=[
                ('/tf', preview_tf),
                ('/tf_static', preview_tf_static),
                ('/vr_preview/robot_description', preview_description),
            ],
        ))
    return actions


def generate_launch_description():
    package_share = FindPackageShare('bar_teleop_vr')
    description_share = FindPackageShare('lite_urdf')
    arguments = [
        DeclareLaunchArgument('device', default_value='pico', choices=['pico', 'quest']),
        DeclareLaunchArgument(
            'mode', default_value='preview', choices=['preview', 'simulation', 'hardware', 'policy']),
        DeclareLaunchArgument(
            'simulation_auto_enable', default_value='', choices=['', 'true', 'false'],
            description='Override simulation auto-enable from config_file (default true).'),
        DeclareLaunchArgument('namespace', default_value='', description='Robot ROS namespace.'),
        DeclareLaunchArgument(
            'config_file', default_value=PathJoinSubstitution([
                package_share, 'config', 'vr.yaml']),
            description='Custom ROS parameter YAML, merged over package defaults.'),
        DeclareLaunchArgument(
            'robot_mode', default_value='arms_grippers', choices=['arms', 'arms_grippers']),
        DeclareLaunchArgument(
            'hardware_config', default_value='',
            description='Optional real bringup hardware YAML; '
                        'overrides controller joint ordering.'),
        DeclareLaunchArgument(
            'model', default_value=PathJoinSubstitution([
                description_share, 'urdf', 'lite.urdf.xacro'])),
        DeclareLaunchArgument('start_device', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'start_ik_service', default_value='false', choices=['true', 'false'],
            description='Expose the MoveIt IK/FK services for other ROS clients.'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('input_topic', default_value='',
                              description='Override input topic from config_file.'),
        DeclareLaunchArgument('head_pose_topic', default_value='vr/head_pose',
                              description='Fresh headset PoseStamped telemetry, independent of hands.'),
        DeclareLaunchArgument('head_frame_id', default_value='vr_head_tracking',
                              description='Device tracking-origin frame prefix for headset poses.'),
        DeclareLaunchArgument('publish_tf', default_value='true', choices=['true', 'false'],
                              description='Broadcast fresh head and controller tracking poses on /tf.'),
        DeclareLaunchArgument('tf_frame_prefix', default_value='',
                              description='TF child prefix; empty uses namespace/device.'),
        DeclareLaunchArgument('joint_states_topic', default_value='',
                              description='Override feedback topic from config_file.'),
        DeclareLaunchArgument('dynamic_joint_states_topic', default_value='',
                              description='Reserved compatibility parameter; unused by the current bringup.'),
        DeclareLaunchArgument('command_topic', default_value='',
                              description='Override Lite bridge MotionCommand topic from config_file.'),
        DeclareLaunchArgument('preview_topic', default_value='',
                              description='Override target preview topic from config_file.'),
        DeclareLaunchArgument(
            'rviz_config', default_value=PathJoinSubstitution([
                package_share, 'config', 'vr_preview.rviz'])),
        DeclareLaunchArgument('pico_sdk_module', default_value='xrobotoolkit_sdk'),
        DeclareLaunchArgument(
            'pico_world_frame', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument(
            'pico_head_yaw_only', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'pico_poll_rate_hz', default_value='90',
            description='PICO native snapshot poll rate in Hz (1..500).'),
        DeclareLaunchArgument(
            'pico_source_timeout_s', default_value='0.15',
            description='Per-controller source age limit in seconds.'),
        DeclareLaunchArgument('quest_serial', default_value=''),
        DeclareLaunchArgument('quest_keep_awake', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument(
            'quest_head_reference_mode', default_value='latched', choices=['latched', 'dynamic'],
            description='Quest control reference: latched horizontal head frame per clutch '
                        '(requires valid headset tracking), or legacy dynamic full head frame.'),
    ]
    return LaunchDescription([*arguments, OpaqueFunction(function=_launch)])
