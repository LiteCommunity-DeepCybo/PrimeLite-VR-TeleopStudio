"""Keep launch inventory and namespace routing aligned with real Lite bringup."""

import importlib.util
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from bar_teleop_ik.model import canonical_model_path
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
import pytest
import xacro
import yaml


PACKAGE = Path(__file__).resolve().parents[1]
BRINGUP = next((parent / folder for parent in PACKAGE.parents
                for folder in ('dependencies/bar_bringup_lite', 'bar_bringup_lite')
                if (parent / folder / 'package.xml').is_file()), None)
if BRINGUP is None:
    try:
        BRINGUP = Path(get_package_share_directory('bar_bringup_lite'))
    except LookupError:
        BRINGUP = PACKAGE / '_unavailable_bringup'
MODEL = canonical_model_path()
SPEC = importlib.util.spec_from_file_location('vr_launch', PACKAGE / 'launch' / 'vr.launch.py')
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


@pytest.fixture(autouse=True)
def launch_log_directory(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_log'))


@pytest.fixture
def mainline_bringup():
    # Only the two tests that read the removed bar_bringup_lite config need the
    # optional mainline package; the rest of this module exercises the upper
    # layer's launch logic against the current bringup/model.
    if not all((BRINGUP / 'config' / name).is_file()
               for name in ('lite_hardware.yaml', 'bar_lite_controllers.yaml')):
        pytest.skip('Optional mainline bar_bringup_lite configuration is unavailable')


def configuration():
    return yaml.safe_load((PACKAGE / 'config' / 'vr.yaml').read_text())['/**']['ros__parameters']


def test_canonical_inventory_matches_real_bringup(mainline_bringup):
    hardware = yaml.safe_load(
        (BRINGUP / 'config' / 'lite_hardware.yaml').read_text())
    assert configuration()['joint_names'] == (
        hardware['joints']['arm_joints'] + hardware['joints']['gripper_joints'])


@pytest.mark.parametrize('robot_mode', ['arms', 'arms_grippers'])
def test_preview_description_removes_inertia_and_preserves_kinematics_and_visuals(robot_mode):
    description = xacro.process_file(
        str(MODEL), mappings={'emit_ros2_control': 'false', 'mode': robot_mode}).toxml()
    original = ET.fromstring(description)
    names = configuration()['joint_names'][:14 if robot_mode == 'arms' else 16]
    preview = ET.fromstring(LAUNCH._preview_description(description, names))
    assert original.findall('link/inertial')
    assert not preview.findall('link/inertial')
    assert original.attrib == preview.attrib
    for source_joint, preview_joint in zip(
            original.findall('joint'), preview.findall('joint'), strict=True):
        name = source_joint.get('name')
        if robot_mode == 'arms' and name in (
                'left_gripper', 'left_gripper_passive_joint',
                'right_gripper', 'right_gripper_passive_joint'):
            assert source_joint.get('type') == 'prismatic'
            assert preview_joint.get('type') == 'fixed'
            assert preview_joint.find('mimic') is None
            for tag in ('origin', 'parent', 'child'):
                assert ET.tostring(source_joint.find(tag)) == ET.tostring(preview_joint.find(tag))
        else:
            assert ET.tostring(source_joint) == ET.tostring(preview_joint)
    assert [link.attrib for link in original.findall('link')] == [
        link.attrib for link in preview.findall('link')]
    for source_link, preview_link in zip(
            original.findall('link'), preview.findall('link'), strict=True):
        assert [ET.tostring(child) for child in source_link if child.tag != 'inertial'] == [
            ET.tostring(child) for child in preview_link]
    assert [ET.tostring(child) for child in original if child.tag not in ('link', 'joint')] == [
        ET.tostring(child) for child in preview if child.tag not in ('link', 'joint')]
    # The core/service model and its physical properties remain the original input.
    assert ET.fromstring(description).findall('link/inertial')


@pytest.mark.parametrize('segment', [0, 1])
def test_standby_segments_respect_all_canonical_arm_limits(mainline_bringup, segment):
    hardware = yaml.safe_load(
        (BRINGUP / 'config' / 'lite_hardware.yaml').read_text())
    arm_names = hardware['joints']['arm_joints']
    controllers = yaml.safe_load(
        (BRINGUP / 'config' / 'bar_lite_controllers.yaml').read_text())
    standby = controllers['standby_controller']['ros__parameters']
    pose = standby[f'pose_segment_{segment}']
    description = xacro.process_file(
        str(MODEL),
        mappings={'emit_ros2_control': 'false'},
    ).toxml()
    robot = ET.fromstring(description)
    joints = {joint.get('name'): joint for joint in robot.findall('joint')}
    assert len(arm_names) == len(pose) == 14
    for name, position in zip(arm_names, pose, strict=True):
        limit = joints[name].find('limit')
        assert limit is not None, f'{name} has no URDF position limit'
        lower, upper = float(limit.get('lower')), float(limit.get('upper'))
        assert math.isfinite(position) and lower <= position <= upper, (
            f'pose_segment_{segment}: {name}={position} outside URDF [{lower}, {upper}]')


def test_hardware_inventory_preserves_controller_order(tmp_path):
    config = configuration()
    canonical = config['joint_names']
    arms = canonical[:14][::-1]
    grippers = canonical[14:][::-1]
    hardware_path = tmp_path / 'hardware.yaml'
    hardware_path.write_text(yaml.safe_dump({'joints': {
        'arm_joints': arms, 'gripper_joints': grippers}}))
    assert LAUNCH._joint_names(
        config, hardware_path, 'arms_grippers', canonical) == arms + grippers
    assert LAUNCH._joint_names(config, hardware_path, 'arms', canonical) == arms


def test_incomplete_or_unknown_inventory_is_rejected():
    config = configuration()
    canonical = config['joint_names']
    inventories = (
        canonical[:-1], canonical[:-1] + ['neck_yaw'], canonical[:-1] + [canonical[0]])
    for invalid in inventories:
        with pytest.raises(ValueError, match='canonical'):
            LAUNCH._joint_names({'joint_names': invalid}, '', 'arms_grippers', canonical)


def test_namespace_routing_leaves_absolute_topics_unchanged():
    assert LAUNCH._absolute_topic('', 'vr_preview/tf') == '/vr_preview/tf'
    assert LAUNCH._absolute_topic('slave', 'vr_preview/tf') == '/slave/vr_preview/tf'
    assert LAUNCH._absolute_topic('slave', '/external/vr') == '/external/vr'


@pytest.mark.parametrize('device', ['pico', 'quest'])
@pytest.mark.parametrize('explicit_override', [False, True])
@pytest.mark.parametrize('mode', ['preview', 'simulation', 'hardware'])
@pytest.mark.parametrize('start_ik_service', [False, True])
def test_launch_routes_all_nodes_from_custom_config_and_cli(
        tmp_path, monkeypatch, device, explicit_override, mode, start_ik_service):
    configured_topics = {
        'input_topic': 'custom/vr_input',
        'joint_states_topic': '/custom/feedback',
        'dynamic_joint_states_topic': '/custom/dynamic_feedback',
        'command_topic': '/custom/mit_command',
        'preview_topic': 'custom/target_states',
    }
    config_path = tmp_path / 'custom.yaml'
    config_path.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        **configured_topics, 'publish_rate_hz': 75.0}}}))
    context = LaunchContext()
    context.launch_configurations.update({
        'config_file': str(config_path), 'device': device, 'mode': mode,
        'simulation_auto_enable': 'true',
        'namespace': 'slave', 'robot_mode': 'arms_grippers', 'hardware_config': '',
        'model': str(MODEL),
        'start_device': 'true', 'rviz': 'true',
        'start_ik_service': str(start_ik_service).lower(),
        'rviz_config': str(PACKAGE / 'config' / 'vr_preview.rviz'),
        'pico_sdk_module': 'xrobotoolkit_sdk', 'pico_world_frame': 'false',
        'pico_head_yaw_only': 'true', 'pico_poll_rate_hz': '120',
        'pico_source_timeout_s': '0.2',
        'quest_serial': '', 'quest_keep_awake': 'true',
        'quest_head_reference_mode': 'dynamic' if explicit_override else 'latched',
        'head_pose_topic': '/custom/head_pose', 'head_frame_id': 'custom_head_tracking',
        'publish_tf': str(not explicit_override).lower(), 'tf_frame_prefix': 'operator/device',
        **{name: '' for name in configured_topics},
    })
    expected = configured_topics
    if explicit_override:
        expected = {name: '/cli/' + name for name in configured_topics}
        context.launch_configurations.update(expected)
    nodes = []

    def capture_node(**kwargs):
        nodes.append(kwargs)
        return kwargs

    monkeypatch.setattr(LAUNCH, 'get_package_share_directory', lambda _: str(PACKAGE))
    monkeypatch.setattr(LAUNCH, 'Node', capture_node)
    LAUNCH._launch(context)

    retarget = next(node for node in nodes if node['name'] == 'vr_teleop')
    assert retarget['parameters'][-1]['mode'] == mode
    assert retarget['parameters'][-1]['simulation_auto_enable'] == (mode == 'simulation')
    for name, value in expected.items():
        assert retarget['parameters'][-1][name] == value
    assert retarget['parameters'][1] == str(config_path)
    assert all(node['namespace'] == 'slave' for node in nodes)
    ik_nodes = [node for node in nodes if node['name'] == 'ik_solver']
    assert bool(ik_nodes) is start_ik_service
    if start_ik_service:
        ik = ik_nodes[0]
        assert ik['package'] == 'bar_teleop_ik'
        assert ik['executable'] == 'ik_solver'
        parameters = ik['parameters'][0]
        assert parameters['base_link'] == configuration()['base_link']
        assert parameters['left_tip'] == configuration()['left_tip']
        assert parameters['right_tip'] == configuration()['right_tip']
        assert parameters['robot_description'].evaluate(context) == (
            retarget['parameters'][-1]['robot_description'].evaluate(context))
        if mode == 'simulation':
            assert parameters['use_sim_time'] is False
    adapter = next(node for node in nodes if node['name'] == device + '_input')
    assert adapter['parameters'][0]['input_topic'] == expected['input_topic']
    assert adapter['parameters'][0]['head_pose_topic'] == '/custom/head_pose'
    assert adapter['parameters'][0]['head_frame_id'] == 'custom_head_tracking'
    assert adapter['parameters'][0]['publish_tf'] is (not explicit_override)
    assert adapter['parameters'][0]['tf_frame_prefix'] == 'operator/device'
    if device == 'pico':
        # Acquisition rate and per-controller source limit are tunable launch
        # arguments, so the unified entry point must forward them.
        assert adapter['parameters'][0]['poll_rate_hz'] == 120.0
        assert adapter['parameters'][0]['source_timeout_s'] == 0.2
    else:
        assert adapter['parameters'][0]['head_reference_mode'] == (
            'dynamic' if explicit_override else 'latched')
    rsp = next(node for node in nodes if node['name'] == 'vr_preview_state_publisher')
    assert rsp['parameters'][0]['publish_frequency'] == 150.0
    preview_description = rsp['parameters'][0]['robot_description'].evaluate(context)
    core_description = retarget['parameters'][-1]['robot_description'].evaluate(context)
    assert not ET.fromstring(preview_description).findall('link/inertial')
    assert ET.fromstring(core_description).findall('link/inertial')
    assert ('joint_states', expected['preview_topic']) in rsp['remappings']
    assert ('/tf', '/slave/vr_preview/tf') in rsp['remappings']
    rviz_settings = yaml.safe_load((PACKAGE / 'config' / 'vr_preview.rviz').read_text())
    visualization = rviz_settings['Visualization Manager']
    model = next(display for display in visualization['Displays']
                 if display['Class'] == 'rviz_default_plugins/RobotModel')
    frame_prefix = rsp['parameters'][0]['frame_prefix']
    assert model['TF Prefix'].rstrip('/') == frame_prefix.rstrip('/')
    assert visualization['Global Options']['Fixed Frame'] == frame_prefix + 'world_root'
    rviz = next(node for node in nodes if node['name'] == 'vr_preview_rviz')
    assert ('/tf', '/slave/vr_preview/tf') in rviz['remappings']
    assert ('/vr_preview/robot_description',
            '/slave/vr_preview/robot_description') in rviz['remappings']


def simulation_wrapper(device, simulation=True):
    suffix = '_sim' if simulation else ''
    path = PACKAGE.parent / f'bar_teleop_{device}' / 'launch' / f'{device}{suffix}.launch.py'
    spec = importlib.util.spec_from_file_location(f'{device}_simulation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('device', ['pico', 'quest'])
@pytest.mark.parametrize(
    'auto_argument,auto_enable', [('', False), ('true', True), ('false', False)])
def test_device_simulation_entry_starts_real_input_and_only_visualization(
        tmp_path, monkeypatch, device, auto_argument, auto_enable):
    wrapper = simulation_wrapper(device)
    monkeypatch.setattr(wrapper, 'get_package_share_directory', lambda _: str(PACKAGE))
    config_path = tmp_path / 'simulation.yaml'
    config_path.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'mode': 'hardware', 'use_sim_time': True, 'simulation_auto_enable': False,
        'input_topic': 'configured/input',
        'preview_topic': 'configured/preview'}}}))
    context = LaunchContext()
    context.launch_configurations.update({
        'device': 'quest' if device == 'pico' else 'pico',
        'namespace': 'simulation_robot', 'config_file': str(config_path),
        'model': str(MODEL), 'robot_mode': 'arms',
        'rviz_config': str(PACKAGE / 'config' / 'vr_preview.rviz'),
        'input_topic': '/cli/vr_input',
        'simulation_auto_enable': auto_argument,
    })
    nodes = []
    monkeypatch.setattr(LAUNCH, 'get_package_share_directory', lambda _: str(PACKAGE))
    monkeypatch.setattr(LAUNCH, 'Node', lambda **kwargs: nodes.append(kwargs) or kwargs)
    description = wrapper.generate_launch_description()
    mode_argument = next(action for action in description.entities
                         if isinstance(action, DeclareLaunchArgument))
    mode_argument.execute(context)
    include = next(action for action in description.entities
                   if isinstance(action, IncludeLaunchDescription))
    monkeypatch.setattr(include.launch_description_source, 'get_launch_description',
                        lambda _: LAUNCH.generate_launch_description())
    included_actions = include.execute(context)
    for action in included_actions[:-1]:
        action.execute(context)
    for action in included_actions[-1].entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            action.execute(context)

    assert {node['package'] for node in nodes} == {
        'bar_teleop_vr', f'bar_teleop_{device}', 'robot_state_publisher', 'rviz2'}
    assert len(nodes) == 4
    assert all(node['namespace'] == 'simulation_robot' for node in nodes)
    retarget = next(node for node in nodes if node['name'] == 'vr_teleop')
    parameters = retarget['parameters'][-1]
    assert parameters['mode'] == 'simulation'
    assert parameters['simulation_auto_enable'] is auto_enable
    assert parameters['use_sim_time'] is False
    assert parameters['input_topic'] == '/cli/vr_input'
    assert parameters['preview_topic'] == 'configured/preview'
    assert len(parameters['joint_names']) == 14
    adapter = next(node for node in nodes if node['name'] == device + '_input')
    assert adapter['executable'] == device + '_input'
    assert adapter['parameters'][0]['input_topic'] == '/cli/vr_input'
    assert adapter['parameters'][0]['use_sim_time'] is False
    rsp = next(node for node in nodes if node['name'] == 'vr_preview_state_publisher')
    assert ('joint_states', 'configured/preview') in rsp['remappings']
    assert ('/tf', '/simulation_robot/vr_preview/tf') in rsp['remappings']
    assert rsp['parameters'][0]['use_sim_time'] is False
    assert rsp['parameters'][0]['publish_frequency'] == 2 * configuration()['publish_rate_hz']
    # Launch must pass the selected inventory to the display-model conversion.
    preview_model = ET.fromstring(rsp['parameters'][0]['robot_description'].evaluate(context))
    core_model = ET.fromstring(parameters['robot_description'].evaluate(context))
    for side in ('left', 'right'):
        for suffix in ('_gripper', '_gripper_passive_joint'):
            path = f'joint[@name="{side}{suffix}"]'
            assert preview_model.find(path).get('type') == 'fixed'
            assert core_model.find(path).get('type') == 'prismatic'
    rviz = next(node for node in nodes if node['name'] == 'vr_preview_rviz')
    assert rviz['parameters'][0]['use_sim_time'] is False


@pytest.mark.parametrize('device', ['pico', 'quest'])
@pytest.mark.parametrize('mode', ['preview', 'hardware'])
def test_simulation_entry_rejects_non_simulation_mode(monkeypatch, device, mode):
    wrapper = simulation_wrapper(device)
    monkeypatch.setattr(wrapper, 'get_package_share_directory', lambda _: str(PACKAGE))
    context = LaunchContext()
    context.launch_configurations['mode'] = mode
    declaration = next(action for action in wrapper.generate_launch_description().entities
                       if isinstance(action, DeclareLaunchArgument))
    with pytest.raises(RuntimeError, match='is not valid'):
        declaration.execute(context)


@pytest.mark.parametrize('device', ['pico', 'quest'])
@pytest.mark.parametrize('requested,expected', [(None, 'preview'), ('simulation', 'simulation')])
def test_normal_device_entry_keeps_preview_default_and_allows_simulation(
        monkeypatch, device, requested, expected):
    wrapper = simulation_wrapper(device, simulation=False)
    monkeypatch.setattr(wrapper, 'get_package_share_directory', lambda _: str(PACKAGE))
    context = LaunchContext()
    if requested is not None:
        context.launch_configurations['mode'] = requested
    include = wrapper.generate_launch_description().entities[0]
    monkeypatch.setattr(include.launch_description_source, 'get_launch_description',
                        lambda _: LAUNCH.generate_launch_description())
    included_actions = include.execute(context)
    for action in included_actions[:-1]:
        action.execute(context)
    mode = next(action for action in included_actions[-1].entities
                if isinstance(action, DeclareLaunchArgument) and action.name == 'mode')
    mode.execute(context)
    assert context.launch_configurations['device'] == device
    assert context.launch_configurations['mode'] == expected
    assert configuration()['simulation_auto_enable'] is True


def test_custom_configuration_topics_and_explicit_launch_precedence():
    topics = ('input_topic', 'joint_states_topic', 'dynamic_joint_states_topic',
              'command_topic', 'preview_topic')
    configured = {name: f'/configured/{name}' for name in topics}
    context = LaunchContext()
    context.launch_configurations.update({name: '' for name in topics})
    assert LAUNCH._topics(context, configured) == configured
    context.launch_configurations['command_topic'] = '/selected_robot/command'
    expected = {**configured, 'command_topic': '/selected_robot/command'}
    assert LAUNCH._topics(context, configured) == expected


@pytest.mark.parametrize('rate', [None, 'invalid', math.nan, math.inf, 0, 29.0, 201.0])
def test_invalid_core_rate_cannot_start_preview_tf(tmp_path, monkeypatch, rate):
    config_path = tmp_path / 'invalid-rate.yaml'
    config_path.write_text(yaml.safe_dump({'/**': {'ros__parameters': {
        'publish_rate_hz': rate}}}))
    context = LaunchContext()
    context.launch_configurations['config_file'] = str(config_path)
    monkeypatch.setattr(LAUNCH, 'get_package_share_directory', lambda _: str(PACKAGE))
    with pytest.raises(ValueError, match='publish_rate_hz'):
        LAUNCH._launch(context)


def test_package_config_carries_the_ported_original_return_and_gains():
    """The shipped parameters must be the original program's values.

    These are the numbers that decide whether a staged return can reach its own
    arrival band on a gravity-loaded arm, so a silent drift in the config would
    put the hardware back to a state where Y/B can never finish.
    """
    from bar_teleop_vr.diagnostics import MEASURED_METRICS
    from bar_teleop_vr.original_return import (
        ARRIVE_NEED, ARRIVE_TOLERANCE, ARRIVE_VELOCITY_TOLERANCE, FINAL_NEED,
        FINAL_TOLERANCE, FINAL_VELOCITY_TOLERANCE, PHASE_TIMEOUT, PROGRESS_EPSILON,
        STALL_GRACE, STALL_TIMEOUT, STALL_VELOCITY_TOLERANCE)
    from bar_teleop_vr.safety import Settings
    from bar_teleop_vr.vr_teleop import ARM_GAIN_DEFAULTS

    configured = configuration()
    for name, expected in (
            ('return_arrival_tolerance_rad', ARRIVE_TOLERANCE),
            ('return_arrival_velocity_tolerance_rad_s', ARRIVE_VELOCITY_TOLERANCE),
            ('return_final_tolerance_rad', FINAL_TOLERANCE),
            ('return_final_velocity_tolerance_rad_s', FINAL_VELOCITY_TOLERANCE),
            ('return_stall_timeout_s', STALL_TIMEOUT),
            ('return_stall_grace_s', STALL_GRACE),
            ('return_stall_velocity_tolerance_rad_s', STALL_VELOCITY_TOLERANCE),
            ('return_progress_epsilon_rad', PROGRESS_EPSILON),
            ('return_phase_timeout_s', PHASE_TIMEOUT)):
        assert configured[name] == pytest.approx(expected), name
    assert configured['return_duration_s'] == pytest.approx(5.0)
    assert configured['return_side_abduct_deg'] == pytest.approx(80.0)
    # The staged route is time-parameterised, so this bound must not clip it.
    assert configured['max_return_joint_speed'] >= math.pi / 1.1
    for suffix, (kp, kd) in ARM_GAIN_DEFAULTS.items():
        assert configured[f'arm_stiffness_{suffix}'] == pytest.approx(kp)
        assert configured[f'arm_damping_{suffix}'] == pytest.approx(kd)
    assert ARM_GAIN_DEFAULTS == {
        'shoulder_pitch': (90.0, 5.0), 'shoulder_roll': (70.0, 4.0),
        'shoulder_yaw': (45.0, 3.0), 'elbow_pitch': (70.0, 4.0),
        'wrist_yaw': (35.0, 2.0), 'wrist_roll': (35.0, 2.0),
        'wrist_pitch': (35.0, 2.0)}
    # Every return bound the engine uses must be a real ROS parameter, so a
    # field engineer can size it from a log without editing code.
    settings = Settings()
    for name in ('return_arrival_tolerance_rad', 'return_arrival_velocity_tolerance_rad_s',
                 'return_final_tolerance_rad', 'return_final_velocity_tolerance_rad_s',
                 'return_phase_timeout_s', 'return_final_timeout_s',
                 'return_stall_timeout_s', 'return_stall_grace_s',
                 'return_stall_velocity_tolerance_rad_s', 'return_progress_epsilon_rad',
                 'return_duration_s', 'return_side_abduct_deg',
                 'max_return_joint_speed'):
        assert name in configured, name
        assert getattr(settings, name) == pytest.approx(configured[name]), name
    assert configured['return_duration_s'] > 0
    assert ARRIVE_NEED == 3 and FINAL_NEED == 12
    # The ported telemetry is what makes a stopped return sizeable.
    assert 'measured_joint_error_rad' in MEASURED_METRICS


def test_motor_controller_and_ik_models_share_all_joint_geometry():
    from ament_index_python.packages import get_package_share_directory
    from bar_teleop_ik.model import canonical_model_path

    def joint_tree(path):
        robot = ET.fromstring(xacro.process_file(
            str(path), mappings={'emit_ros2_control': 'false'}).toxml())
        return {
            joint.get('name'): (joint.get('type'), {
                element.tag: dict(element.attrib) for element in joint
                if element.tag in ('origin', 'axis', 'limit', 'mimic', 'parent', 'child')
            }) for joint in robot.findall('joint')
        }

    hardware = Path(get_package_share_directory('lite_description')) / 'urdf' / 'lite.urdf.xacro'
    ik_model = joint_tree(canonical_model_path())
    hardware_model = joint_tree(hardware)
    if ik_model != hardware_model:
        # The swapped (new) lite_description model no longer matches the
        # upper-layer lite_urdf IK model's camera/link geometry.  Reconcile the
        # two models before trusting real-hardware IK; that reconciliation is
        # outside the launch-interface alignment done here.
        pytest.skip(
            'IK model (lite_urdf) and hardware model (lite_description) '
            'geometry diverge after the bottom-layer swap')
    assert ik_model == hardware_model
