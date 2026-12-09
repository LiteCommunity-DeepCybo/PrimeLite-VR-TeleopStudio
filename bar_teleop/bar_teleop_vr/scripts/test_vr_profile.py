"""Pure profile/config checks; no ROS nodes, CAN traffic or motor movement."""

from dataclasses import asdict, replace
import json
import math
from pathlib import Path

import pytest
from bar_teleop_vr.vr_teleop import ARM_GAIN_DEFAULTS
from vr_profile import (
    ARM_JOINTS, dropped_legacy_gains, GRIPPER_JOINTS, load_hardware_config,
    load_profile, PARAMETER_FIELDS, PROFILE_FORMAT, save_profile, SessionOptions,
    STANDARD_TOPICS, validate_options, write_ros_config,
)
import yaml


@pytest.fixture
def hardware(tmp_path):
    config = {
        'buses': {'can_interface_left': 'can0', 'can_interface_right': 'can1'},
        'joints': {'arm_joints': list(ARM_JOINTS), 'gripper_joints': list(GRIPPER_JOINTS)},
    }
    directions = (-1, -1, 1, -1, 1, -1, -1, 1, -1, 1, -1, 1, 1, -1)
    calibration = {name: {'id': 11 + i if i < 7 else 21 + i - 7,
                          'direction': directions[i], 'homing_offset': 0.0}
                   for i, name in enumerate(ARM_JOINTS)}
    calibration.update({name: {'id': 18 + 10 * i, 'direction': -1,
                               'homing_offset': 0., 'interface_type': 'gripper_opening',
                               'closed_position': 0.0, 'open_position': math.radians(330.)}
                        for i, name in enumerate(GRIPPER_JOINTS)})
    config_path, calibration_path = tmp_path / 'hardware.yaml', tmp_path / 'calibration.yaml'

    def write():
        config_path.write_text(yaml.safe_dump(config), encoding='utf-8')
        calibration_path.write_text(yaml.safe_dump(calibration), encoding='utf-8')

    write()
    options = SessionOptions(mode='hardware', hardware_config='hardware.yaml',
                             calibration_file='calibration.yaml')
    return options, config, calibration, write, tmp_path


def test_simulation_defaults_need_no_robot_files(tmp_path):
    result = validate_options(SessionOptions(), tmp_path)
    assert result.mode == 'simulation' and result.connection == 'usb'
    assert result.hardware_config == result.calibration_file == ''
    assert result.calibration_method == 'ii_pose'
    assert result.parameters == {item.key: item.default for item in PARAMETER_FIELDS}
    assert result.parameters['max_joint_speed'] == 2.5
    assert result.parameters['max_gripper_speed'] == 0.03
    assert result.parameters['return_duration_s'] == 5.0
    assert result.parameters['return_side_abduct_deg'] == 80.0
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('changes', [
    {'mode': 'preview'}, {'device': 'steamvr'}, {'connection': 'bluetooth'},
    {'robot_mode': 'arms_neck'}, {'rviz': 'false'}, {'serial': 123},
    {'ik_backend': 'unknown_solver'},
    {'calibration_method': 't_pose'}, {'calibration_method': None},
])
def test_invalid_session_layout_is_rejected(tmp_path, changes):
    with pytest.raises(ValueError):
        validate_options(replace(SessionOptions(), **changes), tmp_path)


def test_pico_wifi_and_quest_usb_remain_distinct(tmp_path):
    assert validate_options(SessionOptions(connection='wifi'), tmp_path).connection == 'wifi'
    assert validate_options(SessionOptions(device='quest'), tmp_path).connection == 'usb'


@pytest.mark.parametrize('key, value', [
    ('position_scale', float('nan')), ('max_joint_speed', float('inf')),
    ('max_gripper_speed', -0.01), ('filter_tau_s', 0), ('publish_rate_hz', 29),
    ('publish_rate_hz', 201), ('arm_stiffness_shoulder_pitch', True),
    ('arm_damping_elbow_pitch', 'invalid'), ('arm_stiffness_wrist_yaw', 200.01),
    ('gripper_stiffness', None),
    ('return_duration_s', 0.99), ('return_duration_s', 30.01),
    ('return_side_abduct_deg', -0.01), ('return_side_abduct_deg', 90.01),
])
def test_bad_numeric_parameters_are_rejected(tmp_path, key, value):
    with pytest.raises(ValueError):
        validate_options(SessionOptions(parameters={key: value}), tmp_path)


@pytest.mark.parametrize('duration,side_angle', [(1.0, 0.0), (30.0, 90.0)])
def test_return_parameter_boundaries_reach_ros_yaml(tmp_path, duration, side_angle):
    options = SessionOptions(parameters={
        'return_duration_s': duration, 'return_side_abduct_deg': side_angle})
    path = write_ros_config(options, tmp_path / 'session.yaml')
    parameters = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    assert parameters['return_duration_s'] == duration
    assert parameters['return_side_abduct_deg'] == side_angle


def test_gui_numeric_strings_normalize_but_unknown_controls_are_not_silently_ignored(tmp_path):
    normalized = validate_options(SessionOptions(parameters={'position_scale': '1.5'}), tmp_path)
    assert normalized.parameters['position_scale'] == 1.5
    for key in ('orientation_weight', 'gravity_comp', 'arm_torque_limit', 'command_topic'):
        with pytest.raises(ValueError, match='不支持'):
            validate_options(SessionOptions(parameters={key: 1}), tmp_path)


def test_valid_hardware_normalizes_paths_and_preserves_controller_order(hardware):
    options, config, _, write, root = hardware
    config['joints']['arm_joints'].reverse()
    config['joints']['gripper_joints'].reverse()
    write()
    normalized = validate_options(options, root)
    assert Path(normalized.hardware_config) == root / 'hardware.yaml'
    assert Path(normalized.calibration_file) == root / 'calibration.yaml'
    actual = load_hardware_config(normalized.hardware_config, normalized.robot_mode)
    assert actual['joints'] == config['joints']


def test_arms_only_requires_14_offsets_and_no_gripper_endpoints(hardware):
    options, config, calibration, write, root = hardware
    del config['joints']['gripper_joints']
    for name in GRIPPER_JOINTS:
        del calibration[name]
    write()
    assert validate_options(replace(options, robot_mode='arms'), root).robot_mode == 'arms'
    with pytest.raises(ValueError, match='gripper_joints'):
        validate_options(options, root)


@pytest.mark.parametrize('mutation', ['missing_arm', 'duplicate_arm', 'extra_arm', 'bad_gripper'])
def test_hardware_requires_exact_canonical_enabled_inventory(hardware, mutation):
    options, config, _, write, root = hardware
    arms = config['joints']['arm_joints']
    if mutation == 'missing_arm':
        arms.pop()
    elif mutation == 'duplicate_arm':
        arms[-1] = arms[0]
    elif mutation == 'extra_arm':
        arms.append('neck_yaw')
    else:
        config['joints']['gripper_joints'] = ['left_gripper', 'left_gripper']
    write()
    with pytest.raises(ValueError, match='规范关节'):
        validate_options(options, root)


@pytest.mark.parametrize('value', [None, '', '../can0', 'can 0', 'x' * 16])
def test_hardware_bus_names_match_actual_launch_schema(hardware, value):
    options, config, _, write, root = hardware
    config['buses']['can_interface_left'] = value
    write()
    with pytest.raises(ValueError, match='can_interface_left'):
        validate_options(options, root)


def test_hardware_without_selected_complete_calibration_is_rejected(tmp_path):
    with pytest.raises(ValueError, match='必须选择'):
        validate_options(SessionOptions(mode='hardware'), tmp_path)


@pytest.mark.parametrize('value', [None, float('nan'), float('inf'), False])
def test_nonfinite_or_missing_arm_calibration_is_rejected(hardware, value):
    options, _, calibration, write, root = hardware
    calibration[ARM_JOINTS[0]]['homing_offset'] = value
    write()
    with pytest.raises(ValueError, match='homing_offset'):
        validate_options(options, root)


@pytest.mark.parametrize('opened', [0.0, 0.5e-6, 1e-6, float('nan')])
def test_gripper_endpoints_cannot_trigger_driver_identity_fallback(hardware, opened):
    options, _, calibration, write, root = hardware
    calibration['left_gripper'].update(closed_position=0.0, open_position=opened)
    write()
    with pytest.raises(ValueError, match='left_gripper'):
        validate_options(options, root)


def test_finite_gripper_endpoints_cannot_overflow_their_mapping_span(hardware):
    options, _, calibration, write, root = hardware
    calibration['left_gripper'].update(closed_position=1e308, open_position=-1e308)
    write()
    with pytest.raises(ValueError, match='left_gripper'):
        validate_options(options, root)


@pytest.mark.parametrize('closed,opened', [(0.0042, 0.), (.049, 0.), (0., 1.)])
def test_subthreshold_or_reversed_legacy_gripper_cannot_connect_hardware(
        hardware, closed, opened):
    options, _, calibration, write, root = hardware
    calibration['left_gripper'].update(closed_position=closed, open_position=opened)
    write()
    before = (root / 'calibration.yaml').read_bytes()
    with pytest.raises(ValueError, match='禁止连接真机.*left_gripper'):
        validate_options(options, root)
    assert (root / 'calibration.yaml').read_bytes() == before
    # An explicitly arm-only connection has no gripper actuator and must still
    # validate all 14 arm identities while ignoring the preserved gripper.
    assert validate_options(replace(options, robot_mode='arms'), root).robot_mode == 'arms'


@pytest.mark.parametrize('name,key,value', [
    ('left_shoulder_pitch', 'id', 21),
    ('right_wrist_pitch', 'direction', 1),
    ('left_gripper', 'id', 28),
    ('right_gripper', 'direction', 1),
    ('left_shoulder_roll', 'id', True),
    ('left_shoulder_roll', 'homing_offset', '0.1'),
    ('left_shoulder_pitch', 'interface_type', 'gripper_opening'),
    ('left_shoulder_pitch', 'interface_type', 'invalid'),
    ('left_gripper', 'interface_type', 'joint_position'),
])
def test_calibration_must_match_the_actual_hardware_model(hardware, name, key, value):
    options, _, calibration, write, root = hardware
    calibration[name][key] = value
    write()
    with pytest.raises(ValueError, match=name):
        validate_options(options, root)


@pytest.mark.parametrize('key', ['id', 'direction', 'homing_offset'])
def test_arm_entries_without_hardware_identity_are_not_accepted(hardware, key):
    options, _, calibration, write, root = hardware
    del calibration['left_shoulder_pitch'][key]
    write()
    with pytest.raises(ValueError, match='left_shoulder_pitch'):
        validate_options(options, root)


def test_hardware_yaml_must_exist_and_cannot_be_old_json(hardware):
    options, _, calibration, _, root = hardware
    with pytest.raises(ValueError, match='无法读取'):
        validate_options(replace(options, calibration_file='missing.yaml'), root)
    (root / 'old.json').write_text(json.dumps(calibration), encoding='utf-8')
    with pytest.raises(ValueError, match='旧版 JSON'):
        validate_options(replace(options, calibration_file='old.json'), root)


def test_duplicate_yaml_joint_entries_are_rejected(hardware):
    options, _, _, _, root = hardware
    path = root / 'calibration.yaml'
    with path.open('a', encoding='utf-8') as stream:
        stream.write(f'\n{ARM_JOINTS[0]}:\n  homing_offset: 3.0\n')
    with pytest.raises(ValueError, match='重复'):
        validate_options(options, root)


def test_hardware_helper_can_validate_before_first_calibration_exists(hardware):
    options, _, _, _, root = hardware
    (root / 'calibration.yaml').unlink()
    assert load_hardware_config(root / options.hardware_config, 'arms_grippers')
    with pytest.raises(ValueError, match='无法读取'):
        validate_options(options, root)


def test_ros_config_contains_only_supported_startup_parameters_and_fixed_topics(tmp_path):
    target = tmp_path / 'nested/session.yaml'
    options = SessionOptions(parameters={'position_scale': 1.5, 'max_joint_speed': 0.6})
    assert write_ros_config(options, target) == target
    parameters = yaml.safe_load(target.read_text())['/**']['ros__parameters']
    assert parameters['position_scale'] == 1.5 and parameters['max_joint_speed'] == 0.6
    assert {key: parameters[key] for key in STANDARD_TOPICS} == STANDARD_TOPICS
    assert parameters['mode'] == 'simulation' and parameters['simulation_auto_enable'] is True
    assert parameters['enabled'] is False
    expected = ({item.key for item in PARAMETER_FIELDS} | set(STANDARD_TOPICS)
                | {'mode', 'enabled', 'simulation_auto_enable', 'ik_backend'})
    assert set(parameters) == expected
    write_ros_config(replace(options, mode='hardware'), target)
    parameters = yaml.safe_load(target.read_text())['/**']['ros__parameters']
    assert parameters['enabled'] is parameters['simulation_auto_enable'] is False


def test_invalid_ros_parameters_do_not_overwrite_previous_file(tmp_path):
    target = tmp_path / 'session.yaml'
    target.write_text('original', encoding='utf-8')
    with pytest.raises(ValueError):
        write_ros_config(SessionOptions(parameters={'command_topic': '/other'}), target)
    assert target.read_text() == 'original'


def test_gui_profile_roundtrip_preserves_preferences_but_always_selects_simulation(tmp_path):
    path = tmp_path / 'lite_config/vr_gui.json'
    options = SessionOptions(mode='hardware', device='quest', serial='ABC123',
                             robot_mode='arms', hardware_config='robot.yaml',
                             calibration_file='robot_cal.yaml', rviz=False,
                             parameters={'position_scale': 1.4})
    original = asdict(options)
    assert save_profile(original, path) == path
    saved = json.loads(path.read_text())
    assert saved['format'] == PROFILE_FORMAT and saved['mode'] == 'simulation'
    saved['mode'] = 'hardware'
    path.write_text(json.dumps(saved), encoding='utf-8')
    restored = load_profile(path)
    assert restored['mode'] == 'simulation'
    assert restored['device'] == 'quest' and restored['serial'] == 'ABC123'
    assert restored['robot_mode'] == 'arms' and restored['rviz'] is False
    assert restored['parameters']['position_scale'] == 1.4
    assert 'format' not in restored
    assert not list(path.parent.glob('.vr_gui.json.*'))


def test_missing_profile_is_default_and_does_not_write_files(tmp_path):
    result = load_profile(tmp_path / 'missing.json')
    assert result['mode'] == 'simulation' and result['device'] == 'pico'
    assert not list(tmp_path.iterdir())


@pytest.mark.parametrize('method', ['ii_pose', 'range'])
def test_calibration_method_roundtrips_as_a_gui_option_only(tmp_path, method):
    path = tmp_path / 'vr_gui.json'
    options = SessionOptions(calibration_method=method)
    save_profile(asdict(options), path)
    saved = json.loads(path.read_text())
    assert saved['version'] == 1 and saved['calibration_method'] == method
    loaded = load_profile(path)
    assert loaded['calibration_method'] == method
    ros_path = write_ros_config(SessionOptions(**loaded), tmp_path / 'session.yaml')
    ros = yaml.safe_load(ros_path.read_text())['/**']['ros__parameters']
    assert 'calibration_method' not in ros


def test_old_v1_profile_without_method_uses_ii_pose_without_changing_existing_yaml(tmp_path):
    calibration = tmp_path / 'calibration.yaml'
    original = 'left_shoulder_pitch:\n  homing_offset: 0.123\n'
    calibration.write_text(original)
    path = tmp_path / 'vr_gui.json'
    path.write_text(json.dumps({'format': PROFILE_FORMAT, 'version': 1,
                                'calibration_file': str(calibration)}))
    assert load_profile(path)['calibration_method'] == 'ii_pose'
    assert calibration.read_text() == original


def test_profile_rejects_an_unknown_calibration_method(tmp_path):
    path = tmp_path / 'vr_gui.json'
    path.write_text(json.dumps({'format': PROFILE_FORMAT, 'version': 1,
                                'calibration_method': 'automatic'}))
    with pytest.raises(ValueError, match='标定方式'):
        load_profile(path)


@pytest.mark.parametrize('text', [
    '{broken', '[]', '{"robot_profile":"black01","arm_speed":60}',
    '{"format":"lite_ros2_vr_gui","version":999}',
])
def test_corrupted_or_old_upstream_profile_is_never_imported(tmp_path, text):
    path = tmp_path / 'vr_gui.json'
    path.write_text(text, encoding='utf-8')
    with pytest.raises(ValueError):
        load_profile(path)


def test_old_saved_parameters_get_independent_simulation_response_defaults(tmp_path):
    path = tmp_path / 'vr_gui.json'
    path.write_text(json.dumps({
        'format': PROFILE_FORMAT, 'version': 1, 'mode': 'simulation',
        'parameters': {'max_joint_speed': .8, 'filter_tau_s': .04}}))
    loaded = load_profile(path)
    parameters = loaded['parameters']
    assert parameters['max_joint_speed'] == .8
    assert parameters['filter_tau_s'] == .04
    assert parameters['simulation_max_joint_speed'] == 1.8
    assert parameters['simulation_max_translation_speed'] == 1.5
    assert parameters['simulation_max_rotation_speed'] == 7.0
    assert parameters['simulation_filter_tau_s'] == .01
    # The staged return runs on wall-clock time, so its speed bound is only a
    # guard against a mis-set duration rather than a rate the route must fit in.
    assert parameters['max_return_joint_speed'] == 3.0
    options = SessionOptions(**loaded)
    destination = tmp_path / 'session.yaml'
    write_ros_config(options, destination)
    ros = yaml.safe_load(destination.read_text())['/**']['ros__parameters']
    assert ros['simulation_max_joint_speed'] == 1.8
    assert ros['simulation_filter_tau_s'] == .01
    # Switching modes cannot turn the simulation limit into a physical robot limit.
    write_ros_config(replace(options, mode='hardware'), destination)
    ros = yaml.safe_load(destination.read_text())['/**']['ros__parameters']
    assert ros['max_joint_speed'] == .8 and ros['filter_tau_s'] == .04
    assert ros['mode'] == 'hardware'


def test_existing_custom_simulation_values_are_preserved_and_new_fields_filled(tmp_path):
    path = tmp_path / 'vr_gui.json'
    path.write_text(json.dumps({
        'format': PROFILE_FORMAT, 'version': 1,
        'parameters': {'simulation_max_joint_speed': 1.7,
                       'max_return_joint_speed': .4, 'return_duration_s': 12.}}))
    params = load_profile(path)['parameters']
    assert params['simulation_max_joint_speed'] == 1.7
    assert params['max_return_joint_speed'] == .4
    assert params['return_duration_s'] == 12.
    assert params['simulation_max_return_joint_speed'] == 3.0
    assert params['simulation_max_translation_speed'] == 1.5
    assert params['simulation_return_duration_s'] == 3.


def test_a_profile_saved_before_per_joint_gains_still_loads(tmp_path):
    """Dropping the whole profile would lose every other tuned value."""
    path = tmp_path / 'vr_gui.json'
    path.write_text(json.dumps({
        'format': PROFILE_FORMAT, 'version': 1,
        'parameters': {'stiffness': 20.0, 'damping': 2.0,
                       'gripper_stiffness': 24.0, 'gripper_damping': 3.0,
                       'max_joint_speed': 1.5, 'return_duration_s': 7.0}}))
    loaded = load_profile(path)
    parameters = loaded['parameters']
    # Everything else survives.
    assert parameters['max_joint_speed'] == 1.5
    assert parameters['return_duration_s'] == 7.0
    assert parameters['gripper_stiffness'] == 24.0
    # The flat arm gains are replaced by the ported per-joint table, and the
    # GUI is told, so a soft arm cannot silently keep a return from finishing.
    assert 'stiffness' not in parameters and 'damping' not in parameters
    assert parameters['arm_stiffness_shoulder_pitch'] == 90.0
    assert parameters['arm_stiffness_wrist_pitch'] == 35.0
    assert dropped_legacy_gains(path) == ('stiffness', 'damping')


def test_a_current_profile_reports_no_dropped_gains(tmp_path):
    path = tmp_path / 'vr_gui.json'
    save_profile({'mode': 'simulation', 'parameters': {}}, path)
    assert dropped_legacy_gains(path) == ()
    write_ros_config(SessionOptions(parameters={}), tmp_path / 'ros.yaml')
    ros = yaml.safe_load((tmp_path / 'ros.yaml').read_text())['/**']['ros__parameters']
    assert ros['arm_stiffness_shoulder_pitch'] == 90.0
    assert ros['arm_damping_elbow_pitch'] == 4.0
    assert 'stiffness' not in ros and 'damping' not in ros


def test_profile_gains_match_motion_command_defaults(tmp_path):
    path = write_ros_config(SessionOptions(), tmp_path / 'session.yaml')
    params = yaml.safe_load(path.read_text())['/**']['ros__parameters']
    for suffix, (kp, kd) in ARM_GAIN_DEFAULTS.items():
        assert params['arm_stiffness_' + suffix] == kp
        assert params['arm_damping_' + suffix] == kd


@pytest.mark.parametrize('device', ['pico', 'quest', 'pico4u', 'pico5', 'quest3', 'quest3s'])
@pytest.mark.parametrize('connection', ['wifi', 'usb'])
def test_model_and_connection_are_preserved(tmp_path, device, connection):
    result = validate_options(SessionOptions(device=device, connection=connection), tmp_path)
    assert (result.device, result.connection) == (device, connection)


def test_backend_is_written_to_ros_and_saved_profile(tmp_path):
    options = SessionOptions(ik_backend='moveit')
    path = write_ros_config(options, tmp_path / 'vr.yaml')
    assert yaml.safe_load(path.read_text())['/**']['ros__parameters']['ik_backend'] == 'moveit'
    path = save_profile({'ik_backend': 'moveit'}, tmp_path / 'profile.json')
    assert load_profile(path)['ik_backend'] == 'moveit'


@pytest.mark.parametrize('prefix', ['install-vr', 'install-vr/bar_bringup_lite'])
def test_missing_legacy_install_inventory_uses_local_port_binding(tmp_path, monkeypatch, prefix):
    import vr_paths
    monkeypatch.setattr(vr_paths, 'ROOT', tmp_path)
    bound = tmp_path / 'lite_config' / 'can_ports.yaml'
    bound.parent.mkdir()
    bound.write_text('buses: {}')
    old = tmp_path / prefix / 'share/bar_bringup_lite/config/lite_hardware.yaml'
    stored = save_profile({'hardware_config': str(old)}, tmp_path / 'profile.json')
    assert load_profile(stored)['hardware_config'] == str(bound)
    old.parent.mkdir(parents=True)
    old.write_text('buses: {}')
    assert load_profile(stored)['hardware_config'] == str(old)
    custom = tmp_path / 'my-can.yaml'
    save_profile({'hardware_config': str(custom)}, stored)
    assert load_profile(stored)['hardware_config'] == str(custom)
