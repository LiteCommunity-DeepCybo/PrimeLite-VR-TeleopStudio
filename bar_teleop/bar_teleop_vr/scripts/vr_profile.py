"""ROS GUI options, explicit units, strict hardware checks and local profiles.

Only existing core parameters are exposed. Applying them requires a new ROS
session. This module never starts processes, changes CAN interfaces, calibrates
motors or executes a return-to-zero motion.
"""

from dataclasses import asdict, dataclass, field, replace
import json
import math
import os
from pathlib import Path
import re
import tempfile

import yaml


@dataclass(frozen=True)
class ParameterField:
    key: str
    label: str
    default: float
    minimum: float
    maximum: float
    unit: str


PARAMETER_FIELDS = (
    ParameterField('position_scale', '手柄位置倍率', 1.4, 0.1, 3.0, '倍'),
    ParameterField('simulation_max_joint_speed', '仿真跟随最大关节速度', 1.8, 0.05, math.pi, 'rad/s'),
    ParameterField('simulation_filter_tau_s', '仿真目标平滑时间', 0.01, 0.005, 1.0, 's'),
    ParameterField('simulation_max_translation_speed', '仿真末端最大平移速度', 1.5, 0.05, 2.0, 'm/s'),
    ParameterField('simulation_max_rotation_speed', '仿真末端最大旋转速度', 7.0, 0.1, 10.0, 'rad/s'),
    ParameterField('simulation_max_return_joint_speed', '仿真回零最大关节速度', 3.0, 0.05,
                   math.pi, 'rad/s'),
    ParameterField('simulation_return_acceleration', '仿真回零最大加速度', 4.0, 0.1, 10.0, 'rad/s²'),
    ParameterField('simulation_return_duration_s', '仿真回零节奏（180° 行程）', 3.0, 1.0, 30.0, 's'),
    ParameterField('return_arrival_tolerance_rad', '回零分段到位容差', math.radians(8.0),
                   0.005, 0.5, 'rad'),
    ParameterField('return_final_tolerance_rad', '回零终点到位容差', math.radians(3.0),
                   0.005, 0.5, 'rad'),
    ParameterField('return_stall_timeout_s', '回零无进展放弃时间', 1.0, 0.2, 30.0, 's'),
    ParameterField('return_phase_timeout_s', '回零分段超时', 3.0, 0.5, 60.0, 's'),
    ParameterField('return_final_timeout_s', '回零终点超时', 5.0, 0.5, 60.0, 's'),
    ParameterField('ik_posture_weight', '自然肩肘姿态偏好', 0.1, 0.0, 1.0, '权重'),
    ParameterField('elbow_swivel_left', '左肘方向偏好', 0.0, -60.0, 60.0, '°'),
    ParameterField('elbow_swivel_right', '右肘方向偏好', 0.0, -60.0, 60.0, '°'),
    ParameterField('max_joint_speed', '真机跟随最大关节速度', 2.5, 0.05, math.pi, 'rad/s'),
    ParameterField('max_translation_speed', '真机末端最大平移速度', 1.0, 0.05, 2.0, 'm/s'),
    ParameterField('max_rotation_speed', '真机末端最大旋转速度', 5.0, 0.1, 10.0, 'rad/s'),
    ParameterField('max_gripper_speed', '夹爪最大开口速度', 0.03, 0.001, 0.1, 'm/s'),
    ParameterField('return_duration_s', '真机回零节奏（180° 行程）', 5.0, 1.0, 30.0, 's'),
    ParameterField('max_return_joint_speed', '真机回零最大关节速度', 3.0, 0.05, math.pi, 'rad/s'),
    ParameterField('return_side_abduct_deg', '回零侧展角（0 关闭侧绕）', 80.0, 0.0, 90.0, '°'),
    ParameterField('filter_tau_s', '真机目标平滑时间', 0.01, 0.005, 1.0, 's'),
    ParameterField('publish_rate_hz', 'ROS 输出频率', 50.0, 30.0, 200.0, 'Hz'),
    ParameterField('arm_stiffness_shoulder_pitch', '肩俯仰刚度 kp', 90.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_shoulder_pitch', '肩俯仰阻尼 kd', 5.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('arm_stiffness_shoulder_roll', '肩侧摆刚度 kp', 70.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_shoulder_roll', '肩侧摆阻尼 kd', 4.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('arm_stiffness_shoulder_yaw', '肩偏航刚度 kp', 45.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_shoulder_yaw', '肩偏航阻尼 kd', 3.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('arm_stiffness_elbow_pitch', '肘俯仰刚度 kp', 70.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_elbow_pitch', '肘俯仰阻尼 kd', 4.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('arm_stiffness_wrist_yaw', '腕偏航刚度 kp', 35.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_wrist_yaw', '腕偏航阻尼 kd', 2.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('arm_stiffness_wrist_roll', '腕滚转刚度 kp', 35.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_wrist_roll', '腕滚转阻尼 kd', 2.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('arm_stiffness_wrist_pitch', '腕俯仰刚度 kp', 35.0, 0.0, 200.0, 'N·m/rad'),
    ParameterField('arm_damping_wrist_pitch', '腕俯仰阻尼 kd', 2.0, 0.0, 20.0, 'N·m·s/rad'),
    ParameterField('gripper_stiffness', '夹爪电机刚度（仅真机）', 20.0, 0.0, 100.0, 'MIT kp'),
    ParameterField('gripper_damping', '夹爪电机阻尼（仅真机）', 2.0, 0.0, 10.0, 'MIT kd'),
)
ARM_JOINTS = tuple(f'{side}_{joint}' for side in ('left', 'right') for joint in (
    'shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow_pitch',
    'wrist_yaw', 'wrist_roll', 'wrist_pitch'))
GRIPPER_JOINTS = ('left_gripper', 'right_gripper')
STANDARD_TOPICS = {
    'input_topic': 'vr/input', 'joint_states_topic': 'lite/joint_states',
    'dynamic_joint_states_topic': 'lite/dynamic_joint_states',
    'command_topic': 'lite_bridge/motion_command',
    'preview_topic': 'vr/preview_joint_states',
}
PROFILE_FORMAT = 'lite_ros2_vr_gui'
#: Gains that older profiles stored as one flat value for the whole arm. They
#: are accepted so an existing profile still loads with everything else intact,
#: and then dropped: the per-joint defaults replace them, because the flat low
#: kp is exactly what kept a staged return from reaching its arrival band.
LEGACY_PARAMETER_KEYS = ('stiffness', 'damping')


@dataclass(frozen=True)
class SessionOptions:
    mode: str = 'simulation'
    connection: str = 'usb'
    robot_mode: str = 'arms_grippers'
    hardware_config: str = ''
    calibration_file: str = ''
    rviz: bool = True
    parameters: dict = field(default_factory=dict)
    device: str = 'pico'
    serial: str = ''
    calibration_method: str = 'ii_pose'
    ik_backend: str = 'lite_differential'


def _number(value, label):
    if isinstance(value, bool):
        raise ValueError(f'{label} 必须是有限数值')
    try:
        result = float(value)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{label} 必须是有限数值') from exc
    if not math.isfinite(result):
        raise ValueError(f'{label} 必须是有限数值')
    return result


def _parameters(values):
    if not isinstance(values, dict):
        raise ValueError('parameters 必须是参数字典')
    unknown = (set(values) - {item.key for item in PARAMETER_FIELDS}
               - set(LEGACY_PARAMETER_KEYS))
    if unknown:
        raise ValueError(f'不支持的 GUI 参数：{sorted(unknown, key=str)}')
    result = {}
    for item in PARAMETER_FIELDS:
        number = _number(values.get(item.key, item.default), item.label)
        if not item.minimum <= number <= item.maximum:
            raise ValueError(f'{item.label} 范围为 {item.minimum:g}..{item.maximum:g} {item.unit}')
        result[item.key] = number
    return result


def _normalized(options):
    if not isinstance(options, SessionOptions):
        raise ValueError('会话配置必须是 SessionOptions')
    if options.mode not in ('simulation', 'hardware'):
        raise ValueError('请选择 simulation 仿真或 hardware 真机模式')
    from vr_devices import device_family
    if not device_family(options.device):
        raise ValueError('请选择 PICO 或 Quest')
    if options.connection not in ('usb', 'wifi'):
        raise ValueError('连接方式必须是 usb 或 wifi')
    if options.ik_backend not in ('lite_differential', 'moveit'):
        raise ValueError('IK 后端必须是 lite_differential 或 moveit')
    if options.robot_mode not in ('arms', 'arms_grippers'):
        raise ValueError('机器人模式必须是 arms 或 arms_grippers')
    if options.calibration_method not in ('ii_pose', 'range'):
        raise ValueError('标定方式必须是 ii_pose 或 range')
    if not isinstance(options.rviz, bool):
        raise ValueError('rviz 必须为布尔值')
    for name in ('hardware_config', 'calibration_file', 'serial'):
        if not isinstance(getattr(options, name), str):
            raise ValueError(f'{name} 必须是字符串')
    return replace(options, hardware_config=options.hardware_config.strip(),
                   calibration_file=options.calibration_file.strip(),
                   serial=options.serial.strip(),
                   parameters=_parameters(options.parameters))


class _UniqueLoader(yaml.SafeLoader):
    """Reject duplicated YAML keys rather than hiding earlier calibration values."""


def _unique_mapping(loader, node):
    pairs = loader.construct_pairs(node, deep=True)
    result = {}
    for key, value in pairs:
        if not isinstance(key, (str, int, float, bool, type(None))) or key in result:
            raise ValueError('YAML 包含重复或不支持的键')
        result[key] = value
    return result


_UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, _unique_mapping)


def _yaml_file(path, label):
    if path.suffix.lower() not in ('.yaml', '.yml'):
        raise ValueError(f'{label} 必须是 ROS YAML 文件，不能使用旧版 JSON')
    try:
        result = yaml.load(path.read_text(encoding='utf-8'), Loader=_UniqueLoader)
    except (OSError, UnicodeError, yaml.YAMLError) as exc:
        raise ValueError(f'无法读取{label}：{path}') from exc
    if not isinstance(result, dict):
        raise ValueError(f'{label} 必须包含 YAML 字典')
    return result


def _inventory(values, expected, label):
    if (not isinstance(values, list) or any(not isinstance(value, str) for value in values)
            or len(values) != len(expected) or set(values) != set(expected)):
        raise ValueError(f'{label} 必须完整且唯一地列出规范关节')


def load_hardware_config(path, robot_mode):
    """Validate hardware inventory without requiring an existing calibration file."""
    if robot_mode not in ('arms', 'arms_grippers'):
        raise ValueError('机器人模式必须是 arms 或 arms_grippers')
    hardware = _yaml_file(Path(path), '硬件配置')
    buses, joints = hardware.get('buses'), hardware.get('joints')
    if not isinstance(buses, dict) or not isinstance(joints, dict):
        raise ValueError('硬件配置缺少 buses 或 joints')
    for key in ('can_interface_left', 'can_interface_right'):
        value = buses.get(key)
        if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,15}', value):
            raise ValueError(f'硬件配置缺少有效 buses.{key}')
    _inventory(joints.get('arm_joints'), ARM_JOINTS, 'arm_joints')
    if robot_mode == 'arms_grippers':
        _inventory(joints.get('gripper_joints'), GRIPPER_JOINTS, 'gripper_joints')
    return hardware


def _hardware(options):
    from ament_index_python.packages import get_package_share_directory
    from bar_teleop_vr.calibration import parse_description, validate_mc_entry
    import xacro

    hardware = load_hardware_config(options.hardware_config, options.robot_mode)
    calibration = _yaml_file(Path(options.calibration_file), '机器人标定')
    # Use the same installed xacro and bus selection as real.launch. YAML joint
    # ordering cannot substitute for hardware identity or motor direction.
    try:
        model = Path(get_package_share_directory('lite_description')) / 'urdf/lite.urdf.xacro'
        description = xacro.process_file(str(model), mappings={
            'emit_ros2_control': 'true', 'use_fake_hardware': 'false', 'use_sim': 'false',
            'mode': options.robot_mode, 'calibration_file': '',
            'can_interface_left': hardware['buses']['can_interface_left'],
            'can_interface_right': hardware['buses']['can_interface_right'],
        }).toxml()
        specs = parse_description(description, options.robot_mode)
    except Exception as exc:
        raise ValueError(f'无法核对真机 URDF 标定配置：{exc}') from exc
    for name, spec in specs.items():
        entry = calibration.get(name)
        try:
            validate_mc_entry(spec, entry)
        except ValueError as exc:
            raise ValueError(f'机器人标定未通过，已禁止连接真机：{exc}') from exc


def validate_options(options, root):
    """Normalize a snapshot; hardware mode requires complete ROS calibration."""
    result = _normalized(options)
    paths = {}
    for name in ('hardware_config', 'calibration_file'):
        text = getattr(result, name)
        if text:
            path = Path(text).expanduser()
            paths[name] = str((Path(root) / path if not path.is_absolute() else path).resolve())
    result = replace(result, **paths)
    if result.mode == 'hardware':
        if not result.hardware_config or not result.calibration_file:
            raise ValueError('真机模式必须选择硬件 YAML 和已完成的机器人标定 YAML')
        _hardware(result)
    return result


def _write(path, contents):
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=target.parent,
                                         prefix=f'.{target.name}.', delete=False) as handle:
            temporary = Path(handle.name)
            handle.write(contents)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary, target)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return target


def write_ros_config(options, path):
    """Write only supported startup parameters and the monitor's standard topics."""
    options = _normalized(options)
    parameters = {**options.parameters, **STANDARD_TOPICS, 'mode': options.mode,
                  'ik_backend': options.ik_backend, 'enabled': False, 'simulation_auto_enable': options.mode == 'simulation'}
    contents = yaml.safe_dump({'/**': {'ros__parameters': parameters}},
                              allow_unicode=True, sort_keys=False)
    return _write(path, contents)


def _profile_data(data):
    if not isinstance(data, dict):
        raise ValueError('GUI 配置必须是 JSON 字典')
    keys = SessionOptions.__dataclass_fields__
    payload = {name: value for name, value in data.items() if name in keys}
    payload['mode'] = 'simulation'
    return asdict(_normalized(SessionOptions(**payload)))


def save_profile(data, path):
    """Persist GUI preferences locally; a later startup always selects simulation."""
    payload = {'format': PROFILE_FORMAT, 'version': 1, **_profile_data(data)}
    return _write(path, json.dumps(payload, ensure_ascii=False, allow_nan=False, indent=2) + '\n')


def dropped_legacy_gains(path):
    """Names of flat arm gains a stored profile still carries, if any."""
    try:
        payload = json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, UnicodeError, json.JSONDecodeError):
        return ()
    parameters = payload.get('parameters') if isinstance(payload, dict) else None
    if not isinstance(parameters, dict):
        return ()
    return tuple(key for key in LEGACY_PARAMETER_KEYS if key in parameters)


def load_profile(path):
    """Missing profiles use defaults; old upstream JSON files are never imported."""
    path = Path(path)
    if not path.exists():
        return _profile_data({})
    try:
        payload = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, UnicodeError, json.JSONDecodeError) as exc:
        raise ValueError(f'无法读取 GUI 配置：{path}') from exc
    if (not isinstance(payload, dict) or payload.get('format') != PROFILE_FORMAT
            or payload.get('version') != 1):
        raise ValueError('不是当前 ROS GUI 配置；不会导入旧版遥操参数 JSON')
    from vr_paths import ROOT, default_hardware_config
    old = payload.get('hardware_config')
    if isinstance(old, str) and old:
        selected = Path(old).expanduser()
        selected = selected if selected.is_absolute() else ROOT / selected
        old_share = Path('share/bar_bringup_lite/config/lite_hardware.yaml')
        if selected in (ROOT / 'install-vr' / old_share,
                        ROOT / 'install-vr/bar_bringup_lite' / old_share) and not selected.is_file():
            payload['hardware_config'] = str(default_hardware_config(ROOT))
    return _profile_data(payload)
