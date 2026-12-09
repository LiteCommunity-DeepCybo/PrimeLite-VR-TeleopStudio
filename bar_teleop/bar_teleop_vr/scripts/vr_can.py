"""Prepare only unready selected CAN links before a session owns the hardware."""

from contextlib import ExitStack
import fcntl
import hashlib
import os
from pathlib import Path
import re
import stat
import time

import tempfile

import yaml

from vr_session import SetupError
from vr_profile import _write, _yaml_file


_SYS_CLASS_NET = Path('/sys/class/net')
_CAN_LOCK_DIR = Path('/tmp')
_BUS_KEYS = ('can_interface_left', 'can_interface_right')


def _interfaces(config):
    buses = config.get('buses') if isinstance(config, dict) else None
    if not isinstance(buses, dict):
        raise SetupError('硬件配置缺少 CAN 总线。')
    selected = []
    for key in _BUS_KEYS:
        name = buses.get(key)
        if (not isinstance(name, str) or name in ('.', '..')
                or not re.fullmatch(r'[A-Za-z0-9_.:-]{1,15}', name)):
            raise SetupError(f'硬件配置缺少有效 buses.{key}。')
        if name not in selected:
            selected.append(name)
    return selected


def list_can_ports():
    """Read SocketCAN names and the enclosing USB device's serial number."""
    ports = []
    for entry in sorted(_SYS_CLASS_NET.iterdir()):
        try:
            if (entry / 'type').read_text().strip() != '280':
                continue
            serial = ''
            device = (entry / 'device').resolve(strict=True) if (entry / 'device').exists() else None
            if device:
                for parent in (device, *device.parents):
                    if (parent / 'idVendor').is_file():
                        if (parent / 'serial').is_file():
                            serial = (parent / 'serial').read_text().strip()
                        break
            ports.append({'name': entry.name, 'serial': serial})
        except FileNotFoundError:
            continue  # USB was unplugged during enumeration.
    return ports


def resolve_can_config(config, ports=None):
    """Resolve both USB identities together, keeping old name-only profiles usable."""
    _interfaces(config)
    buses = dict(config['buses'])
    serials = [buses.get(side + '_can_serial') for side in ('left', 'right')]
    if all(serial is None for serial in serials):
        return config
    if (any(not isinstance(serial, str) or not serial.strip() for serial in serials)
            or serials[0] == serials[1]):
        raise SetupError('左右臂必须同时绑定两个不同且非空的 USB CAN 序列号。')
    if ports is None:
        ports = list_can_ports()
    for key, serial in zip(_BUS_KEYS, serials):
        matches = [port['name'] for port in ports if port['serial'] == serial]
        if len(matches) != 1:
            raise SetupError(f'USB CAN {serial} 对应 {len(matches)} 个接口，请检查连接与序列号。')
        buses[key] = matches[0]
    resolved = dict(config, buses=buses)
    _interfaces(resolved)
    return resolved


def verify_can_binding(config, ports=None):
    current = resolve_can_config(config, ports)
    for key in _BUS_KEYS:
        if current['buses'][key] != config['buses'][key]:
            raise SetupError('操作期间 USB CAN 端口已重新编号，请重新开始以应用新的对应关系。')


def _lock_resource(resource):
    # Keep the inode on disk when the owner exits. Unlinking it would allow a
    # second process to lock a replacement inode while the first is still held.
    path = _CAN_LOCK_DIR / f'lite-teleop-can-{resource}.lock'
    flags = os.O_RDONLY | os.O_CLOEXEC | os.O_NOFOLLOW | os.O_NONBLOCK
    created = False
    try:
        fd = os.open(path, flags | os.O_CREAT | os.O_EXCL, 0o644)
        created = True
    except FileExistsError:
        fd = os.open(path, flags)
    handle = os.fdopen(fd, 'rb')
    try:
        if created:
            os.fchmod(fd, 0o644)
        if not stat.S_ISREG(os.fstat(fd).st_mode):
            raise SetupError(f'无效的 CAN 锁文件：{path}')
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        return handle
    except BlockingIOError as exc:
        handle.close()
        raise SetupError(f'此 CAN 适配器/接口已被其他会话占用：{resource}') from exc
    except BaseException:
        handle.close()
        raise


def _ifindices(names):
    result = {}
    for name in names:
        try:
            result[name] = int((_SYS_CLASS_NET / name / 'ifindex').read_text().strip())
        except FileNotFoundError:
            continue
    return result


class CanReservation:
    """One physical reservation shared by the GUI, CLI and all ROS domains."""

    def __init__(self, config):
        ports = list_can_ports()
        self.config = resolve_can_config(config, ports)
        names = _interfaces(self.config)
        serials = {port['name']: port['serial'] for port in ports}
        self.identities = {name: serials[name] for name in names if serials.get(name)}
        self.ifindices = _ifindices(names)
        resources = {'if-' + name for name in names}
        for serial in self.identities.values():
            resources.add('usb-' + hashlib.sha256(serial.encode()).hexdigest())
        self.next_check = 0.
        self.fault = ''
        with ExitStack() as stack:
            for resource in sorted(resources):
                stack.enter_context(_lock_resource(resource))
            self.verify(force=True)
            self._locks = stack.pop_all()

    def verify(self, *, force=False):
        if self.fault:
            raise SetupError(self.fault)
        if not (self.identities or self.ifindices) or (not force and time.monotonic() < self.next_check):
            return
        self.next_check = time.monotonic() + .5
        try:
            if _ifindices(self.ifindices) != self.ifindices:
                raise SetupError('SocketCAN 接口已重新枚举')
            if not self.identities:
                return
            current = list_can_ports()
            verify_can_binding(self.config, current)
            by_name = {port['name']: port['serial'] for port in current}
            for name, serial in self.identities.items():
                if by_name.get(name) != serial:
                    raise SetupError(f'{name} 的 USB CAN {serial} 已断开或被替换')
        except (OSError, SetupError) as exc:
            self.fault = f'会话期间无法确认已占用的 CAN 端口：{exc}。请重新开始。'
            raise SetupError(self.fault) from exc

    def close(self):
        self._locks.close()


def bind_can_ports(hardware_config, left, right, output):
    """Save a per-machine YAML profile. Both sides must identify distinct adapters."""
    config = _yaml_file(Path(hardware_config).expanduser(), '硬件配置')
    _interfaces(config)
    ports = list_can_ports()
    names = {port['name']: port['serial'] for port in ports}
    if left not in names or right not in names or left == right:
        raise SetupError('请为左右臂选择两个已连接的不同 CAN 接口。')
    profile = dict(config, buses=dict(config['buses'], left_can_serial=names[left],
                                      right_can_serial=names[right]))
    profile = resolve_can_config(profile, ports)
    path = Path(output).expanduser().resolve()
    if path.suffix.lower() not in ('.yaml', '.yml'):
        raise SetupError('CAN 绑定配置需要 YAML 保存路径。')
    if path.exists():
        _interfaces(_yaml_file(path, '已存在的 CAN 绑定配置'))
    return _write(path, yaml.safe_dump(profile, allow_unicode=True, sort_keys=False))


def require_free_can(interfaces, proc=Path('/proc/net/can')):
    """Detect active bus owners outside this ROS domain before exclusive operations."""
    for path in proc.glob('rcvlist_*'):
        for line in path.read_text().splitlines():
            row = line.split()
            if len(row) >= 7 and row[0] in (*interfaces, 'any') and row[6] == 'raw':
                raise SetupError(f'{row[0]} 已有 SocketCAN 监听进程，请先结束现有总线会话。')


def _calibration_probe_file(robot_mode):
    """Build the bringup's calibration file for an identity/probe calibration.

    The new lite_bringup removed the ``raw_calibration`` shortcut, so identity
    calibration is expressed by pointing ``calibration_file`` at a file whose
    arm joints have no entry (identity) and whose grippers carry the ±100 rad
    probe endpoints that keep the driver from clamping the opening — mirroring
    ``lite_calibration/launch/calibrate.launch.py``.
    """
    directory = Path(tempfile.gettempdir()) / 'lite_calibration_probe'
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / ('gripper_probe.yaml' if robot_mode == 'arms_grippers'
                        else 'identity.yaml')
    if robot_mode == 'arms_grippers':
        probe = {
            'left_gripper': {'id': 18, 'direction': -1,
                             'interface_type': 'gripper_opening',
                             'closed_position': -100.0, 'open_position': 100.0},
            'right_gripper': {'id': 28, 'direction': -1,
                              'interface_type': 'gripper_opening',
                              'closed_position': -100.0, 'open_position': 100.0},
        }
        path.write_text(yaml.safe_dump(probe, sort_keys=False, allow_unicode=True))
    else:
        path.write_text('{}\n')
    return str(path)


def mc_launch_args(options, config, *, calibration=False):
    """Arguments for the current lite_bringup (post-v2.2 private-protocol bringup).

    The new launch publishes the standard /robot_description and /joint_states
    and dropped the bespoke ``robot_description_topic`` / ``joint_state_topic`` /
    ``dynamic_joint_state_topic`` remappings plus ``raw_calibration``.  The
    bridge only accepts commands from sources listed in ``source_names``, so the
    real hardware path authorises ``teleop`` explicitly.
    """
    buses = config['buses']
    args = [
        'ros2', 'launch', 'lite_bringup', 'lite_bringup.launch.py',
        f'mode:={options.robot_mode}', 'controller:=modes', 'control_mode:=mit',
        'use_fake_hardware:=false', 'start_controllers:=true',
        'start_rviz:=false', 'complete_joint_states:=false',
        f'can_interface_left:={buses["can_interface_left"]}',
        f'can_interface_right:={buses["can_interface_right"]}',
    ]
    if calibration:
        # 恒等/探针标定 + 电机不使能（可手扳扫行程）；关闭桥的模式编排。
        args += [
            'enable_on_activate:=false', 'start_mode_mux:=false',
            'calibration_file:=' + _calibration_probe_file(options.robot_mode),
        ]
    else:
        args += [
            'enable_on_activate:=true',
            'calibration_file:=' + str(options.calibration_file),
            'start_mode_mux:=true',
            'source_names:=teleop', 'source_timeouts_ms:=100',
        ]
    return args


def _link_problem(name):
    """Return an unready reason, or reject interfaces that must never be reset."""
    directory = _SYS_CLASS_NET / name
    if not directory.is_dir():
        raise SetupError(f'{name} 不存在，请连接 CAN 适配器或更正硬件配置。')
    try:
        link_type = int((directory / 'type').read_text(encoding='utf-8').strip())
        flags = int((directory / 'flags').read_text(encoding='utf-8').strip(), 16)
    except (OSError, ValueError) as exc:
        raise SetupError(f'{name} 无法读取 CAN 接口类型/状态：{exc}') from exc
    if link_type != 280:
        raise SetupError(f'{name} 不是 SocketCAN 接口（type={link_type}），拒绝修改。')
    if flags < 0:
        raise SetupError(f'{name} 的 CAN 接口 flags 无效。')
    if not flags & 0x1:
        # Reading carrier on an administratively down interface may return
        # EINVAL; the UP flag alone is enough to establish it needs preparation.
        return '接口未启用'
    # Keep these criteria aligned with real.launch.py. sysfs flags does not
    # carry synthesized IFF_RUNNING/IFF_LOWER_UP bits. carrier also rejects
    # CAN bus-off while operstate may legitimately be "unknown" on a driver.
    try:
        carrier = (directory / 'carrier').read_text(encoding='utf-8').strip()
        operstate = (directory / 'operstate').read_text(encoding='utf-8').strip()
    except OSError as exc:
        raise SetupError(f'{name} 无法读取 CAN 运行状态：{exc}') from exc
    if carrier not in ('0', '1') or operstate not in (
            'up', 'unknown', 'down', 'lowerlayerdown', 'dormant', 'testing', 'notpresent'):
        raise SetupError(f'{name} 的 CAN 运行状态无效：carrier={carrier}, operstate={operstate}')
    if carrier != '1' or operstate not in ('up', 'unknown'):
        return f'链路未就绪（carrier={carrier}, operstate={operstate}）'
    return ''


def prepare_can(session, config, prefix):
    """Verify all selected links, prepare only unready ones, then verify again.

    The caller must hold its session lock and have confirmed no robot stack is
    active before entering. This function never starts ROS or sends CAN frames.
    """
    session._check_cancel()
    verify_can_binding(config)
    interfaces = _interfaces(config)
    problems = {name: _link_problem(name) for name in interfaces}
    pending = [name for name, reason in problems.items() if reason]
    if not pending:
        session._check_cancel()
        session._log('所选 CAN 总线已就绪，直接继续：' + ', '.join(interfaces))
        return

    script = Path(prefix) / 'lib/lite_bringup/setup_can_lite.sh'
    if not script.is_file():
        raise SetupError('缺少已安装的 ROS CAN 配置工具，请重建 lite_bringup。')
    session._log('准备未就绪总线：' + '；'.join(
        f'{name}：{problems[name]}' for name in pending))
    session.monitor.ensure_robot_idle()
    session._check_cancel()
    session.emit('stage', '正在自动准备 CAN，总线需要系统授权：' + ', '.join(pending))
    output = session._command([
        'pkexec', 'env', 'IFACES=' + ' '.join(pending), 'BITRATE=1000000',
        'bash', str(script),
    ], timeout=90)
    session._log(output)
    session._check_cancel()
    verify_can_binding(config)
    remaining = {name: problem for name in interfaces if (problem := _link_problem(name))}
    if remaining:
        raise SetupError('CAN 准备后仍未就绪：' + '；'.join(
            f'{name}：{reason}' for name, reason in remaining.items()))
    session._check_cancel()
    session._log('所选 CAN 总线准备并复查通过：' + ', '.join(interfaces))
