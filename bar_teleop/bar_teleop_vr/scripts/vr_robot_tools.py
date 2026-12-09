"""Run the existing ROS robot tools inside the operator GUI, never an old demo."""

import codecs
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time
import uuid

from vr_can import (list_can_ports, mc_launch_args, prepare_can,
                    require_free_can, resolve_can_config, verify_can_binding)
from vr_session import Cancelled, Session, SetupError


PROMPT_PREFIX = 'LITE_CALIBRATION_PROMPT='
ERROR_PREFIX = 'LITE_CALIBRATION_ERROR='
PROGRESS_PREFIX = 'LITE_CALIBRATION_PROGRESS='
RESULT_PREFIX = 'LITE_CALIBRATION_RESULT='
GRIPPER_PREFIX = 'LITE_CALIBRATION_GRIPPERS='

# Reference station progress stages: (label, step) out of PROGRESS_TOTAL.
PROGRESS_STAGES = {
    'prepare': ('确认机身', 1),
    'connect': ('连接标定驱动', 2),
    'sample': ('标定采样', 3),
    'save': ('校验并保存', 4),
    'done': ('本机标定完成', 5),
}
PROGRESS_TOTAL = len(PROGRESS_STAGES)
CALIBRATION_GROUPS = {'all': '16 轴', 'arms': '双臂', 'grippers': '夹爪'}


def _file_version(path):
    if not path.is_file():
        return None
    stat = path.stat()
    return stat.st_mtime_ns, stat.st_ino, hashlib.sha256(path.read_bytes()).digest()


class _RobotToolSession(Session):
    def _hardware(self, options):
        from vr_profile import load_hardware_config

        if options.mode != 'hardware':
            raise SetupError('CAN 和标定仅在明确选择真机模式后提供。')
        if options.robot_mode not in ('arms', 'arms_grippers'):
            raise SetupError('ROS 标定支持 arms 或 arms_grippers，不支持颈部模式。')
        if not options.hardware_config:
            raise SetupError('请先选择当前机器人的硬件配置 YAML。')
        hardware = Path(options.hardware_config).expanduser()
        if not hardware.is_absolute():
            hardware = self.root / hardware
        hardware = hardware.resolve()
        try:
            config = load_hardware_config(hardware, options.robot_mode)
        except (OSError, TypeError, ValueError) as exc:
            raise SetupError(str(exc)) from exc
        return hardware, config

    def _begin(self, name, config):
        self._acquire_lock()
        folder = self.root / 'log-vr/launcher'
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / f'{name}-{time.strftime("%Y%m%d-%H%M%S")}-{os.getpid()}.log'
        self.logfile = path.open('a', encoding='utf-8')
        self._log(f'会话日志：{path}')
        if self.monitor_factory is None:
            from vr_monitor import RosMonitor
            self.monitor_factory = RosMonitor
        self.monitor = self.monitor_factory()
        self.monitor.ensure_idle()
        self.monitor.ensure_robot_idle()
        return self._reserve_can(config)

    def _tools_prefix(self, package='lite_bringup'):
        from ament_index_python.packages import get_package_prefix

        try:
            prefix = Path(get_package_prefix(package)).resolve()
        except Exception as exc:
            raise SetupError(f'请先把 {package} 及依赖构建到 install-vr。') from exc
        if prefix not in (self.root / 'install-vr', self.root / 'install-vr' / package):
            raise SetupError(f'{package} 来自其他工作空间，请重建并加载 install-vr。')
        return prefix

    def _finish(self):
        self.emit('stage', '正在停止本次启动的机器人进程…')
        try:
            self._cleanup()
            return True
        except Exception as exc:
            self.emit('error', f'清理失败：{exc}')
            return False


class CalibrationSession(_RobotToolSession):
    """Two ROS calibration methods; one reply per actual stdin prompt."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._calibrator = None
        self._prompt = 'closed'
        self._prompt_lock = threading.Lock()
        self._output_buffer = ''
        self.robot_description_topic = '/robot_description'
        self.calibration_error = ''
        self.calibration_progress = None
        self.calibration_result = None
        self.calibration_grippers = None

    def _set_prompt(self, phase):
        if phase not in ('pose_ready', 'gripper_sampling', 'sampling',
                         'menu', 'can_ids', 'waiting', 'closed'):
            return
        with self._prompt_lock:
            self._prompt = phase if not self.cancel.is_set() else 'closed'
            phase = self._prompt
        self.emit('calibration_prompt', phase)

    def stop(self, reason='调用方请求停止'):
        super().stop(reason)
        self._set_prompt('closed')

    def control(self, text):
        if not isinstance(text, str) or len(text) > 256 or '\n' in text or '\r' in text:
            return False
        text = text.strip()
        with self._prompt_lock:
            phase = self._prompt
            valid = (
                phase in ('pose_ready', 'gripper_sampling', 'sampling') and text == ''
                or phase == 'menu' and text in ('', '1', '2', '3', '4', 'r', '\x1b')
                or phase == 'can_ids' and (text == '' or re.fullmatch(r'\d+(\s*,\s*\d+)*', text))
            )
            process = self._calibrator
            if (not valid or self.cancel.is_set() or process is None
                    or process.poll() is not None or process.stdin is None):
                return False
            # Consume the prompt before writing: rapid clicks cannot queue replies
            # for a future menu or accidentally confirm a later save operation.
            self._prompt = 'waiting'
            try:
                process.stdin.write((text + '\n').encode('utf-8'))
                process.stdin.flush()
            except (OSError, ValueError) as exc:
                self._prompt = 'closed'
                self.emit('error', f'标定输入失败：{exc}')
                return False
        self.emit('calibration_prompt', 'waiting')
        return True

    def _console(self, text):
        if not text:
            return
        self.emit('console', text)
        with self.log_lock:
            if self.logfile:
                self.logfile.write(text)
                self.logfile.flush()

    def _calibration_marker(self, line, prefix, kind):
        try:
            payload = json.loads(line[len(prefix):])
        except (ValueError, TypeError):
            self._console(line + '\n')
            return None
        if not isinstance(payload, dict):
            self._console(line + '\n')
            return None
        self.emit(kind, payload)
        return payload

    def _consume_output(self, text):
        self._output_buffer += text
        while '\n' in self._output_buffer:
            line, self._output_buffer = self._output_buffer.split('\n', 1)
            if line.startswith(PROMPT_PREFIX):
                self._set_prompt(line[len(PROMPT_PREFIX):].strip())
            elif line.startswith(ERROR_PREFIX):
                try:
                    reason = json.loads(line[len(ERROR_PREFIX):])
                    if not isinstance(reason, str) or not reason.strip():
                        raise ValueError('expected a nonempty error string')
                    self.calibration_error = reason
                except (ValueError, TypeError):
                    self._console(line + '\n')
            elif line.startswith(PROGRESS_PREFIX):
                payload = self._calibration_marker(
                    line, PROGRESS_PREFIX, 'calibration_progress')
                if payload is not None:
                    self.calibration_progress = payload
            elif line.startswith(RESULT_PREFIX):
                payload = self._calibration_marker(
                    line, RESULT_PREFIX, 'calibration_result')
                if payload is not None:
                    self.calibration_result = payload
            elif line.startswith(GRIPPER_PREFIX):
                payload = self._calibration_marker(
                    line, GRIPPER_PREFIX, 'calibration_grippers')
                if payload is not None:
                    self.calibration_grippers = payload
            else:
                self._console(line + '\n')
        # Preserve a split machine marker, but show ordinary input prompts even
        # when Python input() has not printed a trailing newline.
        markers = (PROMPT_PREFIX, ERROR_PREFIX, PROGRESS_PREFIX, RESULT_PREFIX,
                   GRIPPER_PREFIX)
        if self._output_buffer and not any(
                marker.startswith(self._output_buffer) or self._output_buffer.startswith(marker)
                for marker in markers):
            self._console(self._output_buffer)
            self._output_buffer = ''

    def _progress(self, stage, detail):
        """Emit a reference-style progress event before the capture starts."""
        label, step = PROGRESS_STAGES[stage]
        payload = {'stage': stage, 'label': label, 'detail': detail,
                   'step': step, 'total': PROGRESS_TOTAL}
        self.calibration_progress = payload
        self.emit('calibration_progress', payload)

    def _spawn_calibrator(self, output, *, method, robot_mode,
                          joint_group='all', auto_save=False,
                          robot_description_topic='/robot_description',
                          hardware_config=None):
        env = os.environ.copy()
        env.update(PYTHONUNBUFFERED='1', PYTHONIOENCODING='utf-8')
        # The session owns its launch. Never inherit a PID from another
        # calibrate.launch.py terminal and signal that external hardware stack.
        env.pop('CALIBRATE_LAUNCH_PID', None)
        args = [
            'ros2', 'run', 'bar_teleop_vr', 'calibrate_vr',
            '--output', str(output), '--method', method,
            '--robot-mode', robot_mode, '--inline-display',
            '--joint-group', joint_group,
            '--robot-description-topic', robot_description_topic,
        ]
        if auto_save:
            args.append('--auto-save')
        if hardware_config:
            args.extend(['--hardware-config', str(hardware_config)])
        process = subprocess.Popen(args, cwd=self.root, env=env,
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, bufsize=0, start_new_session=True)
        self.processes.append(process)
        self._calibrator = process

        def collect():
            decoder = codecs.getincrementaldecoder('utf-8')('replace')
            with process.stdout:
                while True:
                    # Unbuffered FileIO returns available bytes immediately,
                    # including a prompt without newline; decoding handles split UTF-8.
                    chunk = process.stdout.read(256)
                    if not chunk:
                        break
                    self._consume_output(decoder.decode(chunk))
                self._consume_output(decoder.decode(b'', final=True))
                if self._output_buffer:
                    self._console(self._output_buffer)
                    self._output_buffer = ''

        reader = threading.Thread(target=collect, daemon=True)
        self.readers.append(reader)
        reader.start()
        return process, reader

    def _calibration_manager_present(self):
        nodes = self.monitor.node.get_node_names_and_namespaces()
        managers = [(name, namespace) for name, namespace in nodes
                    if name == 'controller_manager']
        if len(managers) > 1 or any(namespace != '/' for _, namespace in managers):
            raise SetupError('标定需要本会话唯一且位于根命名空间的 controller_manager。')
        if any(name in ('mode_manager', 'lite_bridge') for name, _ in nodes):
            raise SetupError('标定已禁用 mode_manager；发现外部模式管理器，拒绝开始采样。')
        return bool(managers)

    @staticmethod
    def _calibration_readiness(controllers, hardware):
        states = {controller.name: controller.state for controller in controllers}
        if len(states) != len(controllers):
            raise SetupError('标定 controller_manager 返回重复控制器。')
        if (states.get('zero_torque_controller') != 'active'
                or states.get('joint_state_broadcaster') != 'active'):
            return '等待 zero_torque_controller 与 joint_state_broadcaster active'
        inactive = ('hold_controller', 'tracking_controller')
        if any(states.get(name) != 'inactive' for name in inactive):
            return '等待其余主线命令控制器完成加载并处于 inactive'
        for controller in controllers:
            if controller.name == 'zero_torque_controller':
                continue
            is_command = (controller.name in (*inactive, 'rl_policy_controller')
                          or controller.claimed_interfaces
                          or controller.required_command_interfaces)
            if is_command and controller.state != 'inactive':
                return f'等待命令控制器 {controller.name} inactive'
        if not hardware or any(component.state.id != 3 for component in hardware):
            return '等待实际硬件组件全部 active'
        return ''

    def _wait_calibration_ready(self, launch, timeout=45.0):
        from controller_manager_msgs.srv import ListControllers, ListHardwareComponents

        deadline = time.monotonic() + timeout
        reason = '等待本会话 controller_manager'
        self.emit('stage', '正在确认硬件 active 与唯一零力矩控制器；暂勿搬动机械臂。')
        while time.monotonic() < deadline:
            self._check_cancel()
            if launch.poll() is not None:
                raise SetupError('机器人标定栈已退出，请检查 CAN 和日志。')
            if self._calibration_manager_present():
                try:
                    controllers = self.monitor._call(
                        ListControllers, '/controller_manager/list_controllers',
                        ListControllers.Request(),
                        timeout=min(2.0, max(0.01, deadline - time.monotonic())))
                    self._check_cancel()
                    hardware = self.monitor._call(
                        ListHardwareComponents, '/controller_manager/list_hardware_components',
                        ListHardwareComponents.Request(),
                        timeout=min(2.0, max(0.01, deadline - time.monotonic())))
                except RuntimeError as exc:
                    reason = str(exc)
                else:
                    self._check_cancel()
                    if self._calibration_manager_present():
                        reason = self._calibration_readiness(
                            list(controllers.controller), list(hardware.component))
                        if not reason:
                            return
            self._check_cancel()
            self.monitor.spin(min(0.2, max(0.0, deadline - time.monotonic())))
        self._check_cancel()
        raise SetupError('零力矩标定尚未就绪：' + reason)

    def run(self, options, *, joint_group='all', auto_save=False):
        saved = False
        output = None
        self.calibration_error = ''
        self.calibration_progress = None
        self.calibration_result = None
        self.calibration_grippers = None
        try:
            if options.calibration_method not in ('ii_pose', 'range'):
                raise SetupError('请选择上下极限全行程扫描或自然下垂姿态快速标定。')
            if joint_group not in ('all', 'arms', 'grippers') or not isinstance(auto_save, bool):
                raise SetupError('无效的标定关节组或保存方式。')
            # The main button always finishes all 16 axes and saves automatically;
            # the arms/grippers groups remain advanced maintenance entry points.
            auto_save = auto_save or joint_group == 'all'
            if joint_group == 'grippers' and options.robot_mode != 'arms_grippers':
                raise SetupError('夹爪标定需要选择双臂含夹爪模式。')
            hardware, config = self._hardware(options)
            if not options.calibration_file:
                raise SetupError('请先选择标定结果 YAML 的保存位置。')
            output = Path(options.calibration_file).expanduser()
            output = (output if output.is_absolute() else self.root / output).resolve()
            if output.suffix.lower() not in ('.yaml', '.yml') or output.is_dir():
                raise SetupError('标定结果必须保存为 ROS YAML 文件。')
            if output == hardware:
                raise SetupError('标定结果不能覆盖硬件配置 YAML。')
            output.parent.mkdir(parents=True, exist_ok=True)
            if not os.access(output.parent, os.W_OK):
                raise SetupError('标定结果目录不可写。')
            before = _file_version(output)
            config = self._begin('calibration', config)
            self.monitor.configure(mode='hardware', robot_mode=options.robot_mode,
                                   cancelled=self.cancel.is_set)
            prefix = self._tools_prefix()
            self._tools_prefix('bar_teleop_vr')
            self._tools_prefix('lite_bringup')
            method = 'range' if joint_group == 'grippers' else options.calibration_method
            label = ('夹爪独立重采（只采闭合端，按名义 330° 推算全开）'
                     if joint_group == 'grippers' else
                     '双臂独立标定（保留已有夹爪端点）' if joint_group == 'arms' else
                     '上下极限全行程扫描（一次完成 16 轴）' if method == 'range' else
                     '自然下垂姿态快速标定（一次完成 16 轴）')
            self._log('本次标定方式：' + label)
            self._progress('prepare',
                           f'即将开始{label}。确认机器人、固定底座并托稳空载双臂。')
            # The new bringup publishes the standard /robot_description, so the
            # calibrator reads that instead of a per-session bespoke topic.
            self.robot_description_topic = '/robot_description'
            self._log('本次标定模型话题：' + self.robot_description_topic)
            require_free_can([config['buses']['can_interface_' + s] for s in ('left', 'right')])
            prepare_can(self, config, prefix)
            self._check_cancel()
            self.emit('stage', '正在启动 ROS 零力矩标定硬件堆栈…')
            self._progress('connect', '正在检查两路 CAN 并启动标定驱动。')
            launch = self._spawn('标定硬件', mc_launch_args(
                options, config, calibration=True), cwd=self.root)
            self._wait_calibration_ready(launch)
            calibrator, reader = self._spawn_calibrator(
                output, method=method, robot_mode=options.robot_mode,
                joint_group=joint_group, auto_save=auto_save,
                robot_description_topic=self.robot_description_topic,
                hardware_config=hardware)
            while calibrator.poll() is None:
                self._check_cancel()
                if launch.poll() is not None:
                    raise SetupError('机器人标定栈已退出，请检查 CAN 和日志。')
                self.monitor.spin(0.05)
            self._check_cancel()
            if launch.poll() is not None:
                raise SetupError('机器人标定栈在采集完成前退出，本次不确认保存。')
            reader.join(timeout=2)
            if reader.is_alive():
                raise SetupError('标定输出尚未结束，请停止后检查日志。')
            if calibrator.returncode:
                if self.calibration_error:
                    raise SetupError(self.calibration_error)
                raise SetupError(f'ROS 标定工具退出码 {calibrator.returncode}，本次不确认保存。')
            after = _file_version(output)
            saved = after is not None and after != before
        except Cancelled:
            pass
        except Exception as exc:
            self.emit('error', str(exc))
            self._log(f'标定失败：{exc}')
        finally:
            self._set_prompt('closed')
            saved = saved and not self.cancel.is_set()
            if saved:
                summary = str((self.calibration_result or {}).get('message') or '').strip()
                group = CALIBRATION_GROUPS.get(joint_group, '所选关节')
                result = (summary + f'标定文件：{output}。' if summary else
                          f'{group}标定已保存：{output}。')
                if joint_group == 'all':
                    result += '每轴 ID/方向/行程与两路 CAN 串号核对结果见控制台。'
                elif joint_group == 'arms' and options.robot_mode == 'arms_grippers':
                    result += '夹爪标定未在本次更新，含夹爪真机连接仍要求两组均有效。'
                elif joint_group == 'grippers':
                    result += '双臂零位未在本次更新，含夹爪真机连接仍要求两组均有效。'
            else:
                result = '本次未确认新标定保存；请先处理错误并完成有效标定，再连接真机。'
            # _finish closes the log after process cleanup. Persist the capture
            # result first so the saved file records more than a CLI exit code.
            self._log('标定保存结果：' + result)
            clean = self._finish()
            cleanup_result = ('本次机器人进程已停止。' if clean
                              else '进程清理未确认完成，请先处理清理错误。')
            self.emit('done', result + cleanup_result)
            saved = saved and clean and not self.cancel.is_set()
        return saved


class CanSession(_RobotToolSession):
    """Prepare only the selected ROS hardware profile's buses on explicit request."""

    def run(self, options):
        success = False
        try:
            _, config = self._hardware(options)
            config = self._begin('can', config)
            prefix = self._tools_prefix()
            require_free_can([config['buses']['can_interface_' + s] for s in ('left', 'right')])
            prepare_can(self, config, prefix)
            success = True
        except Cancelled:
            pass
        except Exception as exc:
            self.emit('error', str(exc))
            self._log(f'CAN 准备失败：{exc}')
        finally:
            success = self._finish() and success and not self.cancel.is_set()
            self.emit('done', '所选 CAN 总线已准备；尚未启动机器人。' if success else
                      'CAN 准备未完成，请检查授权与日志；总线可能已部分配置。')
        return success


class ScanSession(_RobotToolSession):
    """Discover IDs with the MC's read-only GetDeviceId command on both buses."""

    @staticmethod
    def scan_record(config, side, bus, ids):
        return {'name': bus, 'bus': bus, 'side': side,
                'role': '左臂' if side == 'left' else '右臂',
                'serial': config['buses'].get(side + '_can_serial') or '',
                'method': '查询电机型号和 ID',
                'expected': sorted(ids), 'found': [], 'missing': None, 'extra': None,
                'scan_state': 'unscanned', 'ok': False, 'scan_error': ''}

    @staticmethod
    def scan_line(record):
        """Reference station wording: 缺失/多余, never 缺少/其他."""
        if record['scan_state'] == 'error':
            return f"{record['bus']}：扫描出错：{record['scan_error']}"
        if record['scan_state'] != 'complete':
            return f"{record['bus']}：未扫描"

        def ids(values):
            return ' '.join(str(value) for value in values) or '无'
        return (f"{record['bus']} 已发现 [{ids(record['found'])}]；"
                f"缺失 [{ids(record['missing'])}]；多余 [{ids(record['extra'])}]")

    @staticmethod
    def binding_state(config):
        """Whether both saved USB serials still resolve to their own bus."""
        buses = config.get('buses') if isinstance(config, dict) else None
        if not isinstance(buses, dict):
            return False, '硬件配置缺少 CAN 总线。'
        serials = [buses.get(side + '_can_serial') for side in ('left', 'right')]
        if any(not isinstance(serial, str) or not serial.strip() for serial in serials):
            return False, '尚未记录左右两个 CAN 适配器串号；请先记录端口绑定。'
        try:
            resolve_can_config(config, list_can_ports())
        except (SetupError, OSError) as exc:
            return False, str(exc)
        return True, ''

    def run(self, options):
        success = False
        run = ('scan-' + time.strftime('%Y%m%d-%H%M%S') + '-' + uuid.uuid4().hex[:4])
        payload = {'run': run, 'time': '', 'attempted': False, 'hardware_ok': False,
                   'expected_total': 0, 'confirmed_total': None,
                   'binding_ready': False, 'binding_message': '',
                   'buses': [], 'summary': []}
        try:
            _, config = self._hardware(options)
            config = self._begin('scan', config)
            self._tools_prefix('lite_driver')
            lanes = {}
            for side, start in (('left', 11), ('right', 21)):
                bus = config['buses']['can_interface_' + side]
                lanes[side] = (bus, set(range(
                    start, start + (8 if options.robot_mode == 'arms_grippers' else 7))))
            require_free_can({bus for bus, _ in lanes.values()})
            payload['binding_ready'], payload['binding_message'] = self.binding_state(config)
            prepare_can(self, config, self._tools_prefix())
            for side, (bus, ids) in lanes.items():
                record = self.scan_record(config, side, bus, ids)
                payload['buses'].append(record)
                try:
                    self._check_cancel()
                    verify_can_binding(config)
                    self.emit('stage', f'正在扫描 {bus} 电机 ID…')
                    output = self._command(['ros2', 'run', 'lite_driver', 'robstride_discover',
                                            '--iface', bus, '--scan-from', '1', '--scan-to', '32',
                                            '--per-id-wait-ms', '20', '--drain-ms', '300'],
                                           timeout=12, allow_failure=True)
                    self._log(output)
                    verify_can_binding(config)
                    count = re.search(r'^\s*found\s*:\s*(\d+) actuator', output, re.M)
                    found = {int(id_) for id_ in re.findall(
                        r'^\s*id=(\d+)\s+\(0x[0-9a-fA-F]+\)\s+uid=[0-9a-fA-F]+',
                        output, re.M)}
                    stats = re.search(
                        r'bus stats: rx=\d+ tx=(\d+) rx_dropped=(\d+) tx_failed=(\d+)',
                        output)
                    if (not count or not stats or int(count[1]) != len(found)
                            or int(stats[1]) < 32 or int(stats[2]) or int(stats[3])
                            or 'ping(s) dropped' in output):
                        raise SetupError(
                            f'{bus} 扫描未完整执行或存在收发错误，请查看扫描日志。')
                    record.update(found=sorted(found), scan_state='complete',
                                  missing=sorted(ids - found), extra=sorted(found - ids),
                                  ok=ids == found)
                except (SetupError, OSError) as exc:
                    record.update(scan_state='error', scan_error=str(exc))
                    raise
            success = all(record['ok'] for record in payload['buses'])
        except Cancelled:
            pass
        except Exception as exc:
            self.emit('error', str(exc))
            self._log(f'扫描失败：{exc}')
        finally:
            records = payload['buses']
            if records:
                payload['attempted'] = any(record['scan_state'] != 'unscanned'
                                           for record in records)
                payload['hardware_ok'] = bool(records) and all(
                    record['ok'] for record in records)
                payload['expected_total'] = sum(len(record['expected'])
                                                for record in records)
                payload['confirmed_total'] = sum(
                    len(set(record['found']) & set(record['expected']))
                    for record in records)
                payload['time'] = time.strftime('%Y-%m-%dT%H:%M:%S%z')
                payload['summary'] = [self.scan_line(record) for record in records]
                details = '\n'.join(payload['summary'])
                self._log(details)
            self.emit('scan_result', payload)
            success = self._finish() and success and not self.cancel.is_set()
            self.emit('done', '电机扫描通过。' if success else '电机扫描未通过，请核对总线、电源和 ID。')
        return success
