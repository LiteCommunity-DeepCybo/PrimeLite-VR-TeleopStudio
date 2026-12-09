"""Own a ROS VR session and its device, visualization and optional robot stack."""

from dataclasses import dataclass, replace
import fcntl
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import queue
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time

from vr_devices import device_family, identify_kind, identify_model, MODEL_LABELS

ROOT = Path(__file__).resolve().parents[3]
PICO_PACKAGE = 'com.xrobotoolkit.client'
QUEST_PACKAGE = 'com.rail.oculus.teleop'
QUEST_APP_VERSION = '1.1-head-pose'
QUEST_APP_VERSION_CODE = 2
HAND_CONTROLS_HINT = (
    '按住左 X / 右 A 跟随，松开保持；轻按左 Y / 右 B，按原程序四段侧面路线回零。'
    '按住任一 X/A 只取消该侧回零，另一侧继续，双臂同时开始。\n'
    'Trigger 独立开爪，Grip 独立合爪，不必按 X/A；两者同时按下停止夹爪。'
    '回零期间，另一臂及夹爪保持；摇杆和 Menu 不控制机器人。')
APK_FILES = {
    'pico': ('XRoboToolkit-PICO-1.1.1.apk',
             '6b2bb282405673d24abcb1980e3478b8f1052e90f7207b1f24cc56a59f8d8261'),
    'quest': ('teleop-head-debug.apk',
              'c5b431ba5186b6c7332d0bcb454d46b365a85ee0cd8935ff186cd3ce7680097e'),
}


def code_revision(root):
    """Name the exact source tree this session is about to run.

    The VR packages are installed with ``--symlink-install``, so an
    uncommitted edit takes effect without any rebuild or version change. A log
    that cannot name its revision cannot be compared with another run, which is
    the first thing a hardware report needs.
    """
    try:
        head = subprocess.run(
            ['git', '-C', str(root), 'rev-parse', '--short', 'HEAD'],
            capture_output=True, text=True, timeout=5)
        if head.returncode != 0:
            return '未知（该目录不是 git 工作区）'
        revision = head.stdout.strip() or '未知'
        status = subprocess.run(
            ['git', '-C', str(root), 'status', '--porcelain'],
            capture_output=True, text=True, timeout=10)
        if status.returncode != 0:
            return revision
        changed = [line for line in status.stdout.splitlines() if line.strip()]
        if not changed:
            return revision + '（工作区干净）'
        modified = sum(1 for line in changed if not line.startswith('??'))
        return (f'{revision}（工作区未提交：已跟踪修改 {modified} 项，'
                f'未跟踪文件 {len(changed) - modified} 项）')
    except (OSError, subprocess.SubprocessError):
        return '未知（无法读取 git 状态）'


_DIAGNOSTIC_LINE = re.compile(
    r'^\[ROS\] \[[^\]\r\n]+\] \[INFO\] \[[0-9.]+\] '
    r'\[[^\]\r\n]*vr_teleop\]: VR_DIAGNOSTICS (\{[^\r\n]*\})$')
_RVIZ_START = re.compile(r'\[INFO\] \[rviz2-\d+\]: process started with pid \[([1-9]\d*)\]')
_RVIZ_EXIT = re.compile(
    r'\[(?:INFO|ERROR)\] \[rviz2-\d+\]: process has (?:finished cleanly|died) '
    r'\[pid ([1-9]\d*)(?:\]|, exit code )')
_STATUS_READING = re.compile(r'(?<![\w.])[+-]?\d+\.\d+(?:[eE][+-]?\d+)?(?![\w.])')
_START_PERCENT = re.compile(r'^(.*?)(\d{1,3})%([^\n]*)$')


def _brief_start_failure(message):
    """Keep the action result readable; the complete failure is already logged."""
    reason = str(message).strip().splitlines()
    first = reason[0].split('；', 1)[0] if reason else '请查看本次操作日志'
    return first if len(first) <= 120 else first[:119] + '…'


def _rviz_launch_pid(line, current_pid):
    # ROS launch prefixes node stdout with the node name. Only its own lifecycle
    # records begin with the severity followed immediately by [rviz2-N].
    if '\x1b[' in line:
        line = re.sub(r'\x1b\[[0-9;]*m', '', line)
    started = _RVIZ_START.fullmatch(line)
    if started:
        return int(started[1])
    exited = _RVIZ_EXIT.match(line)
    if exited and int(exited[1]) == current_pid:
        return None
    return current_pid


class SetupError(RuntimeError):
    """An actionable connection or startup failure."""


class CommandFailed(SetupError):
    """A command exited with a known failure status."""


class HeadsetDisconnected(SetupError):
    """The prepared headset transport is no longer available."""


class Cancelled(Exception):
    """Operator requested cancellation."""


@dataclass(frozen=True)
class Device:
    serial: str
    state: str
    model: str = ''
    kind: str = ''
    product: str = ''

    @property
    def model_key(self):
        return identify_model(self.kind, self.model, self.product)

    @property
    def transport(self):
        if self.serial.startswith('emulator-'):
            return 'emulator'
        if (re.search(r':\d+$', self.serial) or
                self.serial.rstrip('.').endswith('._adb-tls-connect._tcp')):
            return 'wifi'
        return 'usb'

    def matches(self, key):
        return self.model_key == key if key in MODEL_LABELS else self.kind == key


def parse_devices(output):
    result = []
    for line in output.splitlines():
        fields = line.split()
        if len(fields) < 2 or fields[0] == 'List' or line.startswith('*'):
            continue
        model = next((f[6:] for f in fields[2:] if f.startswith('model:')), '')
        product = next((f[7:] for f in fields[2:] if f.startswith('device:')), '')
        if not product:
            product = next((f[8:] for f in fields[2:] if f.startswith('product:')), '')
        result.append(Device(fields[0], fields[1], model, identify_kind('', model), product))
    return result


def select_device(devices, device, serial='', connection='usb'):
    family = device_family(device)
    if not family:
        raise SetupError('请选择 PICO 或 Quest。')
    devices = [entry for entry in devices if entry.transport == connection]
    label = MODEL_LABELS.get(device, device)
    transport = 'USB' if connection == 'usb' else '无线 ADB'
    if serial:
        candidates = [entry for entry in devices if entry.serial == serial]
        if not candidates:
            raise SetupError(f'{transport} 中未找到 {serial}。')
        selected = candidates[0]
        if selected.state == 'device' and not selected.matches(device):
            raise SetupError(f'{serial} 的型号为 {selected.model or "未知"}，与所选 {label} 不符。')
    else:
        candidates = [entry for entry in devices if entry.matches(device)]
        if len(candidates) != 1:
            choices = '；'.join(
                f'{entry.serial} {entry.model} [{entry.state}]' for entry in devices)
            if any(entry.state == 'unauthorized' for entry in devices):
                raise SetupError('请戴上头显允许 USB 调试，然后重新点击连接。' + choices)
            if not devices:
                raise SetupError(f'未检测到 {transport} 头显；请检查调试授权和连接。')
            other_kinds = {entry.kind for entry in devices if entry.state == 'device'}
            if not candidates and len(other_kinds) == 1 and other_kinds.isdisjoint({'', family}):
                actual = other_kinds.pop()
                detected = 'PICO' if actual == 'pico' else 'Quest'
                raise SetupError(f'当前选择 {label}，{transport} 已识别 {detected}。'
                                 f'请在“头显”中选择 {detected}。{choices}')
            if not candidates:
                raise SetupError(f'{transport} 中未识别到 {label}。{choices}')
            raise SetupError('无法唯一识别所选头显，请在序列号框指定设备。' + choices)
        selected = candidates[0]
    if selected.state != 'device':
        raise SetupError(
            f'{selected.serial} 状态为 {selected.state}；请检查{transport}调试授权并重新连接。')
    return selected


def _wifi_endpoint(value):
    """Canonical adb connect address; a bare address uses port 5555."""
    try:
        host = ipaddress.ip_address(value)
        port = 5555
    except ValueError:
        match = re.fullmatch(r'(?:\[([^\]]+)\]|([^:]+)):(\d+)', value)
        if not match:
            raise SetupError('请输入头显 IP 或 IP:端口，例如 192.168.1.52:5555。')
        try:
            host = ipaddress.ip_address(match[1] or match[2])
            port = int(match[3])
        except ValueError as exc:
            raise SetupError('无线 ADB 地址必须是头显的 IP 和有效端口。') from exc
        if not 1 <= port <= 65535:
            raise SetupError('无线 ADB 端口须为 1 至 65535。')
    return f'[{host}]:{port}' if host.version == 6 else f'{host}:{port}'


def apk_path(device, root=ROOT):
    """Only auto-install the pinned release artifact, never an arbitrary APK."""
    name, digest = APK_FILES[device]
    candidates = [root / 'dependencies/device_installers' / name,
                  root / 'vr_installers' / name, Path.home() / 'Downloads' / name]
    for candidate in candidates:
        if candidate.is_file() and hashlib.sha256(candidate.read_bytes()).hexdigest() == digest:
            return candidate
    raise SetupError(
        f'头显应用需要安装或更新。请将手册指定版本 {name} 放入 '
        f'{root / "dependencies/device_installers"} '
        '后重新点击连接；其他版本或校验不符的 APK 不会自动安装。')


def service_processes():
    """Identify the real executable, not a shell whose arguments mention it."""
    found = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if (entry / 'exe').resolve(strict=True).name == 'RoboticsServiceProcess':
                found.append(int(entry.name))
        except (OSError, RuntimeError):
            continue
    return found


def stop_process(process):
    """Stop this owned process group, including descendants after parent exit."""
    for sig, wait_s in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            process.poll()  # Reap the leader; do not mistake it for the whole group.
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                break
            time.sleep(0.05)
        else:
            continue
        break
    process.wait(timeout=2)


class Session:
    def __init__(self, emit=None, root=ROOT, monitor_factory=None):
        self.root = Path(root)
        self.emit = emit or (lambda kind, text: print(f'[{kind}] {text}', flush=True))
        self.monitor_factory = monitor_factory
        self.cancel = threading.Event()
        self._stop_lock = threading.RLock()
        self.stop_reason = ''
        self.actions = queue.Queue()
        self.action_lock = threading.Lock()
        self.damp_requested = threading.Event()
        self.damp_generation = 0
        self.start_pending = False
        self.last_start_progress = ''
        self.last_start_progress_log = None
        self.processes = []
        self.readers = []
        self.log_lock = threading.Lock()
        self.reverse_serial = ''
        self.lan_address = ''
        self.wifi_adb_owned = ''
        self.wifi_adb_lock = None
        self.reverse_thread = None
        self._headset = None
        self._headset_lock = threading.Lock()
        self.monitor = None
        self.lock = None
        self.pico_lock = None
        self.logfile = None
        self.hardware_started = False
        self.can_reservation = None
        # The new lite_bringup always publishes the standard /robot_description
        # (no bespoke topic remapping), so the hardware session reads that topic
        # instead of minting a unique one per session.
        self.hardware_description_topic = '/robot_description'

    def stop(self, reason='调用方请求停止'):
        # The GUI or a signal requests cancellation. Only the session worker writes the log.
        with self._stop_lock:
            if not self.cancel.is_set():
                self.stop_reason = reason
                self.cancel.set()

    def control(self, action):
        if action not in ('pause', 'resume', 'reset', 'load', 'remote', 'start', 'damp'):
            return
        with self.action_lock:
            if action == 'damp':
                # Interrupt an in-flight LOAD/REMOTE via the monitor's cancel
                # guard. Never queue a stop behind commands that could re-arm.
                self.damp_generation += 1
                self.damp_requested.set()
                while not self.actions.empty():
                    self.actions.get_nowait()
                self.start_pending = False
            elif not self.cancel.is_set() and not self.damp_requested.is_set():
                if action == 'start':
                    if self.start_pending:
                        return
                    self.start_pending = True
                self.actions.put(action)

    def _control_cancelled(self):
        if self.cancel.is_set() or self.damp_requested.is_set():
            return True
        if self.can_reservation:
            self.can_reservation.verify()
        return False

    def _next_action(self):
        with self.action_lock:
            if self.damp_requested.is_set():
                return 'damp', self.damp_generation
            return self.actions.get_nowait(), None

    def _finish_action(self, action, generation):
        with self.action_lock:
            if action == 'damp' and generation == self.damp_generation:
                self.damp_requested.clear()
            elif action == 'start':
                self.start_pending = False

    def _start_progress(self, message):
        if message != self.last_start_progress:
            self.emit('status', message)
            match = _START_PERCENT.fullmatch(message)
            if match and int(match[2]) <= 100:
                key = (match[1], int(match[2]) // 10, match[3])
                if key != self.last_start_progress_log:
                    self._log(message)
                self.last_start_progress_log = key
            else:
                self._log(message)
                self.last_start_progress_log = None
            self.last_start_progress = message

    def _check_cancel(self):
        if self.cancel.is_set():
            raise Cancelled()
        if self.can_reservation:
            self.can_reservation.verify()

    def _reserve_can(self, config):
        from vr_can import CanReservation
        self.can_reservation = CanReservation(config)
        return self.can_reservation.config

    def _log(self, message):
        # Full structured evidence belongs in the session file. The GUI keeps
        # its status label current without filling the console with JSON.
        diagnostic = False
        match = _DIAGNOSTIC_LINE.fullmatch(message)
        if match:
            try:
                payload = json.loads(match[1])
                diagnostic = isinstance(payload, dict) and isinstance(payload.get('sides'), dict)
            except (ValueError, TypeError):
                pass
        if not diagnostic:
            self.emit('log', message)
        with self.log_lock:
            if self.logfile:
                self.logfile.write(message.rstrip() + '\n')
                self.logfile.flush()

    def _command(self, args, timeout=8, cleanup=False, allow_failure=False):
        if not cleanup:
            self._check_cancel()
        try:
            process = subprocess.Popen(args, text=True, errors='replace', stdout=subprocess.PIPE,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as exc:
            raise SetupError(f'命令未完成：{args[0]}；{exc}') from exc
        deadline = time.monotonic() + timeout
        try:
            while True:
                if not cleanup:
                    self._check_cancel()
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise SetupError(f'命令超时：{args[0]}（{timeout} 秒）')
                try:
                    output, _ = process.communicate(timeout=min(0.1, remaining))
                    break
                except subprocess.TimeoutExpired:
                    continue
        except BaseException:
            stop_process(process)
            if process.stdout:
                process.stdout.close()
            raise
        if not cleanup:
            self._check_cancel()
        output = output.strip()
        if process.returncode and not allow_failure:
            raise CommandFailed(f'{args[0]} 返回 {process.returncode}：{output}')
        return output

    def _adb(self, serial, *args, **kwargs):
        return self._command(['adb', '-s', serial, *args], **kwargs)

    def _spawn(self, label, args, **kwargs):
        self._check_cancel()
        process = subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   errors='replace',
                                   text=True, bufsize=1, start_new_session=True, **kwargs)
        self.processes.append(process)

        def collect():
            rviz_pid = None
            try:
                with process.stdout:
                    for line in process.stdout:
                        message = line.rstrip()
                        self._log(f'[{label}] {message}')
                        if label == 'ROS':
                            pid = _rviz_launch_pid(message, rviz_pid)
                            if pid != rviz_pid:
                                rviz_pid = pid
                                self.emit('rviz_pid', pid)
            finally:
                if rviz_pid is not None:
                    self.emit('rviz_pid', None)

        reader = threading.Thread(target=collect, daemon=True)
        self.readers.append(reader)
        reader.start()
        return process

    def _acquire_lock(self):
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        if not domain.isdecimal() or not 0 <= int(domain) <= 232:
            raise SetupError('ROS_DOMAIN_ID 必须在 0 到 232 之间。')
        self.lock = self._take_lock(
            f'lite-vr-{os.getuid()}-{int(domain)}.lock', '本 ROS 域已有一键连接会话；请先在原窗口停止。')

    @staticmethod
    def _take_lock(name, busy_message):
        path = Path(tempfile.gettempdir()) / name
        fd = os.open(path, os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
        handle = os.fdopen(fd, 'w')
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            handle.close()
            raise SetupError(busy_message) from exc
        return handle

    def list_devices(self):
        """Read the ADB inventory and identify headsets with opaque model names."""
        self._command(['adb', 'start-server'])
        entries = parse_devices(self._command(['adb', 'devices', '-l']))
        identified = []
        for entry in entries:
            if entry.state == 'device' and not entry.kind:
                try:
                    manufacturer = self._adb(entry.serial, 'shell', 'getprop',
                                             'ro.product.manufacturer')
                    model = entry.model or self._adb(entry.serial, 'shell', 'getprop',
                                                     'ro.product.model')
                    entry = replace(entry, model=model, kind=identify_kind(manufacturer, model))
                except CommandFailed:
                    # A device may disconnect between enumeration and getprop.
                    # Other headsets in the same list can still be identified.
                    entry = replace(entry, state='unavailable')
            identified.append(entry)
        return identified

    def _device(self, kind, serial, connection='usb'):
        selected = select_device(self.list_devices(), kind, serial, connection)
        self._log(f'选择 {kind}：{selected.serial} {selected.model}')
        return selected.serial

    def _quest_wifi_ip(self, serial):
        output = self._adb(serial, 'shell', 'ip', '-o', '-4', 'addr', 'show', 'dev', 'wlan0')
        match = re.search(r'\binet\s+(\d+(?:\.\d+){3})/', output)
        if not match:
            raise SetupError('Quest 尚未关联无线局域网。请让头显与电脑连接同一网络。')
        return match[1]

    def _connect_wifi_adb(self, endpoint):
        # The daemon may establish the transport before the command is cancelled.
        self.wifi_adb_owned = endpoint
        try:
            output = self._command(['adb', 'connect', endpoint], timeout=5, allow_failure=True)
        except SetupError as exc:
            self._log(str(exc))
            return False
        if output.startswith('already connected to '):
            self.wifi_adb_owned = ''
            return True
        return output.startswith('connected to ')

    def _wireless_headset(self, kind, serial):
        family = device_family(kind)
        pico = family == 'pico'
        try:
            devices = self.list_devices()
        except SetupError as exc:
            if not pico or serial:
                raise
            self._log(f'无线 ADB 枚举失败，使用 PICO 原生局域网：{exc}')
            return ''
        existing = {d.serial for d in devices if d.transport == 'wifi'}
        usb = [d for d in devices if d.transport == 'usb' and d.matches(kind)]
        cable = ''
        if serial in existing:
            endpoint = serial
        elif not serial and any(d.matches(kind) and d.state == 'device' for d in devices
                                if d.transport == 'wifi'):
            online = [d for d in devices if d.state == 'device']
            endpoint = select_device(online, kind, connection='wifi').serial
        elif pico:
            if not serial:
                self._log('未发现已授权且匹配的 PICO 无线 ADB 端点，准备原生局域网连接。')
                return ''
            endpoint = _wifi_endpoint(serial)
        elif not serial or any(d.serial == serial and d.transport == 'usb' for d in devices):
            if not usb and not serial:
                raise SetupError('请填入 Quest 无线 ADB 的 IP:端口，或先接 USB 线并允许调试。')
            cable = select_device(devices, kind, serial).serial
            endpoint = _wifi_endpoint(self._quest_wifi_ip(cable))
        else:
            endpoint = _wifi_endpoint(serial)
        # Another managed session could otherwise borrow our transport and lose
        # it when this owner disconnects. The ROS domain lock is independent.
        key = hashlib.sha256(endpoint.encode()).hexdigest()
        # Keep the previous Quest lock basename so an existing process on
        # this host cannot concurrently borrow and tear down our endpoint.
        self.wifi_adb_lock = self._take_lock(
            f'lite-vr-quest-{os.getuid()}-{key}.lock', '此无线 ADB 端点正由另一个会话使用。')
        if endpoint in existing:
            selected = select_device(devices, kind, endpoint, 'wifi').serial
        else:
            self.emit('stage', f'正在连接 {MODEL_LABELS.get(kind, kind)} 无线 ADB {endpoint}…')
            if pico:
                if not self._connect_wifi_adb(endpoint):
                    raise SetupError(f'无法连接 PICO 无线 ADB {endpoint}。请核对无线调试授权和地址。')
            else:
                cable = self._open_quest_wifi(endpoint, usb, cable)
            selected = self._device(kind, endpoint, 'wifi')
        if cable and self._adb(selected, 'shell', 'getprop', 'ro.serialno') != cable:
            raise SetupError('无线端身份与所选 USB Quest 不一致，请核对头显及 IP。')
        self._log(f'无线 ADB 已连接 {MODEL_LABELS.get(kind, kind)}：{selected}')
        return selected

    def _open_quest_wifi(self, endpoint, usb, cable):
        if self._connect_wifi_adb(endpoint):
            return cable
        if not cable and len(usb) == 1 and usb[0].state == 'device':
            if self._quest_wifi_ip(usb[0].serial) == endpoint.rsplit(':', 1)[0]:
                cable = usb[0].serial
        if not cable:
            raise SetupError(f'无法连接 {endpoint}。请检查同一局域网和无线调试授权，'
                             '或用 USB 连接对应的 Quest 再试。')
        port = endpoint.rsplit(':', 1)[1]
        self.emit('stage', f'正在通过已授权的 USB Quest 启用无线 ADB（{endpoint}）…')
        self._adb(cable, 'tcpip', port)
        deadline = time.monotonic() + 10
        while not self._connect_wifi_adb(endpoint):
            if time.monotonic() >= deadline:
                raise SetupError(f'已启用无线 ADB，仍无法连接 {endpoint}。请检查网络与调试授权。')
            self.cancel.wait(0.3)
        return cable

    def _ensure_app(self, kind, serial):
        package = PICO_PACKAGE if kind == 'pico' else QUEST_PACKAGE
        installed = self._adb(serial, 'shell', 'pm', 'path', package, allow_failure=True)
        needs_install = not any(line.startswith('package:') for line in installed.splitlines())
        if kind == 'quest' and not needs_install:
            details = self._adb(
                serial, 'shell', 'dumpsys', 'package', package, allow_failure=True)
            version = re.search(r'^\s*versionName=(\S+)\s*$', details, re.M)
            version_code = re.search(r'^\s*versionCode=(\d+)\b', details, re.M)
            needs_install = not (
                version and version[1] == QUEST_APP_VERSION
                and version_code and int(version_code[1]) == QUEST_APP_VERSION_CODE)
        if needs_install:
            path = apk_path(kind, self.root)
            self.emit('stage', '正在安装或更新对应头显应用…')
            output = self._adb(serial, 'install', '-r', str(path), timeout=90)
            if not re.search(r'^Success\s*$', output, re.M):
                raise SetupError(f'头显应用安装失败：{output}')
        self._adb(serial, 'shell', 'input', 'keyevent', 'KEYCODE_WAKEUP')
        # QuestReader starts its activity before opening logcat during a ROS session.
        if kind == 'pico':
            self._launch_headset_app(kind, serial)

    def _launch_headset_app(self, kind, serial):
        args = ([PICO_PACKAGE + '/com.unity3d.player.UnityPlayerActivity'] if kind == 'pico'
                else [QUEST_PACKAGE + '/' + QUEST_PACKAGE + '.MainActivity',
                      '-a', 'android.intent.action.MAIN', '-c', 'android.intent.category.LAUNCHER'])
        output = self._adb(serial, 'shell', 'am', 'start', '-n', *args)
        if re.search(r'Error|Exception|does not exist|unable to resolve', output, re.I):
            raise SetupError(f'{kind} 应用未能打开：{output}')

    def _prepare_headset(self, kind, serial, connection):
        family = device_family(kind)
        if family == 'pico':
            # Reserve the host service before opening an owned ADB transport.
            self.pico_lock = self._take_lock(
                f'lite-vr-pico-{os.getuid()}.lock', '其他窗口正在使用 PICO 连接，请先在原窗口断开。')
        if connection == 'usb':
            self.emit('stage', '正在识别并检查 USB 头显…')
            selected = self._device(kind, serial)
        else:
            selected = self._wireless_headset(kind, serial)
        if family == 'pico':
            self._prepare_pico(selected)
        if selected:
            self._ensure_app(family, selected)
        return selected

    def connect_headset(self, kind, serial='', connection='usb'):
        """Prepare the headset transport on a dedicated owner, without starting ROS."""
        if not device_family(kind) or connection not in ('usb', 'wifi'):
            raise SetupError('请选择有效的头显和连接方式。')
        with self._headset_lock:
            self._check_cancel()
            if self._headset:
                raise SetupError('头显已连接，请先断开后再连接。')
            try:
                selected = self._prepare_headset(kind, serial, connection)
                if device_family(kind) == 'quest':
                    self._launch_headset_app('quest', selected)
                self._check_cancel()
                self._headset = (kind, connection, selected)
                self._requested_serial = serial
                return selected
            except BaseException:
                self.stop()
                self._cleanup()
                raise

    def disconnect_headset(self):
        """Cancel pending setup and release the transport resources we acquired."""
        self.stop()
        with self._headset_lock:
            if self._headset:
                self._headset = None
                self._cleanup()

    def _check_headset_alive(self):
        if self.cancel.is_set() or self._headset is None:
            raise HeadsetDisconnected('头显连接已断开，请重新连接。')
        if any(process.poll() is not None for process in self.processes):
            raise HeadsetDisconnected('头显连接启动的 PC-Service 已退出，请断开后重新连接。')

    def _reuse_headset(self, headset, kind, serial, connection):
        with headset._headset_lock:
            headset._check_headset_alive()
            model, transport, selected = headset._headset
        if (model, transport) != (kind, connection) or (
                serial and serial not in (selected, headset._requested_serial)):
            raise SetupError('当前选择与已连接的头显不一致，请先断开再切换。')
        if selected:
            if connection == 'wifi':
                self._device(kind, selected, 'wifi')
            else:
                self._device(kind, selected)
        if device_family(kind) == 'pico' and not self._port_ready():
            raise SetupError('PC-Service 未在 63901 监听，请断开后重新连接。')
        self._log('复用已准备的头显连接。')
        return selected

    def _port_ready(self):
        return bool(self._command(['ss', '-H', '-ltn', 'sport = :63901']))

    def _prepare_pico(self, serial=''):
        self.emit('stage', '正在准备 PICO 服务' + ('与 ADB 反向隧道…' if serial else '（原生局域网）…'))
        existing = service_processes()
        if len(existing) > 1:
            raise SetupError('检测到多个 PC-Service 实例；请先关闭多开的服务。')
        if not existing:
            if self._port_ready():
                raise SetupError('TCP 63901 已被其他进程占用，请释放后重试。')
            service = next((path for path in (
                Path('/opt/apps/roboticsservice'), Path('/opt/xrobotoolkit/roboticsservice'),
                Path('/usr/local/opt/roboticsservice'))
                if (path / 'RoboticsServiceProcess').is_file()), None)
            if service is None:
                raise SetupError('未找到 PC-Service，请先按手册安装 Ubuntu 24.04 版本。')
            env = os.environ.copy()
            for key, paths in (
                ('LD_LIBRARY_PATH', [service, service / 'lib', service / 'SDK/x64']),
                ('QT_PLUGIN_PATH', [service / 'plugins']),
                ('QT_QML_PATH', [service / 'qml']),
            ):
                env[key] = ':'.join(map(str, paths)) + (
                    ':' + env[key] if env.get(key) else '')
            self._spawn('PC-Service', [str(service / 'RoboticsServiceProcess')],
                        cwd=service, env=env)
        else:
            self._log(f'复用已有 PC-Service（PID {existing[0]}），停止时保留。')
        deadline = time.monotonic() + 15
        while not self._port_ready():
            self._check_cancel()
            if self.processes and self.processes[-1].poll() is not None:
                raise SetupError('PC-Service 提前退出，请查看日志。')
            if time.monotonic() >= deadline:
                raise SetupError('PC-Service 未在 63901 监听，请查看服务日志。')
            self.cancel.wait(0.2)
        if not serial:
            self.lan_address = self._lan_ipv4()
            self.emit('stage', 'PICO 原生局域网已准备，头显应用连接 '
                      + (self.lan_address or '电脑的局域网 IP') + '。')
            return
        self._ensure_pico_reverse(serial)
        self.emit('stage', 'ADB/63901 隧道已就绪。请在头显应用填 127.0.0.1 并点 Connect。')
        self.reverse_thread = threading.Thread(
            target=self._watch_pico_reverse, args=(serial,), daemon=True)
        self.reverse_thread.start()

    def _lan_ipv4(self):
        # Read kernel interface metadata locally. The headset decides which
        # subnet is reachable, so identify each candidate by interface name.
        try:
            output = self._command(['ip', '-j', '-4', 'addr', 'show', 'up', 'scope', 'global'], timeout=2)
            interfaces = json.loads(output)
            candidates = []
            for entry in interfaces:
                name = entry['ifname']
                if not name.startswith(('wl', 'en', 'eth')):
                    continue
                for addr in entry.get('addr_info', []):
                    if addr.get('family') == 'inet' and addr.get('scope') == 'global':
                        ip = ipaddress.IPv4Address(addr['local'])
                        candidates.append(f'{ip}（{name}）')
            return '、'.join(candidates)
        except (SetupError, KeyError, TypeError, ValueError):
            return ''

    def _ensure_pico_reverse(self, serial):
        rules = self._adb(serial, 'reverse', '--list')
        for line in rules.splitlines():
            ends = line.split()[-2:]
            if len(ends) == 2 and ends[0] == 'tcp:63901':
                if ends[1] == 'tcp:63901':
                    return False
                self.reverse_serial = ''
                raise SetupError('该头显的 63901 reverse 已指向其他端口，请先处理原映射。')
        # A timeout or cancellation may follow a successful creation. A known
        # --no-rebind rejection, however, must leave the other owner's rule alone.
        self._check_cancel()
        self.reverse_serial = serial
        try:
            self._adb(serial, 'reverse', '--no-rebind', 'tcp:63901', 'tcp:63901')
        except CommandFailed:
            self.reverse_serial = ''
            raise
        rules = self._adb(serial, 'reverse', '--list')
        if not any(line.split()[-2:] == ['tcp:63901', 'tcp:63901']
                   for line in rules.splitlines()):
            raise SetupError('PICO ADB 反向隧道未建立，请检查所选端点的连接。')
        return True

    def _watch_pico_reverse(self, serial):
        # USB re-enumeration discards reverse rules. Run ADB off the ROS control thread.
        last_error = ''
        while not self.cancel.wait(2.0):
            try:
                if self._ensure_pico_reverse(serial):
                    self._log('PICO ADB 隧道已恢复（127.0.0.1:63901）。')
                last_error = ''
            except Cancelled:
                return
            except SetupError as exc:
                if str(exc) != last_error:
                    self._log(f'等待 PICO ADB 隧道恢复：{exc}')
                    last_error = str(exc)

    def _cleanup(self):
        errors = []
        if self.reverse_thread:
            self.cancel.set()
        if self.hardware_started and self.monitor:
            try:
                self.monitor.shutdown_hardware()
            except Exception as exc:
                errors.append(f'真机停用/阻尼未确认：{exc}')
                self._log(errors[-1])
        for process in reversed(self.processes):
            try:
                stop_process(process)
            except (OSError, subprocess.TimeoutExpired) as exc:
                errors.append(str(exc))
                self._log(f'清理子进程失败：{exc}')
        if self.reverse_thread:
            self.reverse_thread.join()
            self.reverse_thread = None
        if self.reverse_serial:
            try:
                rules = self._adb(self.reverse_serial, 'reverse', '--list',
                                  timeout=3, cleanup=True)
                if any(line.split()[-2:] == ['tcp:63901', 'tcp:63901']
                       for line in rules.splitlines()):
                    self._adb(self.reverse_serial, 'reverse', '--remove', 'tcp:63901',
                              timeout=3, cleanup=True)
            except SetupError as exc:
                self._log(f'设备已离线或隧道清理未完成：{exc}')
        if self.wifi_adb_owned:
            try:
                self._command(['adb', 'disconnect', self.wifi_adb_owned], timeout=5, cleanup=True)
            except SetupError as exc:
                self._log(f'无线 ADB 连接释放失败：{exc}')
            self.wifi_adb_owned = ''
        if self.monitor:
            try:
                self.monitor.close()
            except Exception as exc:
                errors.append(str(exc))
        if self.can_reservation:
            self.can_reservation.close()
            self.can_reservation = None
        if self.lock:
            self.lock.close()
        if self.pico_lock:
            self.pico_lock.close()
        if self.wifi_adb_lock:
            self.wifi_adb_lock.close()
        for reader in self.readers:
            reader.join(timeout=1)
        with self.log_lock:
            if self.logfile:
                self.logfile.close()
                self.logfile = None
        if errors:
            raise SetupError('；'.join(errors))

    def _start_robot(self, options, *, vr_start_config=None):
        # Explicit hardware mode owns the whole stack; never attach to an existing robot.
        from ament_index_python.packages import get_package_prefix
        from vr_can import mc_launch_args, prepare_can, require_free_can
        from vr_profile import load_hardware_config
        for package in ('lite_bringup', 'lite_driver', 'lite_bridge'):
            try:
                prefix = Path(get_package_prefix(package)).resolve()
            except Exception as exc:
                raise SetupError(f'尚未构建 {package}，请运行 build_vr.sh。') from exc
            if prefix not in (self.root / 'install-vr', self.root / 'install-vr' / package):
                raise SetupError(f'{package} 不在 install-vr 中，请重建专用工作空间。')
        if self.can_reservation is None:
            self._reserve_can(load_hardware_config(options.hardware_config, options.robot_mode))
        self.can_reservation.verify(force=True)
        config = self.can_reservation.config
        buses = [config['buses']['can_interface_' + side] for side in ('left', 'right')]
        require_free_can(buses)
        prepare_can(self, config, Path(get_package_prefix('lite_bringup')))
        self._check_cancel()
        self.emit('stage', '正在启动 lite_motor_controller 真机栈（零力矩初始状态）…')
        args = mc_launch_args(options, config)
        self._spawn('机器人', args, cwd=self.root)
        self.hardware_started = True

    def run(self, device, serial='', options=None, *, headset=None):
        from vr_profile import SessionOptions, validate_options, write_ros_config

        success = False
        failure = ''
        try:
            family = device_family(device)
            if not family:
                raise SetupError('请选择支持的 PICO 或 Quest 型号。')
            options = validate_options(
                replace(options or SessionOptions(), device=device, serial=serial), self.root)
            self._acquire_lock()
            log_dir = self.root / 'log-vr/launcher'
            log_dir.mkdir(parents=True, exist_ok=True)
            log_path = log_dir / f'{time.strftime("%Y%m%d-%H%M%S")}-{os.getpid()}.log'
            self.logfile = log_path.open('a', encoding='utf-8')
            self._log(f'会话日志：{log_path}')
            self._log(f'代码版本：{code_revision(self.root)}')
            config_path = log_path.with_suffix('.yaml')
            write_ros_config(options, config_path)
            self._log(f'本次 ROS 参数：{config_path}；模式：{options.mode}')
            if options.mode == 'simulation':
                self._log(
                    '仿真跟随：最大关节速度 '
                    f'{options.parameters["simulation_max_joint_speed"]:g} rad/s；平滑时间 '
                    f'{options.parameters["simulation_filter_tau_s"]:g} s。'
                    '摘戴后恢复追踪并松开 X/A/Y/B、Trigger 和 Grip 约 0.3 秒，自动就绪。')
                self._log(
                    '仿真末端限速：'
                    f'{options.parameters["simulation_max_translation_speed"]:g} m/s、'
                    f'{options.parameters["simulation_max_rotation_speed"]:g} rad/s；'
                    f'回零上限 {options.parameters["simulation_max_return_joint_speed"]:g} rad/s、'
                    f'{options.parameters["simulation_return_acceleration"]:g} rad/s²，'
                    f'180° 行程标称 {options.parameters["simulation_return_duration_s"]:g} 秒。')
            else:
                self._log('本次真机模型话题：' + self.hardware_description_topic)
                self._log(
                    '真机跟随：最大关节速度 '
                    f'{options.parameters["max_joint_speed"]:g} rad/s；平滑时间 '
                    f'{options.parameters["filter_tau_s"]:g} s；末端限速 '
                    f'{options.parameters["max_translation_speed"]:g} m/s、'
                    f'{options.parameters["max_rotation_speed"]:g} rad/s。')
                self._log(
                    '回零沿用原程序的四段侧面路线（smoothstep 分段插值），'
                    '不做自碰撞检查；未包含桌面感知与接触阻力检测。')
            self.emit('stage', '正在检查 ROS 和设备接口环境…')
            check_script = Path(__file__).resolve().with_name('check_env.py')
            try:
                self._command([sys.executable, str(check_script), '--device', family, '--headless'],
                              timeout=20)
            except SetupError as exc:
                self._log(str(exc))
                failures = [line for line in str(exc).splitlines() if line.startswith('FAIL ')]
                if failures:
                    raise SetupError('环境检查未通过：\n' + '\n'.join(failures[:3])
                                     + '\n完整信息见日志，请先按手册完成首次准备。') from exc
                raise
            if self.monitor_factory is None:
                if options.mode == 'hardware':
                    from vr_bridge_monitor import BridgeMonitor
                    self.monitor_factory = BridgeMonitor
                else:
                    from vr_monitor import RosMonitor
                    self.monitor_factory = RosMonitor
            self.monitor = self.monitor_factory()
            monitor_options = {'mode': options.mode, 'robot_mode': options.robot_mode,
                               'cancelled': self._control_cancelled}
            if options.mode == 'hardware':
                from vr_profile import load_hardware_config
                config = self._reserve_can(load_hardware_config(options.hardware_config, options.robot_mode))
                inventory = config['joints']
                monitor_options['driver_sources'] = tuple(
                    'lite_driver/' + config['buses']['can_interface_' + side]
                    for side in ('left', 'right'))
                joints = list(inventory['arm_joints'])
                if options.robot_mode == 'arms_grippers':
                    joints += list(inventory['gripper_joints'])
                monitor_options['joints'] = joints
                monitor_options['robot_description_topic'] = self.hardware_description_topic
                monitor_options['progress'] = self._start_progress
            self.monitor.configure(**monitor_options)
            self.monitor.ensure_idle()
            if options.mode == 'hardware':
                self.monitor.ensure_robot_idle()
            if headset is None:
                selected = self._prepare_headset(device, options.serial, options.connection)
            else:
                selected = self._reuse_headset(headset, device, options.serial, options.connection)
            if options.mode == 'hardware':
                self._start_robot(options, vr_start_config=config_path)
            self.emit('stage', '正在启动 ROS 遥操与 RViz…')
            filename = f'{family}_sim.launch.py' if options.mode == 'simulation' else (
                f'{family}.launch.py')
            args = ['ros2', 'launch', f'bar_teleop_{family}', filename,
                    f'config_file:={config_path}', f'robot_mode:={options.robot_mode}',
                    f'rviz:={str(options.rviz).lower()}']
            if options.mode == 'hardware':
                args += ['mode:=hardware', f'hardware_config:={options.hardware_config}']
            if family == 'quest':
                args.append(f'quest_serial:={selected}')
            launch = self._spawn('ROS', args, cwd=self.root)
            if family == 'pico':
                host = ('127.0.0.1' if selected else
                        (headset or self).lan_address or '电脑的局域网 IP（头显与电脑同一网络）')
                self.emit('stage', f'请在头显应用填 {host} 并点 Connect，打开 Head / Controller / Send，'
                          '关闭 Switch w/ A Button。')
            else:
                self.emit('stage', '请戴好 Quest、保持应用在前台。')
            if options.mode == 'hardware':
                self._log('核对模型与实物姿态后，戴好头显、拿起手柄。'
                          '就绪后在界面点击 START 或在交互终端输入 START。')
            else:
                self._log('戴好头显、拿稳手柄，先不要按手柄按键；仿真会自动准备就绪。')
            self._log(HAND_CONTROLS_HINT)
            last_status = ''
            last_logged_status = ''
            start_failure = ''
            while not self.cancel.is_set():
                self._check_cancel()
                if headset is not None:
                    headset._check_headset_alive()
                if launch.poll() is not None:
                    raise SetupError(f'ROS 遥操已退出（{launch.returncode}），请查看日志后重新连接。')
                if any(process.poll() is not None for process in self.processes
                       if process != launch):
                    raise SetupError('本次启动的设备服务或机器人进程已退出，请查看日志后重新连接。')
                self.monitor.spin(0.1)
                status = self.monitor.status()
                if options.mode == 'hardware':
                    # Keep new faults visible immediately. Repeated readings
                    # (including +0.0/-0.0 chatter) are not a new session event.
                    # Never append an old START failure to background log lines.
                    status_key = _STATUS_READING.sub('<reading>', status)
                    if status_key != last_logged_status:
                        self._log('会话状态：' + status)
                        last_logged_status = status_key
                if start_failure:
                    status = f'START 未完成：{start_failure}\n{status}'
                if options.mode == 'hardware':
                    self.emit('motion_ready', self.monitor.motion_ready())
                if status != last_status:
                    self.emit('status', status)
                    last_status = status
                try:
                    action, generation = self._next_action()
                except queue.Empty:
                    continue
                try:
                    if action == 'start':
                        start_failure = ''
                        self.last_start_progress = ''
                        self.last_start_progress_log = None
                        self.emit('motion_ready', False)
                    ok, message = self.monitor.control(action)
                except RuntimeError as exc:
                    ok, message = False, str(exc)
                finally:
                    self._finish_action(action, generation)
                self._log(('操作完成：' if ok else '操作未完成：') + message)
                if action == 'start':
                    start_failure = '' if ok else _brief_start_failure(message)
                    self.emit('status', '遥操已开启：' + message if ok else
                              'START 未完成：' + start_failure)
                elif action == 'damp':
                    start_failure = ''
            success = True
        except Cancelled:
            success = True
        except Exception as exc:
            self.emit('error', str(exc))
            cause = '头显连接丢失' if isinstance(exc, HeadsetDisconnected) else '运行错误'
            failure = f'{cause}：{exc}'
        finally:
            try:
                try:
                    reason = failure or self.stop_reason or '会话取消'
                    self._log(f'{time.strftime("%Y-%m-%d %H:%M:%S %z")} 会话结束原因：{reason}')
                    self.emit('stage', '正在停止本次启动的进程…')
                finally:
                    self._cleanup()
            except Exception as exc:
                success = False
                self.emit('error', f'清理失败：{exc}')
            self.emit('done', '已停止，可以重新连接。' if success else '连接失败，请按提示处理后重试。')
        return success
