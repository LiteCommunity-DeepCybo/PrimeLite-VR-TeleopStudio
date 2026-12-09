"""Headless VR operator console: the Tk state machine without widgets.

The local webserver renders this state as JSON and the browser UI only mirrors
it. Every interaction that the Tk console offers (headset ownership, USB
discovery, session worker, calibration prompts, profile and CAN files) has one
implementation here so the two front ends cannot drift apart.

Nothing in this module opens a window. ``vr_gui`` is imported only for its
label/action constants so both consoles reject the same requests with the same
words.
"""

from collections import deque
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
import queue
import threading
import time

from vr_devices import MODEL_LABELS, device_family
from vr_gui import (
    CALIBRATION_METHOD_LABELS, CALIBRATION_NOTES, CONNECTION_LABELS, IK_LABELS,
    MODE_LABELS, PARAMETER_GROUPS, STUDIO_BRAND, STUDIO_NAME, STUDIO_ROLE, VERSION,
    available_actions, parameter_group, show_rviz_window,
)
from vr_paths import default_hardware_config
from vr_profile import (
    PARAMETER_FIELDS, SessionOptions, dropped_legacy_gains, load_profile,
    save_profile, validate_options,
)
from vr_session import Cancelled, ROOT, Session


LOG_LIMIT = 200_000
LOG_TAIL = 20_000
EVENT_LIMIT = 200
EVENT_TAIL = 50
# Reference station stages: label and one-based step of five.
CALIBRATION_STAGES = {
    'prepare': ('确认机身', 1),
    'connect': ('连接标定驱动', 2),
    'sample': ('标定采样', 3),
    'save': ('校验并保存', 4),
    'done': ('本机标定完成', 5),
}
CALIBRATION_STAGE_TOTAL = len(CALIBRATION_STAGES)
# Internal profile keys stay range/ii_pose; the reference names are full/quick.
CALIBRATION_METHOD_KEYS = {'range': 'full', 'ii_pose': 'quick'}
CALIBRATION_PROMPTS = {
    'pose_ready': '快速标定：双臂自然下垂、双肘伸直、肩部旋转和手腕对齐实体中立标记；'
                  '确认后稳定采集 1 秒。旧夹爪端点通过校验时直接沿用。',
    'waiting': '正在采集或处理，请保持姿态并等待；此阶段不接受输入。',
    'gripper_sampling': '夹爪闭合端：把两个夹爪轻合到机械全闭端并保持静止；'
                        '确认后采集 1 秒，全开端按名义 330° 行程推算。',
    'sampling': '完整标定：逐关节手动扫到两端机械限位（至少理论行程 95%），'
                '左右夹爪从微张轻合到闭合端；完成后确认保存全部 16 轴。',
    'menu': '采样已冻结：选择保存范围，或重新采集。',
    'can_ids': '请输入逗号分隔的 CAN ID；空白仅返回保存菜单，不写入文件。',
}
CALIBRATION_PROMPT_CHOICES = {
    'pose_ready': [{'id': 'capture', 'label': '确认零位并采集', 'value': ''}],
    'sampling': [{'id': 'capture', 'label': '已完成全部扫程，保存标定', 'value': ''}],
    'gripper_sampling': [{'id': 'capture', 'label': '夹爪已合到全闭端，采集', 'value': ''}],
    'menu': [{'id': '1', 'label': '保存全部', 'value': '1'},
             {'id': '2', 'label': '仅存机械臂', 'value': '2'},
             {'id': '3', 'label': '仅存夹爪', 'value': '3'},
             {'id': '4', 'label': '指定 CAN ID', 'value': '4'},
             {'id': 'r', 'label': '重新采集', 'value': 'r'},
             {'id': 'cancel', 'label': '放弃标定', 'value': ''}],
    'can_ids': [],
}
GRIPPER_MODE_NOTES = {
    'reuse': '夹爪端点：沿用本机已通过校验的旧端点（本次不重新采爪）。',
    'capture': '夹爪端点：本次同场采集两个夹爪闭合端，并按名义 330° 推算全开端。',
    'mixed': '夹爪端点：部分沿用旧端点，其余本次采集闭合端。',
}
SIMULATION_NOTE = '仿真无需 START。松开手柄控制键约 0.3 秒后即可跟随虚拟机器人。'
HARDWARE_NOTE = ('启动检查会使能电机并进入零力矩。扶稳双臂，先核对 RViz 与实物姿态，'
                 '再松开手柄按键并点 START。停止跟随后进入阻尼，双臂可能缓慢下垂。')
HANDS_HINT = ('左 X / 右 A 按住跟随，松开保持。左 Y / 右 B 分侧回零。'
              '\nTrigger 开爪，Grip 合爪。')


class ConsoleBusy(RuntimeError):
    """A session or the headset is already active."""


class ConsoleClosed(RuntimeError):
    """The console is shutting down."""


def _now():
    return time.strftime('%H:%M:%S')


class WebConsole:
    """Own the same state ``TeleopGui`` keeps in widgets, without Tk."""

    def __init__(self, *, start_threads=True, root=ROOT):
        self.root = Path(root)
        self.profile_path = self.root / 'lite_config/vr_gui.json'
        self._lock = threading.RLock()
        self._closed = threading.Event()
        self._events = queue.Queue(maxsize=3000)
        self._generation = 0
        self._session = None
        self._worker = None
        self._rviz_pid = None
        self._closing = False
        self._stopping = False
        self._motion_ready = False
        self._motion_blocked = False
        self._last_error = ''
        self._task = ''
        self._active_mode = 'simulation'
        self._prompt = 'closed'
        self._calibration_group = 'all'
        self._calibration_auto_save = True
        self._calibration_status = 'idle'
        self._calibration_progress = None
        self._calibration_stage_started = None
        self._calibration_result = None
        self._calibration_grippers = None
        self._scan = None
        self._binding_cache = None
        # Options, mirrors the Tk StringVars after profile load.
        self._mode = 'simulation'
        self._connection = 'usb'
        self._device = 'pico5'
        self._serial = ''
        self._serial_display = ''
        self._auto_family = ''
        self._robot_mode = 'arms_grippers'
        self._hardware = str(default_hardware_config())
        self._calibration_file = str(self.root / 'lite_config/calibration.yaml')
        self._rviz = True
        self._ik = 'lite_differential'
        # Reference default is the full-sweep method (internal key 'range');
        # an existing profile still restores the operator's saved choice.
        self._calibration_method = next(iter(CALIBRATION_METHOD_LABELS.values()))
        self._parameters = {field.key: str(field.default) for field in PARAMETER_FIELDS}
        # Headset ownership and ADB discovery.
        self._headset_owner = None
        self._headset_target = None
        self._headset_phase = ''
        self._connected_serial = ''
        self._headset_status = '头显尚未连接'
        self._usb_devices = None
        self._usb_scan = None
        self._usb_error = ''
        self._usb_note = ''
        self._scanning = False
        # CAN inventory.
        self._can_ports = []
        self._port_left = ''
        self._port_right = ''
        self._port_info = '读取本机的 CAN 接口与 USB 串号，选择两臂对应的物理适配器。'
        # Operator-facing texts and streams.
        self._status = '等待连接｜选择头显和运行模式，然后开启遥操。'
        self._stage = ''
        self._log_text = ''
        self._log_total = 0
        self._event_seq = 0
        self._events_seen = deque(maxlen=EVENT_LIMIT)
        if self.profile_path.exists():
            try:
                self._apply_profile(load_profile(self.profile_path))
                self._log(f'已读取参数：{self.profile_path}\n')
                self._record_event('已读取本机参数')
                dropped = dropped_legacy_gains(self.profile_path)
                if dropped:
                    self._log('旧参数档中的整臂增益 ' + '、'.join(dropped)
                              + ' 已弃用：关节增益改为按关节设置，本次使用原程序增益表。\n')
            except (ValueError, OSError, TypeError) as exc:
                self._log(f'参数档未读取，使用默认值：{exc}\n')
                self._record_event('参数档读取失败，已使用默认值')
        self._refresh_texts()
        self._pump_thread = None
        self._usb_thread = None
        if start_threads:
            self._pump_thread = threading.Thread(
                target=self._pump_loop, name='vr-web-console', daemon=True)
            self._pump_thread.start()
            self._usb_thread = threading.Thread(
                target=self._usb_loop, name='vr-web-discovery', daemon=True)
            self._usb_thread.start()
            self._scan_usb()

    # ------------------------------------------------------------------ texts
    def _model_key(self):
        return self._device

    def _refresh_texts(self):
        """Recompute the notes the Tk console derives from the current options."""
        method = self._calibration_method
        self._calibration_note = CALIBRATION_NOTES.get(method, '请选择一种标定方式。')
        self._mode_note = SIMULATION_NOTE if self._mode == 'simulation' else HARDWARE_NOTE
        transport = self._connection
        if device_family(self._device) == 'pico':
            if transport == 'usb' or (self._headset_phase == 'ready'
                                      and self._connected_serial):
                host = '填 127.0.0.1 并点 Connect'
            elif self._headset_phase == 'ready':
                host = '填电脑局域网 IP 并点 Connect'
            else:
                host = '无线 ADB 填 127.0.0.1，原生局域网填电脑 IP，然后点 Connect'
            device = f'PICO：{host}，打开 Head / Controller / Send，关闭 Switch w/ A Button。'
        else:
            device = ('Quest：首次使用请通过 USB 授权调试。' if transport == 'usb' else
                      'Quest Wi-Fi：电脑与头显接入同一局域网；首次无线连接可先插 USB。')
        self._device_hint = device

    # ------------------------------------------------------------------- log
    def _log(self, text):
        if not text:
            return
        self._log_text += str(text)
        self._log_total += len(str(text))
        if len(self._log_text) > LOG_LIMIT:
            self._log_text = self._log_text[len(self._log_text) - LOG_LIMIT // 2:]

    def _record_event(self, message):
        message = str(message).strip()
        if not message or (self._events_seen and self._events_seen[-1]['text'] == message):
            return
        self._event_seq += 1
        self._events_seen.append({'seq': self._event_seq, 'time': _now(), 'text': message})

    def log_chunk(self, after=None):
        with self._lock:
            text = self._log_text
            total = self._log_total
        start = total - len(text)
        if after is None:
            return text[-LOG_TAIL:], total
        if after < start or after > total:
            return text, total
        return text[after - start:], total

    def events_since(self, after=None):
        with self._lock:
            events = list(self._events_seen)
            cursor = self._event_seq
        if after is None:
            return events[-EVENT_TAIL:], cursor
        return [event for event in events if event['seq'] > after], cursor

    # --------------------------------------------------------------- factory
    def _emit(self, token, kind, value):
        event = (token, kind, value)
        try:
            self._events.put_nowait(event)
        except queue.Full:
            if kind != 'log':
                try:
                    self._events.get_nowait()
                    self._events.put_nowait(event)
                except (queue.Empty, queue.Full):
                    pass

    def _begin(self, task, factory, operation):
        with self._lock:
            if self._closing:
                raise ConsoleClosed('控制台正在关闭')
            if self._worker is not None:
                raise ConsoleBusy('已有会话或工具在运行')
            self._cancel_usb_scan()
            self._generation += 1
            token = self._generation
            self._rviz_pid = None
            self._last_error = ''
            self._prompt = 'closed'
            self._stopping = False
            self._motion_ready = False
            self._motion_blocked = False
            self._task = task
            self._active_mode = self._mode
            if task == 'teleop' and not self._headset_owner:
                self._headset_status = '头显连接由当前遥操会话管理，请查看会话状态。'
            try:
                session = factory(emit=lambda kind, text: self._emit(token, kind, text))
            except (OSError, ValueError, RuntimeError, TypeError) as exc:
                self._startup_error('启动检查失败', str(exc))
                raise ValueError(f'启动检查失败：{exc}') from exc
            self._session = session
            self._status = '正在准备，请查看日志……'

            def run():
                try:
                    operation(session)
                except Exception as exc:  # noqa: BLE001 - reported like the Tk console
                    self._emit(token, 'error', str(exc))

            worker = threading.Thread(target=run, name='vr-web-session', daemon=False)
            self._worker = worker
            worker.start()

    def _startup_error(self, context, error):
        text = f'{context}：{error}' if error else context
        self._last_error = text
        self._motion_ready = False
        self._motion_blocked = True
        self._status = text
        self._log(text + '\n')
        self._record_event(text)

    # ------------------------------------------------------------------ pump
    def _pump_loop(self):
        while not self._closed.is_set():
            self.pump_once()
            time.sleep(0.1)

    def pump_once(self):
        pending = []
        while len(pending) < 400:
            try:
                pending.append(self._events.get_nowait())
            except queue.Empty:
                break
        with self._lock:
            for token, kind, value in pending:
                self._handle_event(token, kind, value)
            worker = self._worker
            finished_worker = worker is not None and not worker.is_alive()
        if finished_worker:
            worker.join()
            with self._lock:
                if self._worker is worker:
                    self._worker = None
                    self._session = None
                    self._rviz_pid = None
                    if self._task == 'teleop' and not self._headset_owner:
                        self._headset_status = '遥操会话已结束'
                    if (self._task == 'calibration'
                            and self._calibration_status == 'running'):
                        self._calibration_status = (
                            'interrupted' if self._stopping else 'failed')
                    if self._stopping or self._closing:
                        self._stop_headset('会话停止，释放头显')
                    self._motion_ready = False
                    self._motion_blocked = True
                    self._prompt = 'closed'
        with self._lock:
            if (self._closing and self._worker is None
                    and self._headset_owner is None and not self._usb_scan):
                self._closed.set()

    def _handle_event(self, token, kind, value):
        if kind == 'headset_ready':
            self._headset_event('headset_ready', *value)
            return
        if kind == 'headset_lost':
            self._headset_event('headset_lost', *value)
            return
        if kind == 'headset_closed':
            self._headset_event('headset_closed', *value)
            return
        if token != self._generation:
            return
        if kind == 'rviz_pid':
            self._rviz_pid = value if type(value) is int and value > 0 else None
            return
        if kind == 'usb_devices':
            scan, devices, error = value
            if self._usb_scan is scan:
                self._usb_scan = None
                self._usb_devices, self._usb_error = devices, error
                self._show_usb_devices()
                if self._headset_phase == 'ready' and self._connected_serial:
                    online = any(device.serial == self._connected_serial
                                 and device.state == 'device' for device in devices)
                    if error or not online:
                        self._headset_status = f'ADB 连接待恢复 · {self._connected_serial}'
                    else:
                        self._show_connected_transport()
            return
        if kind == 'motion_ready':
            self._motion_ready = (value is True and self._worker is not None
                                  and self._task == 'teleop'
                                  and self._active_mode == 'hardware'
                                  and not (self._closing or self._stopping
                                           or self._motion_blocked))
            return
        if kind == 'calibration_prompt':
            self._prompt = str(value)
            return
        if kind == 'calibration_progress':
            self._handle_calibration_progress(value)
            return
        if kind == 'calibration_grippers':
            self._calibration_grippers = value if isinstance(value, dict) else None
            return
        if kind == 'calibration_result':
            self._handle_calibration_result(value)
            return
        if kind == 'scan_result':
            self._handle_scan_result(value)
            return
        if kind == 'error':
            if self._task == 'calibration' and self._calibration_status == 'running':
                self._calibration_status = 'failed'
            self._last_error = (str(value) if not self._last_error
                                else self._last_error + '；' + str(value))
        if kind in ('error', 'done'):
            self._rviz_pid = None
            self._motion_ready = False
            self._motion_blocked = True
        if kind == 'done' and self._task == 'calibration':
            self._calibration_status = (
                'succeeded' if (self._calibration_result or {}).get('ok') is True
                else 'interrupted' if self._stopping else 'failed')
        if kind == 'done' and self._task == 'can':
            value = str(value) + ' 本操作未进行机器人标定。'
        if kind in ('stage', 'error', 'done'):
            self._record_event(str(value))
        if kind in ('stage', 'status', 'error', 'done') and not self._closing:
            if kind == 'done' and self._task in ('calibration', 'can', 'scan'):
                reason = f' 原因：{self._last_error}' if self._last_error else ''
                self._status = str(value) + reason
            else:
                self._status = self._last_error or str(value)
        if kind == 'stage':
            self._stage = str(value)
        if kind == 'status':
            return
        self._log(str(value) if kind == 'console' else str(value).rstrip('\n') + '\n')

    # ---------------------------------------------------- structured results
    def _handle_calibration_progress(self, payload):
        if not isinstance(payload, dict):
            return
        self._calibration_progress = payload
        self._calibration_stage_started = time.monotonic()
        if self._calibration_status != 'running' and not self._closing:
            self._calibration_status = 'running'
        label = str(payload.get('label') or '')
        detail = str(payload.get('detail') or '')
        if label:
            line = f"阶段 {payload.get('step')}/{payload.get('total')} {label}"
            self._record_event(line + (f'：{detail}' if detail else ''))
            if detail:
                self._log(f'{line}：{detail}\n')

    def _handle_calibration_result(self, payload):
        if not isinstance(payload, dict):
            return
        self._calibration_result = payload
        self._record_event(str(payload.get('message') or '标定结果已更新'))
        for row in payload.get('axis') or []:
            if not isinstance(row, dict):
                continue
            state = str(row.get('state') or '')
            if state in ('ok', 'preserved'):
                continue
            self._log(f"  {row.get('name', '?')}: [未通过] {row.get('detail', '')}\n")
        note = GRIPPER_MODE_NOTES.get(payload.get('gripper_mode'))
        if note:
            self._log(note + '\n')

    def _handle_scan_result(self, payload):
        if not isinstance(payload, dict):
            return
        self._scan = payload
        lines = [str(line) for line in payload.get('summary') or []]
        if lines:
            self._log('\n'.join(lines) + '\n')
            for line in lines:
                self._record_event(line)

    def _gripper_mode(self):
        state = self._calibration_grippers
        if isinstance(state, dict) and state.get('mode'):
            return state['mode']
        result = self._calibration_result
        if isinstance(result, dict) and result.get('gripper_mode'):
            return result['gripper_mode']
        return None

    def _gripper_sources(self):
        state = self._calibration_grippers
        if isinstance(state, dict) and isinstance(state.get('grippers'), list):
            return state['grippers']
        result = self._calibration_result
        if isinstance(result, dict) and isinstance(result.get('grippers'), list):
            return result['grippers']
        return []

    @staticmethod
    def normalized_method(method):
        return CALIBRATION_METHOD_KEYS.get(method, method if method in
                                           ('full', 'quick') else 'full')

    def _method_key(self, method):
        if method in ('full', 'quick'):
            for key, value in CALIBRATION_METHOD_KEYS.items():
                if value == method:
                    return key
        if method in CALIBRATION_METHOD_KEYS:
            return method
        raise ValueError('标定方式必须是 full 或 quick')

    def _binding_state(self):
        """Resolve both USB serials, cached until the hardware file changes."""
        from vr_profile import load_hardware_config
        from vr_robot_tools import ScanSession
        path = Path(self._hardware)
        try:
            stamp = path.stat().st_mtime_ns
        except OSError:
            stamp = None
        key = (str(path), stamp, self._robot_mode)
        cached = self._binding_cache
        if cached is not None and cached[0] == key:
            return cached[1]
        try:
            config = load_hardware_config(path, self._robot_mode)
            value = ScanSession.binding_state(config)
        except (OSError, ValueError, TypeError) as exc:
            value = (False, str(exc))
        self._binding_cache = (key, value)
        return value

    def scan_snapshot(self):
        payload = self._scan if isinstance(self._scan, dict) else None
        running = self._worker is not None and self._task == 'scan'
        buses = list(payload.get('buses') or []) if payload else []
        expected_default = 16 if self._robot_mode == 'arms_grippers' else 14
        if payload is None:
            report_state = 'none'
        elif running:
            report_state = 'running'
        elif (not buses or payload.get('error')
              or any(record.get('scan_state') == 'error' for record in buses)):
            report_state = 'incomplete'
        elif self._scan_is_stale(payload):
            report_state = 'stale'
        else:
            report_state = 'ready'
        binding_ready, binding_message = self._binding_state()
        result = self._calibration_result if isinstance(self._calibration_result, dict) else None
        return {
            'report_state': report_state,
            'run': payload.get('run') if payload else None,
            'report_url': None,
            'time': payload.get('time') if payload else None,
            'hardware_ok': payload.get('hardware_ok') if payload else None,
            'attempted': bool(payload.get('attempted')) if payload else False,
            'expected_total': ((payload.get('expected_total') or expected_default)
                               if payload else expected_default),
            'confirmed_total': payload.get('confirmed_total') if payload else None,
            'binding_ready': binding_ready,
            'binding_message': binding_message,
            'calibration_ok': bool(result.get('ok')) if result else None,
            'calibration_message': (str(result.get('message') or '') if result else None),
            'error': payload.get('error', '') if payload else '',
            'buses': buses,
        }

    def _scan_paths(self):
        return (Path(self._hardware),
                self.root / 'lite_config/can_ports.yaml',
                Path(self._calibration_file))

    def _scan_is_stale(self, payload):
        try:
            stamp = datetime.strptime(
                str(payload.get('time') or ''), '%Y-%m-%dT%H:%M:%S%z').timestamp()
        except (TypeError, ValueError):
            return False
        for path in self._scan_paths():
            try:
                if path.stat().st_mtime > stamp:
                    return True
            except OSError:
                continue
        return False

    def _calibration_progress_view(self):
        progress = self._calibration_progress
        if not isinstance(progress, dict):
            return None
        view = dict(progress)
        started = self._calibration_stage_started
        view['stage_elapsed_s'] = (round(time.monotonic() - started, 1)
                                   if started is not None else None)
        return view

    def _calibration_prompt_choices(self):
        active = (self._worker is not None and self._task == 'calibration'
                  and not self._closing and not self._stopping)
        if not active:
            return []
        return [dict(item) for item in CALIBRATION_PROMPT_CHOICES.get(self._prompt, [])]

    def _calibration_labels(self):
        method = self.normalized_method(self._calibration_method)
        label = '上下极限全行程扫描' if method == 'full' else '自然下垂姿态快速标定'
        return {'start': '开始标定',
                'start_label': f'开始标定（{label}）',
                'pose_ready': '确认零位并采集',
                'sampling': '已完成全部扫程，保存标定',
                'gripper_sampling': ('只采闭合端并保存'
                                     if self._calibration_group == 'grippers'
                                     else '夹爪已合闭，采集')}

    # --------------------------------------------------------------- headset
    def _connection_target(self):
        return self._device, self._serial.strip(), self._connection

    def connect_headset(self):
        with self._lock:
            if self._worker is not None:
                raise ConsoleBusy('会话进行中')
            if self._headset_owner is not None:
                raise ConsoleBusy('头显已连接或正在连接')
            self._cancel_usb_scan()
            owner = self._headset_owner = Session()
            target = self._headset_target = self._connection_target()
            self._headset_phase = 'connecting'
            self._headset_status = '正在连接头显…'

        def connect():
            error = ''
            prepared = False
            try:
                serial = owner.connect_headset(*target)
                prepared = True
                self._emit(None, 'headset_ready', (owner, serial))
                while not owner.cancel.wait(1.0):
                    owner._check_headset_alive()
            except Cancelled:
                pass
            except Exception as exc:  # noqa: BLE001 - reported as a status line
                if not prepared or not owner.cancel.is_set():
                    error = f'头显连接失败：{exc}'
                    if prepared:
                        self._emit(None, 'headset_lost', (owner, error))
                        owner.cancel.wait()
            finally:
                try:
                    owner.disconnect_headset()
                except Exception as exc:  # noqa: BLE001 - append to the same report
                    error = f'{error} 头显清理失败：{exc}'.strip()
                self._emit(None, 'headset_closed', (owner, error))

        threading.Thread(target=connect, name='vr-web-headset', daemon=False).start()
        return True

    def disconnect_headset(self, reason='网页控制台断开头显'):
        with self._lock:
            owner = self._headset_owner
            if owner is None:
                return False
            if self._worker is not None and self._task == 'teleop':
                self._stop_locked(reason)
                return True
            if self._headset_phase != 'disconnecting':
                self._headset_phase = 'disconnecting'
                self._headset_status = '正在断开头显…'
                owner.stop(reason)
            return True

    def _stop_headset(self, reason='网页控制台断开头显'):
        with self._lock:
            owner = self._headset_owner
            if owner is None:
                return
            if self._worker is not None and self._task == 'teleop':
                self._stop_locked(reason)
                return
            if self._headset_phase != 'disconnecting':
                self._headset_phase = 'disconnecting'
                self._headset_status = '正在断开头显…'
                owner.stop(reason)

    def _headset_event(self, kind, owner, value):
        if owner is not self._headset_owner:
            return
        if kind == 'headset_lost':
            self._stop_headset(f'头显连接丢失：{value}')
            self._headset_status = value
        elif kind == 'headset_ready':
            if self._headset_phase != 'connecting':
                return
            self._headset_phase = 'ready'
            self._connected_serial = value
            self._show_connected_transport()
        else:
            self._headset_owner = self._headset_target = None
            self._headset_phase = ''
            self._connected_serial = ''
            self._headset_status = value or '头显已断开'
            if not self._closing:
                self._scan_usb(quiet=True)
        status = self._headset_status
        self._log(status + '\n')
        self._record_event(status)
        self._refresh_texts()

    def _show_connected_transport(self):
        pico = device_family(self._model_key()) == 'pico'
        wifi = self._connection == 'wifi'
        if pico and self._connected_serial:
            transport = '无线 ADB' if wifi else 'USB'
            text = (f'{transport} 已连接 {self._connected_serial} · ADB/63901 隧道已就绪。'
                    '请在头显应用填 127.0.0.1 并点 Connect。')
        elif pico and wifi:
            address = getattr(self._headset_owner, 'lan_address', '') or '电脑的局域网 IP'
            text = f'原生局域网 · PC-Service 已准备。请在头显应用填 {address} 并点 Connect。'
        else:
            text = f'{self._connection} 已连接 {self._connected_serial} · 头显应用已准备。'
        self._headset_status = text + ' 追踪数据在开启仿真或遥操后检查。'

    # ------------------------------------------------------------- usb scan
    def _usb_loop(self):
        while not self._closed.wait(5.0):
            with self._lock:
                busy = (self._worker is not None or self._closing
                        or self._headset_phase in ('connecting', 'disconnecting'))
            if not busy:
                self._scan_usb(quiet=True)

    def _scan_usb(self, quiet=False):
        with self._lock:
            if (self._usb_scan is not None or self._scanning or self._closing
                    or self._worker is not None
                    or self._headset_phase in ('connecting', 'disconnecting')):
                return
            scan = self._usb_scan = Session()
            token = self._generation
        if not quiet:
            self._usb_note = '正在读取 USB 设备…'

        def scan_devices():
            try:
                devices, error = scan.list_devices(), ''
            except Exception as exc:  # noqa: BLE001 - surfaced in the device panel
                devices, error = [], f'ADB 设备读取失败：{exc}'
            self._emit(token, 'usb_devices', (scan, devices, error))

        threading.Thread(target=scan_devices, name='vr-web-discovery', daemon=True).start()

    def scan_devices(self):
        """Read the ADB inventory synchronously for the device refresh button."""
        with self._lock:
            if self._closing:
                raise ConsoleClosed('控制台正在关闭')
            if self._worker is not None:
                raise ConsoleBusy('会话进行中')
            if self._scanning or self._usb_scan is not None:
                raise ConsoleBusy('正在读取 ADB 设备')
            self._scanning = True
        try:
            session = Session()
            try:
                devices, error = session.list_devices(), ''
            except Exception as exc:  # noqa: BLE001 - surfaced in the device panel
                devices, error = [], f'ADB 设备读取失败：{exc}'
        finally:
            with self._lock:
                self._scanning = False
        with self._lock:
            self._usb_devices, self._usb_error = devices, error
            self._show_usb_devices()
            if self._headset_phase == 'ready' and self._connected_serial:
                online = any(device.serial == self._connected_serial
                             and device.state == 'device' for device in devices)
                if error or not online:
                    self._headset_status = f'ADB 连接待恢复 · {self._connected_serial}'
                else:
                    self._show_connected_transport()
            return {'devices': self._headset_devices(), 'error': error,
                    'note': self._usb_note, 'status': self._headset_status}

    def _cancel_usb_scan(self):
        if self._usb_scan is not None:
            self._usb_scan.stop()
            self._usb_scan = None

    def _show_usb_devices(self):
        transport = self._connection
        devices = [device for device in self._usb_devices or []
                   if device.transport == transport]
        if self._auto_family:
            eligible = {device.model_key for device in devices if device.state == 'device'
                        and device.kind == self._auto_family
                        and device.model_key in MODEL_LABELS}
            if len(eligible) == 1:
                self._auto_family = ''
                self._device = eligible.pop()
        model = self._model_key()
        matches = [device for device in devices if device.model_key == model]
        pinned = self._serial.strip()
        if (self._headset_owner is not None
                and self._headset_target != self._connection_target()):
            self._stop_headset('网页控制台更换头显或连接方式')
        chosen = next((device for device in devices if device.serial == pinned), None)
        automatic_matches = ([device for device in matches if device.state == 'device']
                             if transport == 'wifi' else matches)
        if not pinned and len(automatic_matches) == 1:
            chosen = automatic_matches[0]
        automatic = chosen.serial if chosen and chosen.state == 'device' else ''
        native_lan = (transport == 'wifi' and device_family(model) == 'pico'
                      and self._headset_phase == 'ready' and not self._connected_serial)
        if native_lan:
            automatic = ''
        if self._serial_display != (pinned or automatic):
            self._serial_display = pinned or automatic
        if native_lan:
            self._usb_note = '当前会话使用原生局域网。断开后可选择无线 ADB 端点。'
            return
        if self._usb_error:
            self._usb_note = self._usb_error
            return
        if self._usb_devices is None:
            self._usb_note = '正在读取 ADB 设备…' if self._usb_scan else '点击刷新可查看 ADB 设备。'
            return
        if not devices:
            if transport == 'wifi' and device_family(model) == 'pico':
                self._usb_note = '未发现无线 ADB。可填头显 IP:端口，留空将使用原生局域网。'
            elif transport == 'wifi':
                self._usb_note = '可输入头显 IP:端口，或接好已授权的 USB 头显后点连接。'
            else:
                self._usb_note = '未发现 USB 头显。接好数据线并允许 USB 调试后点击刷新。'
            return
        labels = {'pico': 'PICO', 'quest': 'Quest', '': '设备'}
        descriptions = []
        for device in devices:
            state = {'device': '', 'unauthorized': '（未授权）',
                     'offline': '（离线）'}.get(device.state, f'（{device.state}）')
            descriptions.append(
                f'{labels.get(device.kind, device.kind)} {device.model} '
                f'{device.serial}{state}'.strip())
        if pinned and not chosen:
            note = ('连接时将尝试此无线 ADB 地址。' if transport == 'wifi' else
                    '未找到指定序列号。请重新选择或清空序列号。')
        elif chosen and chosen.state == 'device' and chosen.model_key != model:
            note = f'指定设备与所选 {model} 不符，请切换头显或更换序列号。'
        elif chosen and chosen.state != 'device':
            note = ('请核对无线调试授权和地址。' if transport == 'wifi'
                    else '请在头显中允许 USB 调试或重新连接数据线。')
        elif chosen:
            note = '已指定设备。' if pinned else '已自动识别。'
        elif len(automatic_matches) > 1:
            note = f'发现多台 {model}，请从下拉框选择序列号。'
        elif transport == 'wifi' and device_family(model) == 'pico':
            note = '未发现匹配的已授权无线 ADB，地址留空将使用原生局域网。'
        else:
            note = f'所选 {model} 未识别，请核对头显类型。'
        self._usb_note = note + ' 当前 ADB：' + '、'.join(descriptions)

    # --------------------------------------------------------------- options
    def _model_label(self):
        return MODEL_LABELS.get(self._device, self._device)

    def _options(self, validate=True):
        options = SessionOptions(
            mode=self._mode, connection=self._connection, robot_mode=self._robot_mode,
            hardware_config=self._hardware.strip(),
            calibration_file=self._calibration_file.strip(), rviz=self._rviz,
            device=self._device, serial=self._serial.strip(),
            parameters=dict(self._parameters),
            calibration_method=self._calibration_method, ik_backend=self._ik,
        )
        return validate_options(options, self.root) if validate else options

    def _profile_data(self):
        options = self._options(validate=False)
        checked = validate_options(SessionOptions(parameters=options.parameters), self.root)
        data = asdict(options)
        data['parameters'] = checked.parameters
        data.update(device=self._device, serial=self._serial.strip())
        return data

    def _apply_profile(self, data):
        self._mode = 'simulation'
        model = data.get('device', 'pico')
        self._device = {'pico': 'pico5', 'quest': 'quest3'}.get(model, model)
        self._auto_family = model if model in ('pico', 'quest') else ''
        self._connection = data.get('connection', 'usb')
        self._serial = data.get('serial', '')
        self._serial_display = self._serial
        self._robot_mode = data.get('robot_mode', 'arms_grippers')
        self._calibration_method = data.get('calibration_method', 'ii_pose')
        self._hardware = data.get('hardware_config', self._hardware)
        self._calibration_file = data.get('calibration_file', self._calibration_file)
        self._rviz = bool(data.get('rviz', True))
        self._ik = data.get('ik_backend', 'lite_differential')
        values = data.get('parameters', {})
        for field in PARAMETER_FIELDS:
            self._parameters[field.key] = str(values.get(field.key, field.default))
        self._refresh_texts()

    # ---------------------------------------------------------------- actions
    def set_options(self, payload):
        with self._lock:
            if self._closing:
                raise ConsoleClosed('控制台正在关闭')
            if self._worker is not None:
                raise ConsoleBusy('会话进行中，不能修改选项')
            if not isinstance(payload, dict):
                raise ValueError('选项必须是对象')
            modes = set(MODE_LABELS.values())
            connections = set(CONNECTION_LABELS.values())
            iks = set(IK_LABELS.values())
            methods = set(CALIBRATION_METHOD_LABELS.values())
            connection_changed = False
            for key, value in payload.items():
                if key == 'parameters':
                    if not isinstance(value, dict):
                        raise ValueError('parameters 必须是对象')
                    for name, raw in value.items():
                        if name not in self._parameters:
                            raise ValueError(f'未知参数：{name}')
                        self._parameters[name] = str(raw).strip()
                elif key == 'mode':
                    if value not in modes:
                        raise ValueError(f'未知运行模式：{value}')
                    self._mode = value
                elif key == 'connection':
                    if value not in connections:
                        raise ValueError(f'未知连接方式：{value}')
                    connection_changed = connection_changed or value != self._connection
                    self._connection = value
                elif key == 'device':
                    if value not in MODEL_LABELS:
                        raise ValueError(f'未知头显型号：{value}')
                    if value != self._device:
                        self._auto_family = ''
                    self._device = value
                elif key == 'serial':
                    self._serial = self._serial_display = str(value).strip()
                elif key == 'robot_mode':
                    if value not in ('arms', 'arms_grippers'):
                        raise ValueError('机器人模式只能是 arms 或 arms_grippers')
                    self._robot_mode = value
                elif key == 'hardware_config':
                    self._hardware = str(value)
                elif key == 'calibration_file':
                    self._calibration_file = str(value)
                elif key == 'rviz':
                    self._rviz = bool(value)
                elif key == 'ik_backend':
                    if value not in iks:
                        raise ValueError(f'未知 IK 后端：{value}')
                    self._ik = value
                elif key == 'calibration_method':
                    if value not in methods:
                        raise ValueError(f'未知标定方式：{value}')
                    self._calibration_method = value
                else:
                    raise ValueError(f'未知选项：{key}')
            if connection_changed:
                self._serial = self._serial_display = ''
                self._cancel_usb_scan()
                self._usb_devices, self._usb_error = None, ''
            self._refresh_texts()
        if connection_changed:
            self._scan_usb()
        return True

    def save_parameters(self):
        with self._lock:
            save_profile(self._profile_data(), self.profile_path)
            self._log(f'参数已保存：{self.profile_path}；下次开启生效。\n')
        return True

    def import_profile(self, path):
        data = load_profile(Path(path))
        with self._lock:
            if self._worker is not None:
                raise ConsoleBusy('会话进行中，不能导入参数档')
            self._apply_profile(data)
            self._log(f'已导入参数档：{path}\n')
        return True

    def export_profile(self, path):
        with self._lock:
            save_profile(self._profile_data(), Path(path))
            self._log(f'已另存参数档：{path}\n')
        return True

    def choose_path(self, kind, path):
        """Apply a path chosen by a native file dialog on the server side."""
        if not path:
            return False
        if kind == 'hardware':
            return self.set_options({'hardware_config': str(path)})
        if kind == 'calibration':
            return self.set_options({'calibration_file': str(path)})
        if kind == 'profile':
            return self.import_profile(path)
        if kind == 'export':
            return self.export_profile(path)
        raise ValueError(f'未知文件类型：{kind}')

    def defaults(self):
        with self._lock:
            for field in PARAMETER_FIELDS:
                self._parameters[field.key] = str(field.default)
        return True

    def fast_simulation(self):
        with self._lock:
            for field in PARAMETER_FIELDS:
                if field.key.startswith('simulation_'):
                    self._parameters[field.key] = str(field.default)
            self._log('已应用仿真快速参数；保存后在下次开启时生效。\n')
        return True

    def match_hardware_follow(self):
        with self._lock:
            options = SessionOptions(parameters=dict(self._parameters))
            values = validate_options(options, self.root).parameters
            for source, target in (
                    ('simulation_max_joint_speed', 'max_joint_speed'),
                    ('simulation_filter_tau_s', 'filter_tau_s'),
                    ('simulation_max_translation_speed', 'max_translation_speed'),
                    ('simulation_max_rotation_speed', 'max_rotation_speed')):
                if source in values and target in self._parameters:
                    self._parameters[target] = str(values[source])
            self._log('已同步真机跟随速度、平滑与末端速度；回零限速和电机增益保持原值。'
                      '保存后在下次开启时生效。\n')
        return True

    def start(self):
        with self._lock:
            if self._closing:
                raise ConsoleClosed('控制台正在关闭')
            if self._worker is not None:
                raise ConsoleBusy('已有会话或工具在运行')
            if self._headset_phase in ('connecting', 'disconnecting'):
                raise ConsoleBusy('头显连接状态未就绪')
            mode = self._mode
            context = ('启动检查失败，真机连接未开始' if mode == 'hardware'
                       else '启动检查失败，仿真未开始')
            try:
                options = self._options()
            except (OSError, ValueError, RuntimeError, TypeError, ImportError) as exc:
                text = f'{context}：{exc}'
                self._startup_error('启动检查失败', str(exc))
                raise ValueError(text) from exc
            device, serial = self._device, self._serial.strip()
            try:
                save_profile(self._profile_data(), self.profile_path)
            except (OSError, ValueError, TypeError) as exc:
                text = f'{context}：{exc}'
                self._startup_error('启动检查失败', str(exc))
                raise ValueError(text) from exc
            prepared = ({'headset': self._headset_owner}
                        if self._headset_phase == 'ready' else {})
        self._begin('teleop', Session,
                    lambda session: session.run(device, serial=serial, options=options,
                                                **prepared))
        return True

    def start_calibration(self, group='all', method=None):
        with self._lock:
            key = (self._method_key(str(method)) if method is not None
                   else self._calibration_method)
            if group not in ('all', 'arms', 'grippers'):
                raise ValueError('标定范围只能是 all/arms/grippers')
            if self._worker is not None:
                raise ConsoleBusy('已有会话或工具在运行')
            if self._mode != 'hardware':
                raise ValueError('请先选择真机模式，再开始机器人标定。')
            if group == 'grippers' and self._robot_mode == 'arms':
                raise ValueError('仅双臂模式不提供夹爪标定，请选择 arms_grippers。')
            try:
                options = self._options(validate=False)
                save_profile(self._profile_data(), self.profile_path)
            except (OSError, ValueError, RuntimeError, TypeError, ImportError) as exc:
                self._startup_error('启动检查失败，标定未开始且未保存', str(exc))
                raise ValueError(f'无法开始标定：{exc}') from exc
            self._calibration_method = key
            self._refresh_texts()
            # The reference station has one start action per method: both finish
            # all 16 axes in one pass. The legacy group argument is still
            # accepted, but 'arms'/'all' both mean the full 16-axis calibration.
            group = 'grippers' if group == 'grippers' else 'all'
            self._calibration_group = group
            self._calibration_auto_save = True
            self._calibration_status = 'running'
            self._calibration_progress = None
            self._calibration_stage_started = None
            self._calibration_result = None
            self._calibration_grippers = None

        def operation(session):
            return session.run(options, joint_group=group, auto_save=True)

        from vr_robot_tools import CalibrationSession
        self._begin('calibration', CalibrationSession, operation)
        return True

    def start_can(self):
        with self._lock:
            if self._worker is not None:
                raise ConsoleBusy('已有会话或工具在运行')
            try:
                options = self._options(validate=False)
            except (OSError, ValueError, RuntimeError, TypeError, ImportError) as exc:
                self._startup_error('启动检查失败，CAN 准备未开始', str(exc))
                raise ValueError(f'无法检查 CAN：{exc}') from exc
        from vr_robot_tools import CanSession
        self._begin('can', CanSession, lambda session: session.run(options))
        return True

    def scan_motors(self):
        with self._lock:
            if self._worker is not None:
                raise ConsoleBusy('已有会话或工具在运行')
            if self._mode != 'hardware':
                raise ValueError('请先选择真机模式，再扫描电机。')
            try:
                options = self._options(validate=False)
            except (OSError, ValueError, RuntimeError, TypeError, ImportError) as exc:
                self._startup_error('扫描电机：扫描未开始', str(exc))
                raise ValueError(f'扫描未开始：{exc}') from exc
        from vr_robot_tools import ScanSession
        self._begin('scan', ScanSession, lambda session: session.run(options))
        return True

    def send_calibration(self, text=None):
        with self._lock:
            if self._task != 'calibration' or self._session is None:
                raise ConsoleBusy('当前没有标定会话')
            if self._stopping or self._closing:
                raise ConsoleBusy('标定正在停止')
            if self._prompt not in ('pose_ready', 'gripper_sampling', 'sampling',
                                    'menu', 'can_ids'):
                raise ConsoleBusy('当前标定阶段不接受输入')
            value = '' if text is None else str(text)
            if not self._session.control(value):
                raise ValueError('标定程序不接受此输入')
            self._prompt = 'waiting'
        return True

    def control(self, action):
        with self._lock:
            allowed = available_actions(
                self._active_mode, self._task, self._worker is not None,
                self._closing or self._stopping, motion_ready=self._motion_ready)
            if action not in allowed:
                raise ConsoleBusy('当前状态不允许该操作')
            session = self._session
            if session is None:
                raise ConsoleBusy('会话尚未启动')
            session.control(action)
        return True

    def _stop_locked(self, reason):
        self._motion_ready = False
        self._motion_blocked = True
        session = self._session
        if session is not None:
            self._stopping = True
            session.stop(reason)
            self._status = self._last_error or '正在停止并回收本次进程……'
            self._prompt = 'closed'
        else:
            self._stop_headset(reason)

    def stop(self, reason='网页控制台停止全部'):
        with self._lock:
            self._stop_locked(reason)

    def show_rviz(self):
        with self._lock:
            if not self._can_show_rviz():
                raise ConsoleBusy('当前没有可置前的 RViz 窗口')
            pid = self._rviz_pid
        try:
            show_rviz_window(pid)
        except Exception as exc:  # noqa: BLE001 - reported to the operator
            self._log(f'显示 RViz 失败：{exc}\n')
        return True

    def _can_show_rviz(self):
        worker = self._worker
        return (self._rviz_pid is not None and self._task == 'teleop'
                and worker is not None and worker.is_alive()
                and not (self._stopping or self._closing or self._motion_blocked))

    def refresh_ports(self):
        from vr_can import list_can_ports, resolve_can_config
        from vr_profile import load_hardware_config
        with self._lock:
            return self._refresh_ports_locked(list_can_ports, resolve_can_config,
                                              load_hardware_config)

    def _refresh_ports_locked(self, list_can_ports, resolve_can_config,
                              load_hardware_config):
        ports = list_can_ports()
        choices = [port['name'] for port in ports]
        config = load_hardware_config(self._hardware, self._robot_mode)
        buses = resolve_can_config(config, ports)['buses']
        for side, attr in (('left', '_port_left'), ('right', '_port_right')):
            chosen = buses['can_interface_' + side]
            if (buses.get(side + '_can_serial') or getattr(self, attr) not in choices):
                setattr(self, attr, chosen if chosen in choices else '')
        self._can_ports = ports
        self._port_info = '  ·  '.join(
            port['name'] + ' / ' + (port['serial'] or '无 USB 串号') for port in ports
        ) or '未检测到 CAN 接口。'
        return {'ports': ports, 'left': self._port_left,
                'right': self._port_right, 'info': self._port_info}

    def bind_ports(self, left, right):
        from vr_can import bind_can_ports
        with self._lock:
            if self._worker is not None:
                raise ConsoleBusy('会话进行中，不能记录 CAN 端口')
            path = bind_can_ports(self._hardware, left, right,
                                  self.root / 'lite_config/can_ports.yaml')
            self._hardware = str(path)
            save_profile(self._profile_data(), self.profile_path)
        self.refresh_ports()
        self._port_info = (f'已记录左 {left}、右 {right}。' + self._port_info)
        return {'ports': self._can_ports, 'left': self._port_left,
                'right': self._port_right, 'info': self._port_info}

    def close(self, reason='网页控制台关闭'):
        with self._lock:
            if self._closing:
                return
            self._closing = True
            self._cancel_usb_scan()
            self._stop_locked(reason)
        self.pump_once()

    def wait_closed(self, timeout=10.0):
        return self._closed.wait(timeout)

    def join(self, timeout=5.0):
        for thread in (self._pump_thread, self._usb_thread):
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout)

    @property
    def closed(self):
        return self._closed.is_set()

    @property
    def port(self):
        return getattr(self, '_port', None)

    def set_port(self, port):
        self._port = port

    # ------------------------------------------------------------- view data
    def capabilities(self):
        with self._lock:
            return self._capabilities_locked()

    def _capabilities_locked(self):
        active = self._worker is not None
        idle = not active and not self._closing
        pending = self._headset_phase in ('connecting', 'disconnecting')
        hardware = self._mode == 'hardware'
        allowed = available_actions(
            self._active_mode, self._task, active, self._closing or self._stopping,
            motion_ready=self._motion_ready)
        calibration_active = (active and self._task == 'calibration'
                              and not self._closing and not self._stopping)
        prompt = self._prompt if calibration_active else 'closed'
        controls = {
            'pose_ready': prompt == 'pose_ready',
            'sampling': prompt == 'sampling',
            'gripper_sampling': prompt == 'gripper_sampling',
            'menu': prompt == 'menu',
            'can_ids': prompt == 'can_ids',
            'input': prompt == 'can_ids',
            'start': idle and hardware,
        }
        headset_stop = idle and self._headset_phase in ('ready', 'connecting')
        return {
            'headset_connect': idle and not self._headset_owner and not pending,
            'headset_disconnect': (bool(self._headset_owner) and not pending
                                   or (idle and self._headset_phase == 'connecting')),
            'scan_devices': idle and self._usb_scan is None and not pending,
            'start_session': idle and not pending,
            'can_up': controls['start'],
            'scan_motors': controls['start'],
            # One calibration action: both methods finish all 16 axes in one pass.
            'calibrate': controls['start'],
            'calibrate_arms': controls['start'],
            'stop': bool(allowed & {'stop'}) or headset_stop,
            'damp': 'damp' in allowed,
            'start': 'start' in allowed,
            'pause': 'pause' in allowed,
            'resume': 'resume' in allowed,
            'reset': 'reset' in allowed,
            'show_rviz': self._can_show_rviz(),
            'save_parameters': idle,
            'edit_parameters': idle,
            'edit_options': idle,
            'calibration_controls': controls,
        }

    def parameters_view(self):
        return {
            'values': dict(self._parameters),
            'fields': [{'key': field.key, 'label': field.label,
                        'default': field.default, 'minimum': field.minimum,
                        'maximum': field.maximum, 'unit': field.unit,
                        'group': parameter_group(field.key)}
                       for field in PARAMETER_FIELDS],
            'groups': [{'name': name, 'caption': caption,
                        'keys': [field.key for field in PARAMETER_FIELDS
                                 if parameter_group(field.key) == name]}
                       for name, caption in PARAMETER_GROUPS],
        }

    def constants(self):
        return {
            'product': {'brand': STUDIO_BRAND, 'role': STUDIO_ROLE,
                        'name': STUDIO_NAME, 'version': VERSION},
            'models': [{'key': key, 'label': label, 'family': device_family(key)}
                       for key, label in MODEL_LABELS.items()],
            'modes': [{'key': key, 'label': label} for label, key in MODE_LABELS.items()],
            'connections': [{'key': key, 'label': label}
                            for label, key in CONNECTION_LABELS.items()],
            'robot_modes': [{'key': 'arms_grippers', 'label': '双臂与夹爪'},
                            {'key': 'arms', 'label': '仅双臂'}],
            'ik_backends': [{'key': key, 'label': label}
                            for label, key in IK_LABELS.items()],
            'calibration_methods': [
                {'key': key, 'method': CALIBRATION_METHOD_KEYS.get(key, key),
                 'label': label, 'note': CALIBRATION_NOTES.get(key, ''),
                 'default': key == 'range'}
                for label, key in CALIBRATION_METHOD_LABELS.items()],
            'calibration_stages': [
                {'stage': stage, 'label': label, 'step': step}
                for stage, (label, step) in CALIBRATION_STAGES.items()],
            'calibration_prompt_choices': CALIBRATION_PROMPT_CHOICES,
            'gripper_mode_notes': GRIPPER_MODE_NOTES,
            'groups': self.parameters_view()['groups'],
            'fields': self.parameters_view()['fields'],
            'parameter_fields': self.parameters_view()['fields'],
            'hints': {'hands': HANDS_HINT},
            'prompts': CALIBRATION_PROMPTS,
        }

    def _headset_devices(self):
        devices = self._usb_devices
        if devices is None:
            return []
        result = []
        for device in devices:
            labels = {'pico': 'PICO', 'quest': 'Quest', '': '设备'}
            state = {'device': '', 'unauthorized': '（未授权）',
                     'offline': '（离线）'}.get(device.state, f'（{device.state}）')
            result.append({
                'serial': device.serial, 'model': device.model, 'kind': device.kind,
                'product': device.product, 'state': device.state,
                'model_key': device.model_key, 'transport': device.transport,
                'label': f'{labels.get(device.kind, device.kind)} {device.model} '
                         f'{device.serial}{state}'.strip(),
            })
        return result

    def snapshot(self, events_after=None, log_after=None):
        with self._lock:
            active = self._worker is not None
            allowed = sorted(available_actions(
                self._active_mode, self._task, active,
                self._closing or self._stopping, motion_ready=self._motion_ready))
            start_label = ('连接并开启仿真' if self._mode == 'simulation'
                           else '开启 RViz / 启动检查')
            viewer = ({'number': '02', 'title': '开启 RViz 仿真'}
                      if self._mode == 'simulation' else
                      {'number': '04', 'title': '开启 RViz / 检查'})
            data = {
                'ok': True,
                'options': {
                    'mode': self._mode, 'connection': self._connection,
                    'device': self._device, 'device_label': self._model_label(),
                    'serial': self._serial, 'serial_display': self._serial_display,
                    'robot_mode': self._robot_mode,
                    'hardware_config': self._hardware,
                    'calibration_file': self._calibration_file,
                    'rviz': self._rviz, 'ik_backend': self._ik,
                    'calibration_method': self._calibration_method,
                    'calibration_note': self._calibration_note,
                    'mode_note': self._mode_note,
                    'device_hint': self._device_hint,
                },
                'headset': {
                    'phase': self._headset_phase, 'status': self._headset_status,
                    'serial': self._connected_serial,
                    'serial_display': self._serial_display,
                    'transport': self._connection,
                    'note': getattr(self, '_usb_note', ''),
                    'error': self._usb_error,
                    'connected': self._headset_phase == 'ready',
                    'button_label': {'connecting': '取消连接', 'ready': '断开头显',
                                     'disconnecting': '正在断开'}.get(
                                         self._headset_phase, '连接头显'),
                    'devices': self._headset_devices(),
                },
                'session': {
                    'task': self._task, 'active': active,
                    'stopping': self._stopping, 'motion_ready': self._motion_ready,
                    'motion_blocked': self._motion_blocked,
                    'mode': self._active_mode, 'status': self._status,
                    'stage': self._stage, 'prompt': self._prompt,
                    'rviz_pid': self._rviz_pid, 'error': self._last_error,
                    'actions': allowed, 'start_label': start_label,
                    'viewer': viewer,
                },
                'calibration': {
                    'group': self._calibration_group,
                    'method': self.normalized_method(self._calibration_method),
                    'method_key': self._calibration_method,
                    'method_label': next(
                        (label for label, key in CALIBRATION_METHOD_LABELS.items()
                         if key == self._calibration_method), ''),
                    'prompt': self._prompt if self._task == 'calibration' else 'closed',
                    'prompt_text': CALIBRATION_PROMPTS.get(
                        self._prompt, '未在标定' if self._task != 'calibration'
                        else '等待标定提示'),
                    'prompt_choices': self._calibration_prompt_choices(),
                    'controls': self._capabilities_locked()['calibration_controls'],
                    'labels': self._calibration_labels(),
                    'note': self._calibration_note,
                    'status': self._calibration_status,
                    'progress': self._calibration_progress_view(),
                    'gripper_mode': self._gripper_mode(),
                    'grippers': self._gripper_sources(),
                    'cancel_requested': bool(self._stopping
                                             and self._task == 'calibration'),
                    'result': self._calibration_result,
                },
                'scan': self.scan_snapshot(),
                'can': {'ports': list(self._can_ports), 'left': self._port_left,
                        'right': self._port_right, 'info': self._port_info},
                'parameters': {'values': dict(self._parameters)},
                'capabilities': self._capabilities_locked(),
                'cursor': {'events': self._event_seq, 'log': self._log_total},
            }
        events, cursor = self.events_since(events_after)
        chunk, offset = self.log_chunk(log_after)
        data['events'] = events
        data['log'] = {'chunk': chunk, 'offset': offset}
        data['cursor'] = {'events': cursor, 'log': offset}
        return data

    def health(self):
        with self._lock:
            return {'ok': True, 'active': self._worker is not None,
                    'task': self._task, 'motion_ready': self._motion_ready,
                    'mode': self._mode, 'status': self._status}
