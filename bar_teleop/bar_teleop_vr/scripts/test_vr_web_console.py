"""Verify the headless web console state machine without ROS, ADB or Tk."""

import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from vr_profile import PARAMETER_FIELDS, save_profile
from vr_session import Device
from vr_web_console import CALIBRATION_PROMPTS, ConsoleBusy, WebConsole


class FakeSession:
    """Stand-in for ``vr_session.Session``: no ADB, ROS or subprocess."""

    gate = None
    instances = []

    def __init__(self, emit=None, **kwargs):
        self.emit = emit
        self.stops = []
        self.controls = []
        self.cancel = threading.Event()
        self.lan_address = ''
        FakeSession.instances.append(self)

    def list_devices(self):
        return []

    def connect_headset(self, *target):
        return 'B3110'

    def disconnect_headset(self):
        return None

    def run(self, *args, **kwargs):
        self.run_kwargs = dict(kwargs)
        if FakeSession.gate is not None:
            FakeSession.gate.wait(5.0)

    def stop(self, reason=''):
        self.stops.append(reason)

    def control(self, action):
        self.controls.append(action)
        return True


def defaults():
    return {field.key: str(field.default) for field in PARAMETER_FIELDS}


class ConsoleTest(unittest.TestCase):
    """Temporary profile root, fake session factory and worker cleanup."""

    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        FakeSession.instances = []
        FakeSession.gate = None
        session_patch = patch('vr_web_console.Session', FakeSession)
        session_patch.start()
        self.addCleanup(session_patch.stop)
        self.consoles = []
        self.console = self.new_console()

    def tearDown(self):
        self.release_workers()

    def new_console(self, root=None):
        console = WebConsole(root=root or self.root, start_threads=False)
        self.consoles.append(console)
        return console

    def snapshot(self, console=None, **query):
        return (console or self.console).snapshot(**query)

    def start_blocked_session(self, console=None):
        console = console or self.console
        FakeSession.gate = threading.Event()
        self.assertTrue(console.start())
        self.assertIsNotNone(console._worker)
        self.assertTrue(console._worker.is_alive())
        return console._generation

    def release_workers(self):
        gate = FakeSession.gate
        if gate is not None:
            gate.set()
        for console in reversed(self.consoles):
            for _ in range(200):
                console.pump_once()
                if console._worker is None:
                    break
                time.sleep(0.01)


class CapabilityTest(ConsoleTest):
    def test_simulation_idle_capabilities(self):
        capabilities = self.snapshot()['capabilities']
        for key in ('headset_connect', 'scan_devices', 'start_session', 'edit_options',
                    'edit_parameters', 'save_parameters'):
            self.assertTrue(capabilities[key], key)
        for key in ('can_up', 'scan_motors', 'calibrate', 'calibrate_arms',
                    'stop', 'damp', 'start', 'pause', 'resume', 'reset', 'show_rviz',
                    'headset_disconnect'):
            self.assertFalse(capabilities[key], key)
        # The independent gripper action is gone: both methods include grippers.
        self.assertNotIn('calibrate_grippers', capabilities)
        self.assertEqual(capabilities['calibration_controls'], {
            'pose_ready': False, 'sampling': False, 'gripper_sampling': False,
            'menu': False, 'can_ids': False, 'input': False, 'start': False,
        })

    def test_hardware_idle_capabilities_follow_robot_mode(self):
        self.console.set_options({'mode': 'hardware'})
        capabilities = self.snapshot()['capabilities']
        for key in ('can_up', 'scan_motors', 'calibrate', 'calibrate_arms',
                    'start_session', 'edit_options'):
            self.assertTrue(capabilities[key], key)
        self.assertTrue(capabilities['calibration_controls']['start'])
        self.console.set_options({'robot_mode': 'arms'})
        capabilities = self.snapshot()['capabilities']
        self.assertTrue(capabilities['can_up'])
        self.assertTrue(capabilities['calibrate'])
        self.assertTrue(capabilities['calibration_controls']['start'])

    def test_scan_snapshot_reports_initial_binding_state(self):
        scan = self.snapshot()['scan']
        self.assertEqual(scan['report_state'], 'none')
        self.assertFalse(scan['attempted'])
        self.assertIsNone(scan['run'])
        self.assertIsNone(scan['report_url'])
        self.assertEqual(scan['expected_total'], 16)
        self.assertEqual(scan['buses'], [])
        self.assertIsInstance(scan['binding_ready'], bool)
        self.assertIsInstance(scan['binding_message'], str)

    def test_active_worker_locks_editing_but_keeps_stop(self):
        self.start_blocked_session()
        capabilities = self.snapshot()['capabilities']
        for key in ('headset_connect', 'scan_devices', 'start_session', 'edit_options',
                    'edit_parameters', 'save_parameters'):
            self.assertFalse(capabilities[key], key)
        self.assertTrue(capabilities['stop'])
        self.assertFalse(any(capabilities['calibration_controls'].values()))
        with self.assertRaisesRegex(ConsoleBusy, '会话进行中'):
            self.console.set_options({'mode': 'hardware'})

    def test_stop_calls_session_stop_and_marks_stopping(self):
        self.start_blocked_session()
        session = FakeSession.instances[-1]
        self.console.stop('立即停止')
        self.assertEqual(session.stops, ['立即停止'])
        snapshot = self.snapshot()
        self.assertTrue(snapshot['session']['stopping'])
        self.assertIn('正在停止', snapshot['session']['status'])
        self.assertEqual(snapshot['session']['prompt'], 'closed')
        self.assertFalse(snapshot['session']['motion_ready'])


class WorkerLifecycleTest(ConsoleTest):
    def test_pump_applies_worker_events(self):
        token = self.start_blocked_session()
        console = self.console
        console._emit(token, 'status', '正在仿真')
        console._emit(token, 'stage', '准备 RViz')
        console._emit(token, 'console', '原始输出\n')
        console._emit(token, 'rviz_pid', 4242)
        scan = object()
        console._usb_scan = scan
        console._emit(token, 'usb_devices',
                      (scan, [Device('B3110', 'device', 'B3110', 'pico', 'swan')], ''))
        console._emit(token, 'motion_ready', True)
        console.pump_once()
        snapshot = self.snapshot()
        self.assertEqual(snapshot['session']['status'], '准备 RViz')
        self.assertEqual(snapshot['session']['stage'], '准备 RViz')
        self.assertEqual(snapshot['session']['rviz_pid'], 4242)
        self.assertFalse(snapshot['session']['motion_ready'])
        self.assertEqual(snapshot['session']['error'], '')
        self.assertIn('原始输出', snapshot['log']['chunk'])
        self.assertEqual([event['text'] for event in snapshot['events']], ['准备 RViz'])
        self.assertEqual(snapshot['headset']['devices'][0]['serial'], 'B3110')
        self.assertIn('B3110', snapshot['headset']['note'])
        console._emit(token, 'done', '仿真结束')
        console.pump_once()
        snapshot = self.snapshot()
        self.assertEqual(snapshot['session']['status'], '仿真结束')
        self.assertIsNone(snapshot['session']['rviz_pid'])
        self.assertTrue(snapshot['session']['motion_blocked'])
        self.assertIn('仿真结束', [event['text'] for event in snapshot['events']])
        console._emit(token, 'error', '仿真失败')
        console.pump_once()
        snapshot = self.snapshot()
        self.assertEqual(snapshot['session']['error'], '仿真失败')
        self.assertEqual(snapshot['session']['status'], '仿真失败')
        self.assertIn('仿真失败', snapshot['log']['chunk'])
        FakeSession.gate.set()
        for _ in range(200):
            console.pump_once()
            if console._worker is None:
                break
            time.sleep(0.01)
        snapshot = self.snapshot()
        self.assertFalse(snapshot['session']['active'])
        self.assertIsNone(console._session)
        self.assertEqual(snapshot['session']['prompt'], 'closed')
        self.assertTrue(snapshot['session']['motion_blocked'])

    def test_stale_generation_events_are_dropped(self):
        token = self.start_blocked_session()
        console = self.console
        console._log('基线\n')
        before = self.snapshot()['log']['chunk']
        console._emit(token - 1, 'console', '过期日志\n')
        console._emit(token - 1, 'error', '过期错误')
        console.pump_once()
        snapshot = self.snapshot()
        self.assertEqual(snapshot['log']['chunk'], before)
        self.assertEqual(snapshot['session']['error'], '')
        console._emit(token, 'console', '当前日志\n')
        console.pump_once()
        self.assertIn('当前日志', self.snapshot()['log']['chunk'])


class HeadsetTest(ConsoleTest):
    def ready_owner(self):
        owner = Mock()
        owner.lan_address = '192.168.1.9'
        self.console._headset_owner = owner
        self.console._headset_target = ('pico5', '', 'usb')
        self.console._headset_phase = 'connecting'
        return owner

    def test_ready_lost_and_closed_update_phase_and_owner(self):
        owner = self.ready_owner()
        console = self.console
        console._handle_event(None, 'headset_ready', (owner, 'B3110'))
        headset = self.snapshot()['headset']
        self.assertEqual(headset['phase'], 'ready')
        self.assertTrue(headset['connected'])
        self.assertEqual(headset['serial'], 'B3110')
        self.assertEqual(headset['button_label'], '断开头显')
        self.assertIn('B3110', headset['status'])
        console._handle_event(None, 'headset_lost', (owner, '头显连接丢失'))
        headset = self.snapshot()['headset']
        self.assertEqual(headset['status'], '头显连接丢失')
        self.assertFalse(headset['connected'])
        owner.stop.assert_called_once()
        self.assertIn('头显连接丢失', owner.stop.call_args.args[0])
        console._handle_event(None, 'headset_closed', (owner, '头显已断开'))
        headset = self.snapshot()['headset']
        self.assertIsNone(console._headset_owner)
        self.assertIsNone(console._headset_target)
        self.assertEqual(headset['phase'], '')
        self.assertEqual(headset['status'], '头显已断开')
        self.assertFalse(headset['connected'])
        self.assertEqual(headset['serial'], '')

    def test_events_from_another_owner_are_ignored(self):
        owner = self.ready_owner()
        stranger = Mock()
        self.console._handle_event(None, 'headset_ready', (stranger, 'OTHER'))
        headset = self.snapshot()['headset']
        self.assertEqual(headset['phase'], 'connecting')
        self.assertIs(self.console._headset_owner, owner)

    def test_stop_with_only_a_headset_stops_its_owner(self):
        owner = Mock()
        self.console._headset_owner = owner
        self.console._headset_phase = 'ready'
        self.console.stop('停止头显')
        owner.stop.assert_called_once()
        self.assertEqual(self.console._headset_phase, 'disconnecting')
        self.assertEqual(self.snapshot()['headset']['button_label'], '正在断开')


class OptionsTest(ConsoleTest):
    def test_unknown_option_values_are_rejected(self):
        cases = (
            ({'mode': 'preview'}, '未知运行模式'),
            ({'connection': 'bluetooth'}, '未知连接方式'),
            ({'device': 'steamvr'}, '未知头显型号'),
            ({'robot_mode': 'head_neck'}, '机器人模式'),
            ({'ik_backend': 'unknown'}, '未知 IK 后端'),
            ({'calibration_method': 'automatic'}, '未知标定方式'),
            ({'unknown_option': 1}, '未知选项'),
            ({'parameters': {'not_a_field': 1}}, '未知参数'),
            ([], '选项必须是对象'),
        )
        for payload, message in cases:
            with self.subTest(payload=payload), \
                    self.assertRaisesRegex(ValueError, message):
                self.console.set_options(payload)

    def test_connection_change_clears_the_pinned_serial(self):
        self.console.set_options({'serial': 'B3110'})
        self.assertEqual(self.snapshot()['options']['serial'], 'B3110')
        self.console.set_options({'connection': 'wifi'})
        snapshot = self.snapshot()
        self.assertEqual(snapshot['options']['connection'], 'wifi')
        self.assertEqual(snapshot['options']['serial'], '')
        self.assertEqual(snapshot['options']['serial_display'], '')
        self.console.set_options({'connection': 'wifi'})
        self.assertEqual(self.snapshot()['options']['connection'], 'wifi')


class ParameterActionTest(ConsoleTest):
    def test_save_writes_only_under_the_temporary_root(self):
        self.console.set_options({'parameters': {'position_scale': 2.0}})
        self.assertTrue(self.console.save_parameters())
        path = self.root / 'lite_config/vr_gui.json'
        payload = json.loads(path.read_text(encoding='utf-8'))
        self.assertEqual(payload['format'], 'lite_ros2_vr_gui')
        self.assertAlmostEqual(payload['parameters']['position_scale'], 2.0)
        self.assertEqual(payload['device'], 'pico5')
        self.assertIn('参数已保存', self.snapshot()['log']['chunk'])

    def test_defaults_restore_every_parameter(self):
        self.console.set_options({'parameters': {'position_scale': 2.0}})
        self.console.defaults()
        values = self.snapshot()['parameters']['values']
        self.assertEqual(values, defaults())

    def test_simulation_defaults_leave_hardware_values_alone(self):
        self.console.set_options({'parameters': {
            'simulation_max_joint_speed': 1.0, 'max_joint_speed': 1.5}})
        self.console.fast_simulation()
        values = self.snapshot()['parameters']['values']
        self.assertEqual(values['simulation_max_joint_speed'],
                         defaults()['simulation_max_joint_speed'])
        self.assertEqual(values['max_joint_speed'], '1.5')

    def test_match_hardware_follow_copies_the_simulation_speeds(self):
        self.console.set_options({'parameters': {
            'simulation_max_joint_speed': 1.7,
            'simulation_filter_tau_s': 0.2,
            'simulation_max_translation_speed': 0.8,
            'simulation_max_rotation_speed': 2.5}})
        self.console.match_hardware_follow()
        values = self.snapshot()['parameters']['values']
        pairs = (
            ('simulation_max_joint_speed', 'max_joint_speed'),
            ('simulation_filter_tau_s', 'filter_tau_s'),
            ('simulation_max_translation_speed', 'max_translation_speed'),
            ('simulation_max_rotation_speed', 'max_rotation_speed'),
        )
        for source, target in pairs:
            self.assertAlmostEqual(float(values[target]), float(values[source]))
        self.assertEqual(values['max_joint_speed'], '1.7')
        self.assertEqual(values['max_return_joint_speed'],
                         defaults()['max_return_joint_speed'])


class ProfileTest(ConsoleTest):
    def test_valid_profile_is_loaded(self):
        path = self.root / 'lite_config/vr_gui.json'
        path.parent.mkdir(parents=True)
        save_profile({'device': 'quest3', 'connection': 'wifi', 'serial': 'Q123',
                      'rviz': False, 'ik_backend': 'moveit',
                      'parameters': {'position_scale': 2.5}}, path)
        snapshot = self.snapshot(self.new_console())
        self.assertEqual(snapshot['options']['device'], 'quest3')
        self.assertEqual(snapshot['options']['connection'], 'wifi')
        self.assertEqual(snapshot['options']['serial'], 'Q123')
        self.assertEqual(snapshot['options']['serial_display'], 'Q123')
        self.assertFalse(snapshot['options']['rviz'])
        self.assertEqual(snapshot['options']['ik_backend'], 'moveit')
        self.assertEqual(snapshot['parameters']['values']['position_scale'], '2.5')
        self.assertIn('已读取参数', snapshot['log']['chunk'])
        self.assertIn('已读取本机参数',
                      [event['text'] for event in snapshot['events']])

    def test_corrupt_profile_falls_back_to_defaults(self):
        path = self.root / 'lite_config/vr_gui.json'
        path.parent.mkdir(parents=True)
        path.write_text('{not json', encoding='utf-8')
        console = self.new_console()
        snapshot = self.snapshot(console)
        self.assertIn('参数档未读取', snapshot['log']['chunk'])
        self.assertEqual([event['text'] for event in snapshot['events']],
                         ['参数档读取失败，已使用默认值'])
        self.assertEqual(snapshot['options']['device'], 'pico5')
        self.assertEqual(console._parameters, defaults())


class SnapshotCursorTest(ConsoleTest):
    def test_incremental_and_overflow_cursors(self):
        console = self.console
        console._log('第一段\n')
        console._record_event('事件一')
        first = self.snapshot()
        self.assertEqual(first['log']['chunk'], '第一段\n')
        events_cursor = first['cursor']['events']
        log_cursor = first['cursor']['log']
        self.assertEqual(log_cursor, len('第一段\n'))
        calm = self.snapshot(events_after=events_cursor, log_after=log_cursor)
        self.assertEqual(calm['events'], [])
        self.assertEqual(calm['log']['chunk'], '')
        console._log('第二段\n')
        console._record_event('事件二')
        third = self.snapshot(events_after=events_cursor, log_after=log_cursor)
        self.assertEqual([event['text'] for event in third['events']], ['事件二'])
        self.assertEqual(third['log']['chunk'], '第二段\n')
        self.assertEqual(third['cursor']['events'], events_cursor + 1)
        self.assertEqual(third['cursor']['log'], log_cursor + len('第二段\n'))
        overflow = self.snapshot(events_after=10 ** 6, log_after=10 ** 6)
        self.assertEqual(overflow['events'], [])
        self.assertEqual(overflow['log']['chunk'], '第一段\n第二段\n')
        replay = self.snapshot(events_after=-1, log_after=-1)
        self.assertEqual(len(replay['events']), 2)
        self.assertEqual(replay['log']['chunk'], '第一段\n第二段\n')
        self.assertGreaterEqual(self.snapshot()['cursor']['events'], events_cursor)


class StartValidationTest(ConsoleTest):
    def test_validation_failure_is_recorded_and_raised(self):
        self.console.set_options({'mode': 'hardware', 'hardware_config': ''})
        with self.assertRaisesRegex(ValueError, '真机模式必须选择硬件 YAML'):
            self.console.start()
        session = self.snapshot()['session']
        self.assertFalse(session['active'])
        self.assertIn('启动检查失败', session['status'])
        self.assertIn('真机模式必须选择硬件 YAML', session['error'])
        self.assertTrue(session['motion_blocked'])
        self.assertIsNone(self.console._worker)


class CalibrationTest(ConsoleTest):
    def setUp(self):
        super().setUp()
        calibration_patch = patch('vr_robot_tools.CalibrationSession', FakeSession)
        calibration_patch.start()
        self.addCleanup(calibration_patch.stop)

    def begin_calibration(self, group='all', method=None):
        FakeSession.gate = threading.Event()
        self.console.set_options({'mode': 'hardware'})
        self.assertTrue(self.console.start_calibration(group, method=method))
        self.assertIsNotNone(self.console._worker)
        return self.console._generation

    def emit(self, kind, payload):
        self.console._emit(self.console._generation, kind, payload)
        self.console.pump_once()

    def run_kwargs(self):
        return FakeSession.instances[-1].run_kwargs

    def test_main_action_runs_all_16_axes_and_saves_automatically(self):
        # Legacy group 'all' and the old 'arms' button both mean the full pass.
        for group in ('all', 'arms'):
            with self.subTest(group=group):
                FakeSession.instances = []
                self.begin_calibration(group)
                self.console.stop()
                kwargs = FakeSession.instances[-1].run_kwargs
                self.assertEqual(kwargs, {'joint_group': 'all', 'auto_save': True})
                calibration = self.snapshot()['calibration']
                self.assertEqual(calibration['group'], 'all')
                self.assertEqual(calibration['status'], 'running')
                self.release_workers()

    def test_start_method_selects_full_or_quick_and_persists_it(self):
        self.begin_calibration(method='quick')
        self.assertEqual(FakeSession.instances[-1].run_kwargs,
                         {'joint_group': 'all', 'auto_save': True})
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['method'], 'quick')
        self.assertEqual(calibration['method_key'], 'ii_pose')
        self.assertEqual(calibration['labels']['start'], '开始标定')
        self.assertIn('自然下垂', calibration['labels']['start_label'])
        self.console.stop()
        self.release_workers()
        self.begin_calibration(method='full')
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['method'], 'full')
        self.assertEqual(calibration['method_key'], 'range')
        self.assertIn('全行程', calibration['labels']['start_label'])
        self.console.stop()

    def test_default_method_is_the_reference_full_sweep(self):
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['method'], 'full')
        methods = self.snapshot()['options']
        self.assertEqual(methods['calibration_method'], 'range')

    def test_unknown_method_is_rejected_and_legacy_gripper_group_is_internal(self):
        with self.assertRaisesRegex(ValueError, 'full 或 quick|标定方式'):
            self.console.start_calibration(method='automatic')
        self.begin_calibration('grippers')
        self.assertEqual(FakeSession.instances[-1].run_kwargs,
                         {'joint_group': 'grippers', 'auto_save': True})
        self.console.stop()

    def test_prompt_stages_gate_the_controls(self):
        self.begin_calibration()
        expected = {
            'pose_ready': {'pose_ready'},
            'sampling': {'sampling'},
            'gripper_sampling': {'gripper_sampling'},
            'menu': {'menu'},
            'can_ids': {'can_ids', 'input'},
        }
        for prompt, active in expected.items():
            with self.subTest(prompt=prompt):
                self.emit('calibration_prompt', prompt)
                calibration = self.snapshot()['calibration']
                controls = calibration['controls']
                for name, value in controls.items():
                    if name == 'start':
                        self.assertFalse(value)
                        continue
                    self.assertEqual(value, name in active, name)
                self.assertEqual(calibration['prompt'], prompt)
                self.assertEqual(calibration['prompt_text'],
                                 CALIBRATION_PROMPTS[prompt])
                choices = calibration['prompt_choices']
                self.assertIsInstance(choices, list)
                if prompt in ('pose_ready', 'sampling', 'gripper_sampling'):
                    self.assertEqual(choices[0]['value'], '')
                    self.assertEqual(choices[0]['id'], 'capture')
        self.emit('calibration_prompt', 'can_ids')
        self.assertEqual(self.snapshot()['calibration']['prompt_choices'], [])
        self.assertTrue(self.console.send_calibration('12,13'))
        self.assertEqual(self.console._prompt, 'waiting')
        self.assertEqual(FakeSession.instances[-1].controls[-1], '12,13')
        with self.assertRaisesRegex(ConsoleBusy, '不接受输入'):
            self.console.send_calibration('again')

    def test_progress_result_and_gripper_markers_reach_the_snapshot(self):
        self.begin_calibration(method='quick')
        self.emit('calibration_progress', {
            'stage': 'sample', 'label': '标定采样', 'detail': '16 路就绪',
            'step': 3, 'total': 5})
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['progress']['stage'], 'sample')
        self.assertEqual(calibration['progress']['label'], '标定采样')
        self.assertEqual(calibration['progress']['step'], 3)
        self.assertIsNotNone(calibration['progress']['stage_elapsed_s'])
        self.emit('calibration_grippers', {
            'mode': 'mixed',
            'grippers': [{'name': 'left_gripper', 'source': 'captured'},
                         {'name': 'right_gripper', 'source': 'reused'}]})
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['gripper_mode'], 'mixed')
        self.assertEqual(len(calibration['grippers']), 2)
        axis = [
            {'name': 'left_shoulder_pitch', 'id': 11, 'direction': -1,
             'kind': 'arm', 'state': 'ok', 'detail': 'ID 11 / 方向 -1'},
            {'name': 'left_gripper', 'id': 18, 'direction': -1,
             'kind': 'gripper', 'state': 'failed', 'detail': '方向不一致'},
        ]
        self.emit('calibration_result', {
            'ok': True, 'message': '16 轴标定和序列号已核对。', 'axis': axis,
            'gripper_mode': 'mixed', 'grippers': []})
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['result']['axis'], axis)
        self.assertEqual(calibration['result']['message'], '16 轴标定和序列号已核对。')
        self.assertIn('方向不一致', self.snapshot()['log']['chunk'])
        self.emit('done', '16 轴标定和序列号已核对。标定文件：/tmp/calibration.yaml。')
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['status'], 'succeeded')
        self.assertIn('16 轴标定和序列号已核对', self.snapshot()['session']['status'])
        self.console.stop()

    def test_failed_calibration_status_is_reported(self):
        self.begin_calibration()
        self.emit('error', '机器人标定未通过：left_gripper: 标定 ID/方向与当前电机模型不一致')
        self.emit('done', '本次未确认新标定保存。')
        calibration = self.snapshot()['calibration']
        self.assertEqual(calibration['status'], 'failed')
        self.assertIn('left_gripper', self.snapshot()['session']['status'])
        self.console.stop()

    def test_scan_snapshot_keeps_the_structured_bus_result(self):
        payload = {
            'run': 'scan-20261209-160000-abcd',
            'time': '2999-01-01T00:00:00+0800',
            'hardware_ok': False, 'attempted': True,
            'expected_total': 16, 'confirmed_total': 15,
            'summary': ['can0 已发现 [11 12]；缺失 [13]；多余 [31]'],
            'buses': [
                {'name': 'can0', 'bus': 'can0', 'side': 'left', 'role': '左臂',
                 'serial': 'AAA', 'method': '查询电机型号和 ID',
                 'expected': [11, 12, 13], 'found': [11, 12, 31],
                 'missing': [13], 'extra': [31], 'scan_state': 'complete',
                 'ok': False, 'scan_error': ''},
            ]}
        self.begin_calibration()
        self.console.stop()
        self.console._worker = None
        self.console._session = None
        self.console._task = 'scan'
        self.emit('scan_result', payload)
        scan = self.snapshot()['scan']
        self.assertEqual(scan['run'], payload['run'])
        self.assertEqual(scan['report_state'], 'ready')
        self.assertTrue(scan['attempted'])
        self.assertEqual(scan['confirmed_total'], 15)
        self.assertEqual(scan['buses'][0]['missing'], [13])
        self.assertIn('缺失 [13]', self.snapshot()['log']['chunk'])
        error = dict(payload, buses=[dict(payload['buses'][0], scan_state='error',
                                          scan_error='CAN 发送缓冲区已满')])
        self.emit('scan_result', error)
        self.assertEqual(self.snapshot()['scan']['report_state'], 'incomplete')
        self.assertEqual(self.snapshot()['scan']['buses'][0]['scan_error'],
                         'CAN 发送缓冲区已满')
        # A scan that failed before any bus could be probed is incomplete too.
        self.emit('scan_result', {'run': 'scan-x', 'time': '', 'error': 'CAN 未就绪',
                                  'buses': [], 'summary': []})
        incomplete = self.snapshot()['scan']
        self.assertEqual(incomplete['report_state'], 'incomplete')
        self.assertEqual(incomplete['buses'], [])
        self.assertEqual(incomplete['expected_total'], 16)


if __name__ == '__main__':
    unittest.main()
