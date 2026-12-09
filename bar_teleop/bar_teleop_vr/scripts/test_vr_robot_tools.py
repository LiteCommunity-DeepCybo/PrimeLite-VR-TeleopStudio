"""Exercise embedded robot tools without ROS nodes, CAN, or physical devices."""

import contextlib
from dataclasses import replace
import importlib.machinery
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import call, Mock, patch

from vr_profile import ARM_JOINTS, GRIPPER_JOINTS, SessionOptions
import vr_robot_tools as tools
from vr_session import Session, SetupError


class RobotToolsTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        net = self.root / 'fixture-net'
        net.mkdir()
        for target, value in (('_CAN_LOCK_DIR', self.root), ('_SYS_CLASS_NET', net)):
            patcher = patch('vr_can.' + target, value)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.hardware = self.root / 'hardware.yaml'
        self.hardware.write_text(json.dumps({
            'buses': {'can_interface_left': 'can2', 'can_interface_right': 'can3'},
            'joints': {'arm_joints': list(ARM_JOINTS),
                       'gripper_joints': list(GRIPPER_JOINTS)},
        }))
        self.output = self.root / 'new-calibration.yaml'
        self.options = SessionOptions(
            mode='hardware', hardware_config=str(self.hardware),
            calibration_file=str(self.output))
        self.events = []
        self.monitor = Mock()
        self.monitor.node.get_node_names_and_namespaces.return_value = [
            ('controller_manager', '/')]
        self.controllers = [
            SimpleNamespace(name=name, state=state, claimed_interfaces=[],
                            required_command_interfaces=[])
            for name, state in (
                ('zero_torque_controller', 'active'),
                ('joint_state_broadcaster', 'active'),
                ('hold_controller', 'inactive'),
                ('tracking_controller', 'inactive'))]
        self.components = [SimpleNamespace(state=SimpleNamespace(id=3))]

        def ros_service(service_type, *args, **kwargs):
            if service_type.__name__ == 'ListControllers':
                return SimpleNamespace(controller=self.controllers)
            return SimpleNamespace(component=self.components)

        self.monitor._call.side_effect = ros_service
        self.monitor_factory = Mock(return_value=self.monitor)
        self.session = tools.CalibrationSession(
            emit=lambda kind, text: self.events.append((kind, text)),
            root=self.root, monitor_factory=self.monitor_factory)
        self.prefix = self.root / 'install-vr/lite_bringup'
        script = self.prefix / 'lib/lite_bringup/setup_can_lite.sh'
        script.parent.mkdir(parents=True)
        script.write_text('# fixture; never executed\n')
        self.start_patch('vr_session.tempfile.gettempdir', return_value=str(self.root))
        self.stopped = self.start_patch('vr_session.stop_process')
        self.popen = self.start_patch(
            'vr_robot_tools.subprocess.Popen',
            side_effect=AssertionError('unexpected external process'))
        self.start_patch('vr_robot_tools._RobotToolSession._tools_prefix',
                         return_value=self.prefix)
        self.start_patch('vr_robot_tools.require_free_can')
        self.prepare_can = self.start_patch('vr_robot_tools.prepare_can')
        self.start_patch('vr_robot_tools.os.environ',
                         new={'ROS_DOMAIN_ID': '81', 'CALIBRATE_LAUNCH_PID': '12345'})
        self.launch = Mock(pid=900001)
        self.launch.poll.return_value = None
        self.calibrator = Mock(pid=900002, returncode=0)
        self.calibrator.poll.return_value = 0
        self.reader = Mock()
        self.reader.is_alive.return_value = False
        self.start_patch_object(self.session, '_spawn', side_effect=self.fake_launch)
        self.start_patch_object(self.session, '_spawn_calibrator',
                                side_effect=self.fake_calibrator)
        self.write_output = True
        self.cancel_after_write = False
        self.addCleanup(self.session._cleanup)

    def start_patch(self, name, **kwargs):
        patcher = patch(name, **kwargs)
        result = patcher.start()
        self.addCleanup(patcher.stop)
        return result

    def start_patch_object(self, obj, name, **kwargs):
        patcher = patch.object(obj, name, **kwargs)
        result = patcher.start()
        self.addCleanup(patcher.stop)
        return result

    def fake_launch(self, *args, **kwargs):
        self.session.processes.append(self.launch)
        return self.launch

    def fake_calibrator(self, output, *, method, robot_mode,
                        joint_group='all', auto_save=False,
                        robot_description_topic='/robot_description',
                        hardware_config=None):
        self.session.processes.append(self.calibrator)
        if self.write_output:
            output.write_text('left_joint1:\n  homing_offset: 0.25\n')
        if self.cancel_after_write:
            self.session.stop()
        return self.calibrator, self.reader

    def test_arm_only_calibration_does_not_require_grippers_or_existing_output(self):
        config = json.loads(self.hardware.read_text())
        config['joints'].pop('gripper_joints')
        self.hardware.write_text(json.dumps(config))
        options = SessionOptions(mode='hardware', robot_mode='arms',
                                 hardware_config=str(self.hardware),
                                 calibration_file=str(self.output))
        self.assertTrue(self.session.run(options))
        self.assertTrue(self.output.is_file())
        args = self.session._spawn.call_args.args[1]
        self.assertEqual(args[:4],
                         ['ros2', 'launch', 'lite_bringup', 'lite_bringup.launch.py'])
        # Exercise the actual Jazzy CLI parser: mocked Popen previously hid the
        # malformed empty calibration_file:= argument that prevented startup.
        from ros2launch.api.api import parse_launch_arguments
        parsed = dict(parse_launch_arguments(args[4:]))
        self.assertEqual(parsed['mode'], 'arms')
        self.assertEqual(parsed['raw_calibration'], 'true')
        self.assertEqual(parsed['enable_on_activate'], 'false')
        self.assertEqual(parsed['start_mode_mux'], 'false')
        self.assertEqual(parsed['can_interface_left'], json.loads(self.hardware.read_text())['buses']['can_interface_left'])
        self.assertEqual(parsed['robot_description_topic'], self.session.robot_description_topic)
        self.assertRegex(parsed['robot_description_topic'],
                         r'^/vr_calibration/session_[0-9a-f]{32}/robot_description$')
        self.assertNotIn('calibration_file', parsed)
        self.assertFalse(self.session.hardware_started)
        self.monitor.shutdown_hardware.assert_not_called()
        self.monitor.ensure_idle.assert_called_once()
        self.monitor.ensure_robot_idle.assert_called_once()
        self.assertEqual(self.stopped.call_args_list[:2],
                         [call(self.calibrator), call(self.launch)])

    def test_simulation_cannot_prepare_robot_tools(self):
        self.assertFalse(self.session.run(SessionOptions()))
        self.session._spawn.assert_not_called()
        self.monitor_factory.assert_not_called()

    def test_both_calibration_methods_use_the_selected_robot_inventory(self):
        for method in ('ii_pose', 'range'):
            with self.subTest(method=method):
                self.assertTrue(self.session.run(replace(
                    self.options, calibration_method=method, robot_mode='arms')))
                self.session._spawn_calibrator.assert_called_with(
                    self.output, method=method, robot_mode='arms',
                    joint_group='all', auto_save=True,
                    robot_description_topic=self.session.robot_description_topic,
                    hardware_config=self.hardware)

    def test_each_calibration_uses_a_new_model_topic_shared_by_launch_and_capture(self):
        topics = []
        for _ in range(2):
            self.assertTrue(self.session.run(self.options))
            topic = self.session.robot_description_topic
            topics.append(topic)
            self.assertIn('robot_description_topic:=' + topic,
                          self.session._spawn.call_args.args[1])
            self.assertEqual(
                self.session._spawn_calibrator.call_args.kwargs['robot_description_topic'], topic)
            self.assertIn(('log', '本次标定独立模型话题：' + topic), self.events)
        self.assertNotEqual(topics[0], topics[1])

    def test_quick_arms_uses_automatic_save_and_prepares_can_before_hardware(self):
        order = []
        self.prepare_can.side_effect = lambda *args: order.append('can')

        def launch(*args, **kwargs):
            order.append('hardware')
            return self.fake_launch(*args, **kwargs)

        self.session._spawn.side_effect = launch
        self.assertTrue(self.session.run(self.options, joint_group='arms', auto_save=True))
        self.assertEqual(order, ['can', 'hardware'])
        self.prepare_can.assert_called_once_with(
            self.session, json.loads(self.hardware.read_text()), self.prefix)
        self.session._spawn_calibrator.assert_called_once_with(
            self.output, method='ii_pose', robot_mode='arms_grippers',
            joint_group='arms', auto_save=True,
            robot_description_topic=self.session.robot_description_topic,
            hardware_config=self.hardware)

    def test_gripper_action_selects_range_without_requiring_arm_pose(self):
        self.assertTrue(self.session.run(self.options, joint_group='grippers', auto_save=True))
        self.session._spawn_calibrator.assert_called_once_with(
            self.output, method='range', robot_mode='arms_grippers',
            joint_group='grippers', auto_save=True,
            robot_description_topic=self.session.robot_description_topic,
            hardware_config=self.hardware)

    def scan_payload(self):
        return next(value for kind, value in self.events if kind == 'scan_result')

    def test_scan_compares_each_bus_and_surfaces_discovery_errors(self):
        def output(ids, dropped=0):
            return (f'found : {len(ids)} actuator(s)\n'
                    + ''.join(f'    id={i} (0x{i:02x})  uid=0102\n' for i in ids)
                    + f'bus stats: rx=10 tx=32 rx_dropped=0 tx_failed={dropped}')
        selected = SessionOptions(mode='hardware', robot_mode='arms',
                                  hardware_config=str(self.hardware), calibration_file='')
        for responses, result in (
                ([output(range(11, 18)), output(range(21, 28))], True),
                ([output(range(11, 17)), output(range(21, 29))], False),
                ([output([], dropped=1)], False)):
            self.events.clear()
            session = tools.ScanSession(root=self.root, monitor_factory=self.monitor_factory,
                                        emit=lambda kind, value: self.events.append((kind, value)))
            with patch.object(session, '_command', side_effect=responses) as command:
                self.assertEqual(session.run(selected), result)
            self.assertIn('robstride_discover', command.call_args.args[0])
            payload = self.scan_payload()
            self.assertTrue(payload['attempted'])
            self.assertEqual([record['role'] for record in payload['buses']],
                             ['左臂', '右臂'][:len(payload['buses'])])
            if len(responses) == 2:
                self.assertTrue(all(record['scan_state'] == 'complete'
                                    for record in payload['buses']))
                self.assertIn('缺失', payload['summary'][0])
                self.assertIn('多余', payload['summary'][0])
                self.assertEqual(payload['expected_total'], 14)
                self.assertEqual(payload['confirmed_total'], sum(
                    len(set(record['found']) & set(record['expected']))
                    for record in payload['buses']))
                self.assertEqual(payload['hardware_ok'], result)
            else:
                self.assertTrue(any(kind == 'error' for kind, _ in self.events))
                self.assertEqual(payload['buses'][0]['scan_state'], 'error')
                self.assertIn('扫描', payload['buses'][0]['scan_error'])
                self.assertFalse(payload['hardware_ok'])
                self.assertIn('扫描出错', payload['summary'][0])

    def test_scan_payload_reports_the_usb_can_binding_state(self):
        self.hardware.write_text(json.dumps({
            'buses': {'can_interface_left': 'can2', 'can_interface_right': 'can3',
                      'left_can_serial': 'AAA', 'right_can_serial': 'BBB'},
            'joints': {'arm_joints': list(ARM_JOINTS),
                       'gripper_joints': list(GRIPPER_JOINTS)}}))
        ports = [{'name': 'can2', 'serial': 'AAA'}, {'name': 'can3', 'serial': 'BBB'}]
        self.start_patch('vr_robot_tools.list_can_ports', return_value=ports)
        self.start_patch('vr_can.list_can_ports', return_value=ports)

        def ids_output(start):
            ids = range(start, start + 8)
            return ('found : 8 actuator(s)\n'
                    + ''.join(f'    id={i} (0x{i:02x})  uid=0102\n' for i in ids)
                    + 'bus stats: rx=10 tx=32 rx_dropped=0 tx_failed=0')
        output, output2 = ids_output(11), ids_output(21)
        options = SessionOptions(mode='hardware', calibration_file='',
                                 hardware_config=str(self.hardware))
        session = tools.ScanSession(root=self.root, monitor_factory=self.monitor_factory,
                                    emit=lambda kind, value: self.events.append((kind, value)))
        with patch.object(session, '_command', side_effect=[output, output2]):
            self.assertTrue(session.run(options))
        payload = self.scan_payload()
        self.assertTrue(payload['binding_ready'])
        self.assertEqual(payload['binding_message'], '')
        self.assertEqual([record['serial'] for record in payload['buses']],
                         ['AAA', 'BBB'])

    def test_calibration_run_emits_prepare_and_connect_progress(self):
        self.assertTrue(self.session.run(self.options))
        progress = [value for kind, value in self.events
                    if kind == 'calibration_progress']
        self.assertEqual([item['stage'] for item in progress],
                         ['prepare', 'connect'])
        self.assertEqual([item['step'] for item in progress], [1, 2])
        self.assertEqual(progress[0]['label'], '确认机身')
        self.assertEqual(progress[0]['total'], 5)
        self.assertIn('确认机器人', progress[0]['detail'])

    def test_calibration_markers_become_structured_events(self):
        for line, kind, payload in (
                ('LITE_CALIBRATION_PROGRESS=' + json.dumps(
                    {'stage': 'sample', 'label': '标定采样', 'detail': '16 路就绪',
                     'step': 3, 'total': 5}), 'calibration_progress',
                 {'stage': 'sample', 'label': '标定采样', 'detail': '16 路就绪',
                  'step': 3, 'total': 5}),
                ('LITE_CALIBRATION_GRIPPERS=' + json.dumps(
                    {'mode': 'reuse', 'grippers': []}), 'calibration_grippers',
                 {'mode': 'reuse', 'grippers': []}),
                ('LITE_CALIBRATION_RESULT=' + json.dumps(
                    {'ok': True, 'message': '16 轴标定和序列号已核对。', 'axis': []}),
                 'calibration_result',
                 {'ok': True, 'message': '16 轴标定和序列号已核对。', 'axis': []})):
            self.session._consume_output(line + '\n')
            self.assertIn((kind, payload), self.events)
            self.assertNotIn(line, self.session._output_buffer)
        self.assertEqual(self.session.calibration_progress['stage'], 'sample')
        self.assertEqual(self.session.calibration_grippers['mode'], 'reuse')
        self.assertTrue(self.session.calibration_result['ok'])
        self.assertNotIn('LITE_CALIBRATION_PROGRESS', ''.join(
            text for kind, text in self.events if kind == 'console'))
        # Malformed machine payloads must stay visible instead of being dropped.
        self.session._consume_output('LITE_CALIBRATION_RESULT={not json\n')
        self.assertIn(('console', 'LITE_CALIBRATION_RESULT={not json\n'), self.events)

    def test_can_preparation_failure_never_starts_hardware_or_capture(self):
        self.prepare_can.side_effect = SetupError('CAN 未就绪')
        self.assertFalse(self.session.run(self.options, joint_group='arms', auto_save=True))
        self.session._spawn.assert_not_called()
        self.session._spawn_calibrator.assert_not_called()
        self.assertFalse(self.output.exists())

    def test_invalid_action_cannot_prepare_can_or_start_robot(self):
        for options, kwargs in (
                (self.options, {'joint_group': 'unknown'}),
                (self.options, {'joint_group': 'all', 'auto_save': 'yes'}),
                (replace(self.options, robot_mode='arms'), {'joint_group': 'grippers'})):
            with self.subTest(kwargs=kwargs):
                self.assertFalse(self.session.run(options, **kwargs))
        self.prepare_can.assert_not_called()
        self.session._spawn.assert_not_called()

    def test_unknown_calibration_method_is_rejected_before_hardware_start(self):
        self.assertFalse(self.session.run(replace(self.options, calibration_method='unknown')))
        self.session._spawn.assert_not_called()
        self.monitor_factory.assert_not_called()

    def test_missing_gripper_inventory_rejected_before_any_process(self):
        config = json.loads(self.hardware.read_text())
        config['joints'].pop('gripper_joints')
        self.hardware.write_text(json.dumps(config))
        self.assertFalse(self.session.run(self.options))
        self.session._spawn.assert_not_called()
        self.monitor_factory.assert_not_called()

    def test_output_cannot_overwrite_hardware_yaml(self):
        options = SessionOptions(mode='hardware', hardware_config=str(self.hardware),
                                 calibration_file=str(self.hardware))
        original = self.hardware.read_bytes()
        self.assertFalse(self.session.run(options))
        self.assertEqual(self.hardware.read_bytes(), original)
        self.session._spawn.assert_not_called()

    def test_success_requires_new_output_not_only_zero_exit(self):
        self.output.write_text('existing: true\n')
        self.write_output = False
        self.assertFalse(self.session.run(self.options))
        self.assertNotIn('标定结果已写入', self.events[-1][1])

    def test_failed_exit_does_not_confirm_a_modified_output(self):
        self.calibrator.returncode = 1
        self.assertFalse(self.session.run(self.options))
        self.assertTrue(self.output.exists())
        self.assertTrue(any(kind == 'error' for kind, _ in self.events))

    def test_structured_calibration_failure_reaches_error_and_saved_log(self):
        reason = '机器人模型来源改变：/unexpected；本次采样已停止'

        def capture(*args, **kwargs):
            result = self.fake_calibrator(*args, **kwargs)
            self.session._consume_output(tools.ERROR_PREFIX + json.dumps(reason) + '\n')
            return result

        self.session._spawn_calibrator.side_effect = capture
        self.calibrator.returncode = 1
        self.assertFalse(self.session.run(self.options))
        self.assertIn(('error', reason), self.events)
        self.assertTrue(self.events[-1][1].startswith('本次未确认新标定保存'))
        log = next((self.root / 'log-vr/launcher').glob('calibration-*.log')).read_text()
        self.assertIn('标定失败：' + reason, log)
        self.assertIn('标定保存结果：本次未确认新标定保存', log)

    def test_success_summary_identifies_saved_group_and_is_persisted_before_close(self):
        for group, label in (('arms', '双臂'), ('grippers', '夹爪')):
            with self.subTest(group=group):
                self.assertTrue(self.session.run(self.options, joint_group=group, auto_save=True))
                self.assertTrue(self.events[-1][1].startswith(label + '标定已保存：'))
                self.assertIn('含夹爪真机连接仍要求两组均有效', self.events[-1][1])
                log = next((self.root / 'log-vr/launcher').glob('calibration-*.log')).read_text()
                self.assertIn('标定保存结果：' + label + '标定已保存：', log)
                self.assertIsNone(self.session.logfile)

    def test_prior_error_marker_cannot_leak_into_the_next_run(self):
        self.session.calibration_error = 'previous calibration failed'
        self.calibrator.returncode = 3
        self.assertFalse(self.session.run(self.options))
        self.assertTrue(any('退出码 3' in text for kind, text in self.events if kind == 'error'))
        self.assertNotIn('previous calibration failed', str(self.events))

    def test_stop_cannot_report_save_even_if_file_was_written(self):
        self.cancel_after_write = True
        self.assertFalse(self.session.run(self.options))
        self.assertTrue(self.output.exists())
        self.assertEqual(self.session._prompt, 'closed')

    def test_launch_failure_rolls_back_owned_processes(self):
        self.launch.poll.return_value = 1
        self.calibrator.poll.return_value = None
        self.assertFalse(self.session.run(self.options))
        self.assertEqual(self.stopped.call_args_list, [call(self.launch)])
        self.session._spawn_calibrator.assert_not_called()
        self.monitor.close.assert_called_once()

    def test_calibrator_starts_only_after_zero_torque_and_hardware_active(self):
        self.controllers[0].state = 'inactive'
        self.components[0].state.id = 2

        def complete_startup(timeout):
            self.session._spawn_calibrator.assert_not_called()
            self.controllers[0].state = 'active'
            self.components[0].state.id = 3

        self.monitor.spin.side_effect = complete_startup
        self.assertTrue(self.session.run(self.options))
        self.monitor.spin.assert_called_once()
        self.assertEqual(self.monitor._call.call_count, 4)
        for invocation in self.monitor._call.call_args_list:
            self.assertGreater(invocation.kwargs['timeout'], 0)
            self.assertLessEqual(invocation.kwargs['timeout'], 2.0)
        self.assertTrue(self.monitor.configure.call_args.kwargs['cancelled'].__self__
                        is self.session.cancel)

    def test_readiness_timeout_never_starts_calibrator_and_cleans_launch(self):
        self.controllers[0].state = 'inactive'
        clock = [0.0]
        self.monitor.spin.side_effect = lambda timeout: clock.__setitem__(
            0, clock[0] + max(timeout, 0.001))
        with patch('vr_robot_tools.time.monotonic', side_effect=lambda: clock[0]):
            self.assertFalse(self.session.run(self.options))
        self.session._spawn_calibrator.assert_not_called()
        self.assertEqual(self.stopped.call_args_list, [call(self.launch)])
        self.assertTrue(any('零力矩标定尚未就绪' in text for kind, text in self.events
                            if kind == 'error'))

    def test_slow_spawners_after_fifteen_seconds_still_require_all_readiness_gates(self):
        self.controllers[0].state = 'inactive'
        self.controllers[1].state = 'inactive'
        clock = [0.0]

        def advance(seconds):
            self.session._spawn_calibrator.assert_not_called()
            clock[0] += seconds
            if clock[0] >= 11.:
                self.controllers[0].state = 'active'
            if clock[0] >= 20.:
                self.controllers[1].state = 'active'

        self.monitor.spin.side_effect = advance
        with patch('vr_robot_tools.time.monotonic', side_effect=lambda: clock[0]):
            self.assertTrue(self.session.run(self.options))
        self.assertGreaterEqual(clock[0], 20.)
        self.assertLess(clock[0], 45.)
        self.session._spawn_calibrator.assert_called_once()

    def test_readiness_cancel_never_starts_calibrator_and_cleans_launch(self):
        self.components[0].state.id = 2
        self.monitor.spin.side_effect = lambda timeout: self.session.stop()
        self.assertFalse(self.session.run(self.options))
        self.session._spawn_calibrator.assert_not_called()
        self.assertEqual(self.stopped.call_args_list, [call(self.launch)])
        self.assertEqual(self.session._prompt, 'closed')

    def test_readiness_rejects_duplicate_managers_before_prompting(self):
        self.monitor.node.get_node_names_and_namespaces.return_value = [
            ('controller_manager', '/'), ('controller_manager', '/')]
        self.assertFalse(self.session.run(self.options))
        self.monitor._call.assert_not_called()
        self.session._spawn_calibrator.assert_not_called()

    def test_readiness_waits_for_every_other_command_controller_inactive(self):
        self.controllers.append(SimpleNamespace(
            name='custom_command', state='active', claimed_interfaces=['left_joint1/effort'],
            required_command_interfaces=['left_joint1/effort']))
        reason = self.session._calibration_readiness(self.controllers, self.components)
        self.assertIn('custom_command', reason)
        self.controllers[-1].state = 'inactive'
        self.assertEqual(self.session._calibration_readiness(
            self.controllers, self.components), '')

    def test_cleanup_failure_prevents_success_report(self):
        self.monitor.close.side_effect = RuntimeError('fixture close failure')
        self.assertFalse(self.session.run(self.options))
        self.monitor.close.side_effect = None
        self.assertTrue(any('清理失败' in text for kind, text in self.events if kind == 'error'))

    def test_hardware_exiting_at_capture_completion_cannot_report_saved(self):
        def capture(*args, **kwargs):
            result = self.fake_calibrator(*args, **kwargs)
            self.launch.poll.return_value = 1
            return result

        self.session._spawn_calibrator.side_effect = capture
        self.assertFalse(self.session.run(self.options))
        self.assertTrue(any('标定栈在采集完成前退出' in text
                            for kind, text in self.events if kind == 'error'))

    def test_reference_and_gripper_prompts_accept_only_one_enter(self):
        self.session._calibrator = self.calibrator
        self.calibrator.poll.return_value = None
        for phase in ('pose_ready', 'gripper_sampling'):
            self.session._set_prompt(phase)
            self.assertFalse(self.session.control('1'))
            self.assertTrue(self.session.control(''))
            self.assertFalse(self.session.control(''))
        self.session._set_prompt('menu')
        self.assertTrue(self.session.control('r'))
        self.assertFalse(self.session.control('r'))

    def test_prompts_accept_one_response_only_and_never_queue_for_next_menu(self):
        self.session._calibrator = self.calibrator
        self.calibrator.poll.return_value = None
        self.assertFalse(self.session.control('1'))
        self.session._set_prompt('sampling')
        self.assertFalse(self.session.control('1'))
        self.assertTrue(self.session.control(''))
        self.assertFalse(self.session.control('1'))
        self.session._set_prompt('menu')
        self.assertFalse(self.session.control('1\n2'))
        self.assertTrue(self.session.control('4'))
        self.assertFalse(self.session.control('11'))
        self.session._set_prompt('can_ids')
        self.assertFalse(self.session.control('11; rm -rf /'))
        self.assertTrue(self.session.control('11, 21'))
        self.assertEqual(self.calibrator.stdin.write.call_args_list,
                         [call(b'\n'), call(b'4\n'), call(b'11, 21\n')])
        self.session.stop()
        self.session._set_prompt('menu')
        self.assertFalse(self.session.control('1'))

    def test_split_markers_and_non_newline_prompts_stream_into_gui(self):
        self.session._consume_output('采样状态\nLITE_CALIBR')
        self.session._consume_output('ATION_PROMPT=sampling\n按 Enter 停止：')
        self.assertEqual(self.session._prompt, 'sampling')
        self.assertEqual(''.join(text for kind, text in self.events if kind == 'console'),
                         '采样状态\n按 Enter 停止：')
        self.assertFalse(any(tools.PROMPT_PREFIX in text for kind, text in self.events
                             if kind == 'console'))

    def test_error_marker_survives_every_character_boundary_without_leaking_machine_text(self):
        reason = '描述变更；原始值 "x"\n请重新开始'
        line = tools.ERROR_PREFIX + json.dumps(reason, ensure_ascii=False) + '\n'
        for character in line:
            self.session._consume_output(character)
        self.assertEqual(self.session.calibration_error, reason)
        self.assertFalse(any(kind == 'console' for kind, _ in self.events))
        self.session._consume_output('标定工具已退出\n')
        self.assertIn(('console', '标定工具已退出\n'), self.events)

    def test_malformed_error_marker_cannot_fabricate_a_reason(self):
        for payload in ('{invalid', 'null', '{}', '""'):
            with self.subTest(payload=payload):
                self.session._consume_output(tools.ERROR_PREFIX + payload + '\n')
                self.assertEqual(self.session.calibration_error, '')

    def test_calibrator_uses_piped_unbuffered_inline_ros_and_decodes_partial_utf8(self):
        class SmallReads(io.BytesIO):
            def read(self, size=-1):
                return super().read(1)

        process = Mock(pid=900003)
        process.stdout = SmallReads(
            '中文提示\nLITE_CALIBRATION_PROMPT=menu\n选择：'.encode())
        self.popen.side_effect = None
        self.popen.return_value = process
        _, reader = tools.CalibrationSession._spawn_calibrator(
            self.session, self.output, method='ii_pose', robot_mode='arms',
            joint_group='arms', auto_save=True,
            robot_description_topic='/vr_calibration/session_test/robot_description')
        reader.join(timeout=1)
        self.assertFalse(reader.is_alive())
        args, kwargs = self.popen.call_args
        self.assertEqual(args[0][:4], ['ros2', 'run', 'bar_teleop_vr', 'calibrate_vr'])
        self.assertEqual(args[0][args[0].index('--method') + 1], 'ii_pose')
        self.assertEqual(args[0][args[0].index('--robot-mode') + 1], 'arms')
        self.assertEqual(args[0][args[0].index('--joint-group') + 1], 'arms')
        self.assertEqual(args[0][args[0].index('--robot-description-topic') + 1],
                         '/vr_calibration/session_test/robot_description')
        self.assertIn('--auto-save', args[0])
        self.assertIn('--inline-display', args[0])
        self.assertEqual(kwargs['bufsize'], 0)
        self.assertTrue(kwargs['start_new_session'])
        self.assertIsNotNone(kwargs['stdin'])
        self.assertEqual(kwargs['env']['PYTHONUNBUFFERED'], '1')
        self.assertNotIn('CALIBRATE_LAUNCH_PID', kwargs['env'])
        self.assertEqual(self.session._prompt, 'menu')
        self.assertIn(('console', '：'), self.events)
        self.assertEqual(''.join(text for kind, text in self.events if kind == 'console'),
                         '中文提示\n选择：')

    def can_session(self):
        session = tools.CanSession(root=self.root, monitor_factory=self.monitor_factory,
                                   emit=lambda kind, text: self.events.append((kind, text)))
        self.addCleanup(session._cleanup)
        return session

    def test_can_uses_only_selected_profile_interfaces_and_no_robot_process(self):
        session = self.can_session()
        self.assertTrue(session.run(self.options))
        self.prepare_can.assert_called_once_with(
            session, json.loads(self.hardware.read_text()), self.prefix)
        self.popen.assert_not_called()
        self.monitor.ensure_robot_idle.assert_called_once()

    def test_failed_can_authorization_cleans_lock_and_monitor(self):
        session = self.can_session()
        self.prepare_can.side_effect = SetupError('authorization denied')
        self.assertFalse(session.run(self.options))
        self.assertTrue(session.lock.closed)
        self.monitor.close.assert_called_once()

    def test_robot_tools_share_the_teleop_domain_lock(self):
        owner = Session(root=self.root)
        owner._acquire_lock()
        self.addCleanup(owner._cleanup)
        session = self.can_session()
        with patch.object(session, '_command') as command:
            self.assertFalse(session.run(self.options))
        command.assert_not_called()
        self.monitor_factory.assert_not_called()


class InlineCalibratorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        repository = Path(__file__).resolve().parents[3]
        path = repository / 'dependencies/bar_bringup_lite/scripts/calibrate_robot.py'
        if not path.is_file():
            path = repository / 'bar_bringup_lite/scripts/calibrate_robot.py'
        if not path.is_file():
            try:
                from ament_index_python.packages import get_package_prefix
                path = (Path(get_package_prefix('bar_bringup_lite'))
                        / 'lib/bar_bringup_lite/calibrate_robot')
            except (ImportError, LookupError):
                pass
        if not path.is_file():
            raise unittest.SkipTest(
                'Optional mainline bar_bringup_lite calibration source is unavailable')
        name = 'inline_calibrator_under_test'
        spec = importlib.util.spec_from_file_location(
            name, path, loader=importlib.machinery.SourceFileLoader(name, str(path)))
        cls.module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = cls.module
        spec.loader.exec_module(cls.module)

    def test_inline_mode_is_opt_in_and_never_opens_terminal(self):
        self.assertFalse(self.module._parse_args(['--output', 'out.yaml']).inline_display)
        args = self.module._parse_args(['--output', 'out.yaml', '--inline-display'])
        self.assertTrue(args.inline_display)
        node = SimpleNamespace(_args=args)
        with patch.object(self.module.subprocess, 'Popen') as popen:
            self.assertFalse(self.module.Calibrator._open_display_window(node))
        popen.assert_not_called()

    def test_inline_samples_go_to_stdout_without_touching_live_file(self):
        node = SimpleNamespace(
            _args=SimpleNamespace(inline_display=True), _urdf_parsed=True,
            _joints={'left_joint1': self.module.JointSpec('left_joint1', 11, 1, -1, 1)},
            _samples={'left_joint1': self.module.JointSample()}, _live_file=Mock(),
            _T=lambda zh, en: zh)
        with contextlib.redirect_stdout(io.StringIO()) as output:
            self.module.Calibrator._write_live_file(node)
        self.assertIn('left_joint1', output.getvalue())
        node._live_file.write_text.assert_not_called()

    def test_expert_menu_markers_are_separate_lines_even_with_unterminated_input_prompt(self):
        node = SimpleNamespace(
            _args=SimpleNamespace(inline_display=True), _T=lambda zh, en: zh,
            _joints={'left_joint1': self.module.JointSpec('left_joint1', 11, 1, -1, 1)})
        responses = iter(('4', '11'))

        def input_without_echo(prompt):
            print(prompt, end='')
            return next(responses)

        with patch('builtins.input', side_effect=input_without_echo), \
                contextlib.redirect_stdout(io.StringIO()) as output:
            names = self.module._show_save_menu(node)
        self.assertEqual(names, {'left_joint1'})
        lines = output.getvalue().splitlines()
        self.assertIn('LITE_CALIBRATION_PROMPT=menu', lines)
        self.assertIn('LITE_CALIBRATION_PROMPT=can_ids', lines)


if __name__ == '__main__':
    unittest.main()
