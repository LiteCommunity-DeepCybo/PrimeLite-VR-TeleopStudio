"""Verify launcher ownership and failure boundaries without any device access."""

import contextlib
import ctypes
import hashlib
import io
import json
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import call, Mock, patch

import vr_session as backend


class DeviceSelectionTest(unittest.TestCase):
    def test_parse_and_select_both_headsets(self):
        devices = backend.parse_devices(
            '* daemon started successfully\nList of devices attached\n'
            'PICO123 device usb:1 model:PICO_4_Ultra transport_id:1\n'
            'QUEST123 device usb:2 model:Quest_3 transport_id:2\n'
            'PHONE123 device model:Pixel_9\n')
        self.assertEqual([device.serial for device in devices],
                         ['PICO123', 'QUEST123', 'PHONE123'])
        self.assertEqual(backend.select_device(devices, 'pico').serial, 'PICO123')
        self.assertEqual(backend.select_device(devices, 'quest').serial, 'QUEST123')
        self.assertEqual(backend.identify_kind('Meta Platforms', 'Eureka'), 'quest')
        self.assertEqual(backend.identify_kind('PICO', 'A9210'), 'pico')
        self.assertEqual(backend.identify_kind('Google', 'Pixel'), '')

    def test_ambiguous_headsets_require_explicit_serial(self):
        devices = [backend.Device('a', 'device', kind='pico'),
                   backend.Device('b', 'device', kind='pico')]
        with self.assertRaises(backend.SetupError):
            backend.select_device(devices, 'pico')
        self.assertEqual(backend.select_device(devices, 'pico', 'b').serial, 'b')

    def test_swan_inventory_is_visible_and_explains_wrong_headset_selection(self):
        session = backend.Session()
        connected = ('List of devices attached\n'
                     'phone device usb:1 model:Pixel\n'
                     'swan-1 device usb:2 product:swan model:B3110 device:swan\n')
        with patch.object(session, '_command', side_effect=['', connected]), \
                patch.object(session, '_adb', side_effect=[backend.CommandFailed('offline'),
                                                           'Pico']) as properties:
            devices = session.list_devices()
        self.assertEqual(devices[0].state, 'unavailable')
        self.assertEqual(devices[1], backend.Device('swan-1', 'device', 'B3110', 'pico', 'swan'))
        self.assertEqual(devices[1].model_key, 'pico5')
        properties.assert_called_with('swan-1', 'shell', 'getprop', 'ro.product.manufacturer')
        self.assertEqual(backend.select_device(devices, 'pico').serial, 'swan-1')
        with self.assertRaisesRegex(backend.SetupError, '请选择|选择 PICO') as error:
            backend.select_device(devices, 'quest')
        self.assertIn('swan-1', str(error.exception))

    def test_unauthorized_offline_and_wrong_kind_are_rejected(self):
        for state in ('unauthorized', 'offline'):
            with self.subTest(state=state), self.assertRaises(backend.SetupError):
                backend.select_device([backend.Device('a', state, kind='pico')], 'pico', 'a')
        with self.assertRaises(backend.SetupError):
            backend.select_device([backend.Device('q', 'device', kind='quest')], 'pico', 'q')
        with self.assertRaises(backend.SetupError):
            backend.select_device([], 'pico')

    def test_model_and_transport_both_match_in_mixed_inventory(self):
        devices = [
            backend.Device('old', 'device', 'A9210', 'pico'),
            backend.Device('new', 'device', 'B3110', 'pico', 'swan'),
            backend.Device('quest-usb', 'device', 'Quest_3', 'quest', 'eureka'),
            backend.Device('quest-s', 'device', 'Quest_3S', 'quest', 'panther'),
            backend.Device('192.168.1.25:5555', 'device', 'Quest_3S', 'quest'),
            backend.Device('adb-SN-KEY._adb-tls-connect._tcp', 'device', 'Quest_3', 'quest'),
            backend.Device('phone', 'device', 'Pixel_7', '', 'panther'),
        ]
        for model, serial in [('pico4u', 'old'), ('pico5', 'new'), ('quest3', 'quest-usb'),
                              ('quest3s', 'quest-s')]:
            self.assertEqual(backend.select_device(devices, model).serial, serial)
        self.assertEqual(backend.select_device(devices, 'quest3s', connection='wifi').serial,
                         '192.168.1.25:5555')
        self.assertTrue(backend.select_device(devices, 'quest3', connection='wifi').serial
                        .endswith('._adb-tls-connect._tcp'))
        for model, serial in [('pico4u', 'new'), ('quest3', 'quest-s'), ('quest3s', 'phone'),
                              ('quest3s', '192.168.1.25:5555')]:
            with self.assertRaises(backend.SetupError):
                backend.select_device(devices, model, serial)

    def test_wireless_endpoint_validation(self):
        self.assertEqual(backend._wifi_endpoint('192.168.1.52'), '192.168.1.52:5555')
        self.assertEqual(backend._wifi_endpoint('[fd00::23]:42001'), '[fd00::23]:42001')
        for invalid in ['-a', '192.168.2.5:0', '192.168.2.5:65536', '192.168.1.999']:
            with self.assertRaises(backend.SetupError):
                backend._wifi_endpoint(invalid)


class SessionTest(unittest.TestCase):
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
        self.events = []
        self.monitor = Mock()
        self.monitor.status.return_value = 'waiting for VR'
        self.monitor.control.return_value = (True, 'completed')
        self.session = backend.Session(
            lambda kind, text: self.events.append((kind, text)), root=self.root,
            monitor_factory=lambda: self.monitor)
        self.child = Mock(pid=987654, returncode=None, stdout=io.StringIO())
        self.child.poll.return_value = None
        self.popen = self.start_patch('subprocess.Popen', return_value=self.child)
        self.start_patch('subprocess.run', side_effect=self._host_command)
        self.start_patch('threading.Thread')
        self.stopped = self.start_patch('stop_process')
        self.start_patch('tempfile.gettempdir', return_value=str(self.root))
        self.start_patch('Path.home', return_value=self.root / 'home')
        environment = patch.dict(backend.os.environ, {'ROS_DOMAIN_ID': '81'})
        environment.start()
        self.addCleanup(environment.stop)
        command = patch.object(self.session, '_command', return_value='')
        self.command = command.start()
        self.addCleanup(command.stop)

    def start_patch(self, name, **kwargs):
        target = patch('vr_session.' + name, **kwargs)
        result = target.start()
        self.addCleanup(target.stop)
        return result

    @staticmethod
    def _host_command(args, **kwargs):
        """Allow only the read-only revision query; forbid every other command.

        The session may name the source tree it is about to run (the packages
        are symlink-installed, so uncommitted edits take effect silently), but
        it must never shell out for anything else while starting up.
        """
        if (isinstance(args, (list, tuple)) and len(args) > 3 and args[0] == 'git'
                and args[1] == '-C' and args[3] in ('rev-parse', 'status')):
            return subprocess.CompletedProcess(args, 1, '', '')
        raise AssertionError('unexpected host command')

    def prepare_existing_service(self, rule):
        self.start_patch('service_processes', return_value=[31415])
        patcher = patch.object(self.session, '_port_ready', return_value=True)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.command.return_value = rule

    def run_simulation(self, device):
        self.monitor.spin.side_effect = lambda timeout: self.session.stop()
        with patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'), \
                patch.object(self.session, '_prepare_pico'):
            return self.session.run(device)

    def test_startup_logs_independent_controls_for_the_operator(self):
        self.assertTrue(self.run_simulation('pico'))
        self.assertIn(('log', backend.HAND_CONTROLS_HINT), self.events)

    def test_first_stop_source_is_on_disk_before_cleanup(self):
        def stop(_):
            self.session.stop('GUI 停止全部')
            self.session.stop('GUI 关闭控制台')
            self.assertTrue(self.session.cancel.is_set())

        cleanup = self.session._cleanup
        reasons = []

        def check_log():
            path, = (self.root / 'log-vr/launcher').glob('*.log')
            reasons.extend(line for line in path.read_text().splitlines() if '会话结束原因' in line)
            cleanup()

        self.monitor.spin.side_effect = stop
        with patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'), \
                patch.object(self.session, '_cleanup', side_effect=check_log):
            self.assertTrue(self.session.run('quest'))
        self.assertEqual(len(reasons), 1)
        self.assertTrue(reasons[0].endswith('会话结束原因：GUI 停止全部'))

    def test_runtime_failure_is_recorded_with_its_original_detail(self):
        with patch.object(self.session, '_device', side_effect=backend.SetupError('拒绝访问设备')):
            self.assertFalse(self.session.run('quest'))
        path, = (self.root / 'log-vr/launcher').glob('*.log')
        self.assertIn('会话结束原因：运行错误：拒绝访问设备', path.read_text())

    def test_structured_ros_diagnostics_are_persisted_without_console_events(self):
        diagnostic = ('[ROS] [vr_teleop-1] [INFO] [100.125] [vr_teleop]: '
                      'VR_DIAGNOSTICS {"sides":{"left":{"limited":3}}}')
        with io.StringIO() as output:
            self.session.logfile = output
            self.session._log(diagnostic)
            self.assertEqual(output.getvalue(), diagnostic + '\n')
            self.assertEqual(self.events, [])
        self.session.logfile = None

    def test_ordinary_logs_and_mentions_of_diagnostics_stay_visible(self):
        lines = (
            '[ROS] [vr_teleop-1] [INFO] [100.125] [vr_teleop]: joint feedback timeout',
            'Read VR_DIAGNOSTICS in the saved log',
            '[ROS] launch note mentions VR_DIAGNOSTICS {}',
            '[PC-Service] VR_DIAGNOSTICS {}',
            '[ROS] [vr_teleop-1] [ERROR] [100.125] [vr_teleop]: VR_DIAGNOSTICS {"sides":{}}',
            '[ROS] [vr_teleop-1] [WARN] [100.125] [vr_teleop]: VR_DIAGNOSTICS {"sides":{}}',
            '[ROS] [vr_teleop-1] [INFO] [100.125] [vr_teleop]: VR_DIAGNOSTICS {broken}',
        )
        with io.StringIO() as output:
            self.session.logfile = output
            for line in lines:
                self.session._log(line)
            self.assertEqual(output.getvalue(), ''.join(line + '\n' for line in lines))
            self.assertEqual(self.events, [('log', line) for line in lines])
        self.session.logfile = None

    def test_rviz_pid_tracks_only_the_ros_launch_child_until_exit(self):
        lines = [
            '[INFO] [robot_state_publisher-2]: process started with pid [999]',
            '[vr_teleop-1] [INFO] [rviz2-4]: process started with pid [999]',
            '[INFO] [rviz2-4]: process started with pid [20]',
            '[INFO] [rviz2-5]: process started with pid [21]',
            '[INFO] [rviz2-4]: process has finished cleanly [pid 20]',
            "[ERROR] [rviz2-5]: process has died [pid 21, exit code -11, cmd '/opt/ros/rviz2'].",
            '\x1b[32m[INFO] [rviz2-6]: process started with pid [22]\x1b[0m',
            '[INFO] [rviz2-6]: process has finished cleanly [pid 22]',
            '[INFO] [rviz2-7]: process started with pid [23]',  # launch exits without notice
        ]
        for label in ('机器人', 'PC-Service', 'ROS'):
            self.child.stdout = io.StringIO('\n'.join(lines))
            self.session._spawn(label, ['fake-launch'])
            backend.threading.Thread.call_args.kwargs['target']()
            pids = [value for kind, value in self.events if kind == 'rviz_pid']
            self.assertEqual(pids, [20, 21, None, 22, None, 23, None] if label == 'ROS' else [])

    def test_apk_selection_checks_digest_and_continues_past_wrong_candidate(self):
        payload = b'fixture pinned APK contents'
        name = 'pinned.apk'
        local = self.root / 'vr_installers' / name
        local.parent.mkdir()
        local.write_bytes(b'wrong artifact')
        downloaded = self.root / 'home/Downloads' / name
        downloaded.parent.mkdir(parents=True)
        downloaded.write_bytes(payload)
        digest = hashlib.sha256(payload).hexdigest()
        with patch.dict(backend.APK_FILES, {'pico': (name, digest)}):
            self.assertEqual(backend.apk_path('pico', self.root), downloaded)
            bundled = self.root / 'dependencies/device_installers' / name
            bundled.parent.mkdir(parents=True)
            bundled.write_bytes(payload)
            self.assertEqual(backend.apk_path('pico', self.root), bundled)
            bundled.write_bytes(b'corrupted bundle')
            downloaded.write_bytes(b'corrupted')
            with self.assertRaises(backend.SetupError):
                backend.apk_path('pico', self.root)

    def test_wrong_apk_is_never_installed(self):
        wrong = self.root / 'vr_installers' / backend.APK_FILES['pico'][0]
        wrong.parent.mkdir()
        wrong.write_bytes(b'wrong APK')
        with self.assertRaises(backend.SetupError):
            self.session._ensure_app('pico', 'PICO123')
        self.assertFalse(any('install' in args.args[0] for args in self.command.call_args_list))

    def test_missing_app_exit_one_allows_verified_install(self):
        apk = self.root / 'verified.apk'
        with patch('vr_session.apk_path', return_value=apk), \
                patch.object(self.session, '_adb', side_effect=[
                    '', 'Success', '', 'Starting: Intent']) as adb:
            self.session._ensure_app('pico', 'PICO123')
        query = adb.call_args_list[0]
        self.assertTrue(query.kwargs.get('allow_failure'))
        self.assertIn(call('PICO123', 'install', '-r', str(apk), timeout=90),
                      adb.call_args_list)

    def test_command_timeout_and_nonzero_exit_are_actionable(self):
        with patch('vr_session.time.monotonic', side_effect=[0, 9]):
            with self.assertRaises(backend.SetupError):
                backend.Session._command(self.session, ['adb', 'devices'])
        self.stopped.assert_called_once_with(self.child)
        self.child.returncode = 1
        self.child.communicate.return_value = ('', None)
        with self.assertRaises(backend.SetupError):
            backend.Session._command(self.session, ['adb'])
        self.assertEqual(backend.Session._command(
            self.session, ['adb'], allow_failure=True), '')
        self.assertGreater(self.child.communicate.call_args.kwargs['timeout'], 0)

    def test_quest_legacy_or_unknown_version_is_updated_without_uninstalling(self):
        apk = self.root / 'verified-head.apk'
        for details in ('versionCode=1 minSdk=21\n  versionName=1.0\n', ''):
            with self.subTest(details=details), \
                    patch('vr_session.apk_path', return_value=apk), \
                    patch.object(self.session, '_adb', side_effect=[
                        'package:/data/app/base.apk', details, 'Success', '']) as adb:
                self.session._ensure_app('quest', 'QUEST123')
            self.assertIn(call('QUEST123', 'install', '-r', str(apk), timeout=90),
                          adb.call_args_list)
            self.assertFalse(any('uninstall' in args.args for args in adb.call_args_list))

    def test_current_quest_head_app_does_not_reinstall_or_start_an_extra_reader(self):
        details = ('  versionCode=2 minSdk=21 targetSdk=26\n'
                   '  versionName=1.1-head-pose\n')
        with patch('vr_session.apk_path') as apk, \
                patch.object(self.session, '_adb', side_effect=[
                    'package:/data/app/base.apk', details, '']) as adb:
            self.session._ensure_app('quest', 'QUEST123')
        apk.assert_not_called()
        self.assertEqual(adb.call_count, 3)
        self.assertEqual(adb.call_args,
                         call('QUEST123', 'shell', 'input', 'keyevent', 'KEYCODE_WAKEUP'))

    def test_quest_update_failure_does_not_uninstall_or_continue_startup(self):
        with patch('vr_session.apk_path', return_value=self.root / 'verified.apk'), \
                patch.object(self.session, '_adb', side_effect=[
                    'package:/data/app/base.apk', 'versionCode=1\nversionName=1.0',
                    'Failure [INSTALL_FAILED_UPDATE_INCOMPATIBLE]']) as adb:
            with self.assertRaisesRegex(backend.SetupError, 'INSTALL_FAILED_UPDATE_INCOMPATIBLE'):
                self.session._ensure_app('quest', 'QUEST123')
        self.assertEqual(adb.call_count, 3)
        self.assertFalse(any('uninstall' in args.args for args in adb.call_args_list))

    def test_stop_cancels_pending_command_and_reaps_its_child(self):
        def pending(**kwargs):
            self.session.stop()
            raise subprocess.TimeoutExpired('adb', kwargs['timeout'])

        self.child.communicate.side_effect = pending
        with self.assertRaises(backend.Cancelled):
            backend.Session._command(self.session, ['adb', 'devices'])
        self.stopped.assert_called_once_with(self.child)

    def test_external_service_and_existing_reverse_are_preserved(self):
        self.prepare_existing_service('UsbFfs tcp:63901 tcp:63901')
        self.session._prepare_pico('PICO123')
        self.session.reverse_thread.start.assert_called_once()
        self.session._cleanup()
        self.popen.assert_not_called()
        self.stopped.assert_not_called()
        self.assertFalse(self.session.reverse_serial)
        self.assertFalse(any('--remove' in args.args[0]
                             for args in self.command.call_args_list))

    def test_headset_only_opens_pico_and_removes_its_own_reverse_once(self):
        self.prepare_existing_service('')
        rule = 'UsbFfs tcp:63901 tcp:63901'
        with patch.object(self.session, '_device', return_value='PICO123'), \
                patch.object(self.session, '_adb', side_effect=[
                    '', '', rule, 'package:/base.apk', '', 'Starting: Intent', rule, '']) as adb:
            self.assertEqual(self.session.connect_headset('pico'), 'PICO123')
            self.assertIn(call('PICO123', 'shell', 'am', 'start', '-n',
                               backend.PICO_PACKAGE + '/com.unity3d.player.UnityPlayerActivity'),
                          adb.call_args_list)
            self.session.disconnect_headset()
            self.session.disconnect_headset()
        self.assertEqual(adb.call_args_list.count(
            call('PICO123', 'reverse', '--remove', 'tcp:63901', timeout=3, cleanup=True)), 1)
        self.popen.assert_not_called()
        self.stopped.assert_not_called()
        self.assertIsNone(self.session.monitor)

    def test_headset_only_quest_opens_verified_main_activity_without_logcat(self):
        details = 'versionCode=2 minSdk=21\nversionName=1.1-head-pose'
        with patch.object(self.session, '_device', return_value='QUEST123'), \
                patch.object(self.session, '_adb', side_effect=[
                    'package:/base.apk', details, '', 'Starting: Intent']) as adb:
            self.assertEqual(self.session.connect_headset('quest'), 'QUEST123')
            self.session.disconnect_headset()
        self.assertEqual(adb.call_args, call(
            'QUEST123', 'shell', 'am', 'start', '-n',
            'com.rail.oculus.teleop/com.rail.oculus.teleop.MainActivity',
            '-a', 'android.intent.action.MAIN', '-c', 'android.intent.category.LAUNCHER'))
        self.popen.assert_not_called()
        self.assertIsNone(self.session.monitor)

    def test_cancelled_connection_releases_partial_resources_once(self):
        def preparing(_serial):
            self.session.processes.append(self.child)
            self.session.stop()
            self.session._check_cancel()

        with patch.object(self.session, '_prepare_pico', side_effect=preparing), \
                self.assertRaises(backend.Cancelled):
            self.session.connect_headset('pico', connection='wifi')
        self.session.disconnect_headset()
        self.stopped.assert_called_once_with(self.child)
        self.assertTrue(self.session.pico_lock.closed)

    def test_second_managed_pico_owner_cannot_borrow_then_lose_the_connection(self):
        other = backend.Session(root=self.root)
        with patch.object(self.session, 'list_devices', return_value=[]), \
                patch.object(self.session, '_prepare_pico') as service, \
                patch.object(other, '_prepare_pico') as other_service:
            self.assertEqual(self.session.connect_headset('pico', connection='wifi'), '')
            try:
                with self.assertRaisesRegex(backend.SetupError, '其他窗口'):
                    other.connect_headset('pico', connection='wifi')
            finally:
                self.session.disconnect_headset()
        service.assert_called_once_with('')
        other_service.assert_not_called()
        self.command.assert_not_called()
        self.popen.assert_not_called()

    def test_full_session_reuses_headset_and_detects_loss_of_owned_pc_service(self):
        owner = backend.Session(root=self.root)
        self.addCleanup(owner.disconnect_headset)
        service = Mock()
        service.poll.return_value = None
        with patch.object(owner, '_device', return_value='PICO123'), \
                patch.object(owner, '_prepare_pico',
                             side_effect=lambda _: owner.processes.append(service)), \
                patch.object(owner, '_ensure_app'):
            owner.connect_headset('pico')
        self.monitor.spin.side_effect = lambda _: setattr(service.poll, 'return_value', 1)
        with patch.object(self.session, '_device', return_value='PICO123') as inventory, \
                patch.object(self.session, '_port_ready', return_value=True), \
                patch.object(self.session, '_prepare_pico') as prepare, \
                patch.object(self.session, '_ensure_app') as app:
            self.assertFalse(self.session.run('pico', headset=owner))
        inventory.assert_called_once_with('pico', 'PICO123')
        prepare.assert_not_called()
        app.assert_not_called()
        self.assertTrue(any('PC-Service 已退出' in text for event, text in self.events
                            if event == 'error'))
        path, = (self.root / 'log-vr/launcher').glob('*.log')
        self.assertIn('会话结束原因：头显连接丢失：头显连接启动的 PC-Service 已退出', path.read_text())
        self.stopped.assert_called_once_with(self.child)
        self.assertFalse(owner.cancel.is_set())

    def test_connection_mismatch_rejected_before_ros_launch(self):
        owner = backend.Session(root=self.root)
        with patch.object(owner, '_prepare_headset', return_value='PICO123'):
            owner.connect_headset('pico')
        self.addCleanup(owner.disconnect_headset)
        for kind, serial, connection in [('pico', 'OTHER', 'usb'), ('pico', '', 'wifi'),
                                         ('quest', '', 'usb')]:
            with self.subTest(kind=kind, serial=serial, connection=connection), \
                    self.assertRaisesRegex(backend.SetupError, '不一致'):
                self.session._reuse_headset(owner, kind, serial, connection)
        self.popen.assert_not_called()
        self.command.assert_not_called()

    def test_usb_reenumeration_restores_only_selected_headset_reverse(self):
        self.prepare_existing_service('UsbFfs tcp:63901 tcp:63901')
        self.session._prepare_pico('PICO123')  # Initially borrows the external rule.
        offline = backend.CommandFailed('device offline')
        correct = 'UsbFfs tcp:63901 tcp:63901'
        with patch.object(self.session, '_adb', side_effect=[
                offline, offline, '', '', correct, correct, correct, '']) as adb, \
                patch.object(self.session.cancel, 'wait', side_effect=[False] * 4 + [True]):
            self.session._watch_pico_reverse('PICO123')
            self.assertEqual(self.session.reverse_serial, 'PICO123')
            self.session._cleanup()
        self.assertEqual(adb.call_args_list.count(
            call('PICO123', 'reverse', '--no-rebind', 'tcp:63901', 'tcp:63901')), 1)
        self.assertIn(call('PICO123', 'reverse', '--remove', 'tcp:63901',
                           timeout=3, cleanup=True), adb.call_args_list)
        self.assertTrue(all(c.args[:2] == ('PICO123', 'reverse') for c in adb.call_args_list))
        self.assertEqual(sum('device offline' in text for _, text in self.events), 1)
        self.assertEqual(sum('隧道已恢复' in text for _, text in self.events), 1)

    def test_reverse_changed_by_another_process_is_not_replaced_or_removed(self):
        self.session.reverse_serial = 'PICO123'
        with patch.object(self.session, '_adb', return_value='UsbFfs tcp:63901 tcp:12345') as adb, \
                patch.object(self.session.cancel, 'wait', side_effect=[False, True]):
            self.session._watch_pico_reverse('PICO123')
            self.session._cleanup()
        adb.assert_called_once_with('PICO123', 'reverse', '--list')

    def test_rejected_no_rebind_never_takes_ownership(self):
        with patch.object(self.session, '_adb', side_effect=[
                '', backend.CommandFailed('already bound')]) as adb:
            with self.assertRaises(backend.CommandFailed):
                self.session._ensure_pico_reverse('PICO123')
            self.session._cleanup()
        self.assertFalse(self.session.reverse_serial)
        self.assertEqual(adb.call_count, 2)

    def test_conflicting_external_reverse_is_not_overwritten(self):
        self.prepare_existing_service('UsbFfs tcp:63901 tcp:12345')
        with self.assertRaises(backend.SetupError):
            self.session._prepare_pico('PICO123')
        self.session._cleanup()
        self.assertFalse(self.session.reverse_serial)
        self.assertFalse(any('tcp:63901' in args.args[0]
                             for args in self.command.call_args_list))

    def test_reverse_creation_timeout_still_rolls_back_owned_rule(self):
        self.prepare_existing_service('')
        with patch.object(self.session, '_adb', side_effect=[
                '', backend.SetupError('ADB timed out'),
                'UsbFfs tcp:63901 tcp:63901', '']) as adb:
            with self.assertRaises(backend.SetupError):
                self.session._prepare_pico('PICO123')
            self.session._cleanup()
        self.assertIn(call('PICO123', 'reverse', '--remove', 'tcp:63901',
                           timeout=3, cleanup=True), adb.call_args_list)
        self.stopped.assert_not_called()

    def test_new_service_is_owned_and_started_without_background_wrapper(self):
        self.start_patch('service_processes', return_value=[])
        with patch.object(self.session, '_port_ready', side_effect=[False, True]), \
                patch('vr_session.Path.is_file', return_value=True), \
                patch.object(self.session, '_adb', side_effect=[
                    '', '', 'UsbFfs tcp:63901 tcp:63901']):
            self.session._prepare_pico('PICO123')
        args = self.popen.call_args.args[0]
        self.assertEqual(Path(args[0]).name, 'RoboticsServiceProcess')
        self.assertTrue(self.popen.call_args.kwargs['start_new_session'])
        self.session._cleanup()
        self.stopped.assert_called_once_with(self.child)

    def test_unauthorized_device_prevents_install_service_and_ros_startup(self):
        self.command.side_effect = [
            '', '', 'List of devices attached\nPICO123 unauthorized model:PICO_4_Ultra\n']
        with patch.object(self.session, '_ensure_app') as app, \
                patch.object(self.session, '_prepare_pico') as service:
            self.assertFalse(self.session.run('pico'))
        app.assert_not_called()
        service.assert_not_called()
        self.popen.assert_not_called()
        self.monitor.close.assert_called_once()

    def test_both_devices_launch_only_simulation_and_cleanup_owned_ros(self):
        for device in ('pico', 'quest'):
            with self.subTest(device=device):
                self.session.cancel.clear()
                self.session.processes.clear()
                self.popen.reset_mock()
                self.stopped.reset_mock()
                self.assertTrue(self.run_simulation(device))
                args = self.popen.call_args.args[0]
                self.assertEqual(args[:4], [
                    'ros2', 'launch', 'bar_teleop_' + device, device + '_sim.launch.py'])
                if device == 'quest':
                    self.assertIn('quest_serial:=SELECTED', args)
                self.assertNotIn('mode:=hardware', args)
                self.stopped.assert_called_once_with(self.child)

    def test_existing_ros_publisher_refuses_start_before_adb(self):
        self.monitor.ensure_idle.side_effect = backend.SetupError('already publishing')
        with patch.object(self.session, '_device') as device:
            self.assertFalse(self.session.run('quest'))
        device.assert_not_called()
        self.popen.assert_not_called()
        self.assertTrue(self.session.lock.closed)

    def test_failure_after_pico_setup_rolls_back_only_owned_resources(self):
        def prepared(serial):
            self.session.processes.append(self.child)
            self.session.reverse_serial = serial

        self.command.return_value = 'UsbFfs tcp:63901 tcp:63901'
        with patch.object(self.session, '_device', return_value='PICO123'), \
                patch.object(self.session, '_prepare_pico', side_effect=prepared), \
                patch.object(self.session, '_ensure_app',
                             side_effect=backend.SetupError('application failed')):
            self.assertFalse(self.session.run('pico'))
        self.stopped.assert_called_once_with(self.child)
        self.assertIn(call(['adb', '-s', 'PICO123', 'reverse', '--remove', 'tcp:63901'],
                           timeout=3, cleanup=True), self.command.call_args_list)
        self.monitor.close.assert_called_once()
        self.assertTrue(self.session.lock.closed)

    def test_cleanup_continues_when_monitor_close_fails(self):
        self.session.monitor = self.monitor
        self.session.lock = io.StringIO()
        logfile = io.StringIO()
        self.session.logfile = logfile
        self.monitor.close.side_effect = RuntimeError('monitor failed to close')
        with contextlib.suppress(RuntimeError):
            self.session._cleanup()
        self.assertTrue(self.session.lock.closed)
        self.assertTrue(logfile.closed)

    def test_live_session_lock_rejects_duplicate_and_releases_for_retry(self):
        second = backend.Session(root=self.root)
        self.addCleanup(lambda: second.lock.close() if second.lock else None)
        self.session._acquire_lock()
        self.addCleanup(self.session.lock.close)
        with self.assertRaises(backend.SetupError):
            second._acquire_lock()
        self.assertIsNone(second.lock)
        self.session.lock.close()
        second._acquire_lock()
        self.assertFalse(second.lock.closed)

    def test_control_queue_ignores_unknown_actions(self):
        self.session.control('pause')
        self.session.control('hardware')
        self.assertTrue(self.run_simulation('quest'))
        self.monitor.control.assert_called_once_with('pause')

    def test_native_pico_wifi_still_launches_ros_without_adb(self):
        from vr_profile import SessionOptions

        self.monitor.spin.side_effect = lambda timeout: self.session.stop()
        with patch.object(self.session, 'list_devices', side_effect=backend.SetupError('missing adb')), \
                patch.object(self.session, '_device') as device, \
                patch.object(self.session, '_ensure_app') as app, \
                patch.object(self.session, '_prepare_pico') as pico:
            self.assertTrue(self.session.run('pico', options=SessionOptions(connection='wifi')))
        device.assert_not_called()
        app.assert_not_called()
        pico.assert_called_once_with('')
        self.assertEqual(self.popen.call_args.args[0][3], 'pico_sim.launch.py')

    def test_pico_wifi_auto_uses_matching_authorized_endpoint_and_preserves_it(self):
        endpoint = '192.168.1.52:5555'
        network = backend.Device(endpoint, 'device', 'B3110', 'pico')
        usb = backend.Device('PICOUSB', 'device', 'B3110', 'pico')
        other = backend.Device('192.168.1.84:5555', 'device', 'A9210', 'pico')
        offline = backend.Device('192.168.1.13:5555', 'offline', 'B3110', 'pico')
        with patch.object(self.session, 'list_devices', return_value=[usb, other, network, offline]), \
                patch.object(self.session, '_prepare_pico') as prepare, \
                patch.object(self.session, '_ensure_app') as app:
            self.assertEqual(self.session.connect_headset('pico5', connection='wifi'), endpoint)
            self.session.disconnect_headset()
        prepare.assert_called_once_with(endpoint)
        app.assert_called_once_with('pico', endpoint)
        self.assertFalse(any('disconnect' in row.args[0] or 'tcpip' in row.args[0]
                             for row in self.command.call_args_list))

    def test_pico_wifi_multiple_matched_endpoints_require_pin(self):
        devices = [backend.Device(f'192.168.1.{n}:5555', 'device', 'B3110', 'pico') for n in (4, 5)]
        with patch.object(self.session, 'list_devices', return_value=devices), \
                patch.object(self.session, '_prepare_pico') as prepare, \
                self.assertRaisesRegex(backend.SetupError, '无法唯一'):
            self.session.connect_headset('pico5', connection='wifi')
        prepare.assert_not_called()

    def test_pico_wifi_connects_explicit_ip_and_tears_down_only_its_transport(self):
        endpoint = '192.168.1.52:5555'
        network = backend.Device(endpoint, 'device', 'B3110', 'pico')
        with patch.object(self.session, 'list_devices', side_effect=[[], [network]]), \
                patch.object(self.session, '_prepare_pico') as prepare, \
                patch.object(self.session, '_ensure_app') as app:
            self.command.side_effect = ['connected to ' + endpoint, '']
            self.assertEqual(self.session.connect_headset('pico5', '192.168.1.52', 'wifi'), endpoint)
            self.session.disconnect_headset()
        prepare.assert_called_once_with(endpoint)
        app.assert_called_once_with('pico', endpoint)
        self.assertEqual(self.command.call_args_list, [
            call(['adb', 'connect', endpoint], timeout=5, allow_failure=True),
            call(['adb', 'disconnect', endpoint], timeout=5, cleanup=True)])

    def test_pico_wifi_rejects_wrong_model_before_reverse_or_app(self):
        endpoint = '192.168.1.52:42359'
        wrong = backend.Device(endpoint, 'device', 'A9210', 'pico')
        self.command.side_effect = ['connected to ' + endpoint, '']
        with patch.object(self.session, 'list_devices', side_effect=[[], [wrong]]), \
                patch.object(self.session, '_prepare_pico') as prepare, \
                patch.object(self.session, '_ensure_app') as app, \
                self.assertRaisesRegex(backend.SetupError, '与所选'):
            self.session.connect_headset('pico5', endpoint, 'wifi')
        app.assert_not_called()
        prepare.assert_not_called()
        self.assertEqual(self.command.call_args.args[0], ['adb', 'disconnect', endpoint])

    def test_pico_wifi_with_usb_only_uses_lan_without_tcpip(self):
        usb = backend.Device('PICOUSB', 'device', 'B3110', 'pico')
        with patch.object(self.session, 'list_devices', return_value=[usb]), \
                patch.object(self.session, '_prepare_pico') as prepare, \
                patch.object(self.session, '_ensure_app') as app:
            self.assertEqual(self.session.connect_headset('pico5', connection='wifi'), '')
            self.session.disconnect_headset()
        prepare.assert_called_once_with('')
        app.assert_not_called()
        self.command.assert_not_called()

    def test_wireless_pico_installs_reverse_starts_app_and_reuses_prepared_headset(self):
        endpoint = '192.168.1.52:5555'
        device = backend.Device(endpoint, 'device', 'B3110', 'pico')
        self.prepare_existing_service('')
        rule = 'tcpip tcp:63901 tcp:63901'
        with patch.object(self.session, 'list_devices', return_value=[device]), \
                patch.object(self.session, '_adb', side_effect=[
                    '', '', rule, 'package:/base.apk', '', 'Starting: Intent', rule, '']) as adb:
            self.assertEqual(self.session.connect_headset('pico5', connection='wifi'), endpoint)
            self.assertEqual(self.session._reuse_headset(self.session, 'pico5', '', 'wifi'), endpoint)
            self.session.reverse_thread.start.assert_called_once()
            self.session.disconnect_headset()
        self.assertIn(call(endpoint, 'reverse', '--no-rebind', 'tcp:63901', 'tcp:63901'), adb.call_args_list)
        self.assertTrue(any(row.args[:4] == (endpoint, 'shell', 'am', 'start') for row in adb.call_args_list))
        self.assertIn(call(endpoint, 'reverse', '--remove', 'tcp:63901', timeout=3, cleanup=True),
                      adb.call_args_list)
        self.assertFalse(any('disconnect' in row.args[0] for row in self.command.call_args_list))

    def test_pico_wifi_connect_failure_never_switches_a_usb_device_to_tcpip(self):
        usb = backend.Device('PICOUSB', 'device', 'B3110', 'pico')
        self.command.side_effect = ['cannot connect', '']
        with patch.object(self.session, 'list_devices', return_value=[usb]), \
                patch.object(self.session, '_adb') as adb, \
                self.assertRaisesRegex(backend.SetupError, '无线 ADB'):
            self.session.connect_headset('pico5', '192.168.1.52', 'wifi')
        adb.assert_not_called()
        self.assertFalse(any('tcpip' in row.args[0] for row in self.command.call_args_list))

    def test_lan_hint_lists_local_ethernet_and_wlan_addresses(self):
        self.command.return_value = json.dumps([
            {'ifname': name, 'addr_info': [{'family': 'inet', 'scope': 'global', 'local': ip}]}
            for name, ip in [('wlan0', '192.168.1.19'), ('eth0', '10.0.0.5'),
                             ('docker0', '172.17.0.1')]])
        self.assertEqual(self.session._lan_ipv4(), '192.168.1.19（wlan0）、10.0.0.5（eth0）')

    def test_prepared_wireless_quest_reaches_ros_as_selected_adb_serial(self):
        from vr_profile import SessionOptions
        endpoint = '192.168.1.52:5555'
        usb = backend.Device('QUEST123', 'device', 'Quest_3S', 'quest')
        network = backend.Device(endpoint, 'device', 'Quest_3S', 'quest')
        self.monitor.spin.side_effect = lambda _: self.session.stop()
        with patch.object(self.session, 'list_devices', return_value=[usb, network]), \
                patch.object(self.session, '_ensure_app') as app:
            self.assertTrue(self.session.run('quest3s', options=SessionOptions(connection='wifi')))
        app.assert_called_once_with('quest', endpoint)
        args = self.popen.call_args.args[0]
        self.assertEqual(args[:4], ['ros2', 'launch', 'bar_teleop_quest', 'quest_sim.launch.py'])
        self.assertIn('quest_serial:=' + endpoint, args)
        self.assertFalse(any('disconnect' in row.args[0] for row in self.command.call_args_list))

    def test_quest_wifi_bootstraps_only_matching_usb_and_cleans_own_endpoint(self):
        endpoint = '192.168.1.52:5555'
        usb = backend.Device('QUEST3S', 'device', 'Quest_3S', 'quest')
        other = backend.Device('QUEST3', 'device', 'Quest_3', 'quest')
        network = backend.Device(endpoint, 'device', 'Quest_3S', 'quest')
        self.command.side_effect = ['unable to connect: refused', 'connected to ' + endpoint, '']
        outputs = ['wlan0 inet 192.168.1.52/24', 'restarting', 'QUEST3S']
        with patch.object(self.session, 'list_devices', side_effect=[[usb, other], [network]]), \
                patch.object(self.session, '_adb', side_effect=outputs) as adb, \
                patch.object(self.session, '_ensure_app') as app, \
                patch.object(self.session, '_launch_headset_app') as launch:
            self.assertEqual(self.session.connect_headset('quest3s', connection='wifi'), endpoint)
            self.session.disconnect_headset()
            self.session.disconnect_headset()
        self.assertIn(call('QUEST3S', 'tcpip', '5555'), adb.call_args_list)
        app.assert_called_once_with('quest', endpoint)
        launch.assert_called_once_with('quest', endpoint)
        self.assertEqual(self.command.call_args_list, [
            call(['adb', 'connect', endpoint], timeout=5, allow_failure=True),
            call(['adb', 'connect', endpoint], timeout=5, allow_failure=True),
            call(['adb', 'disconnect', endpoint], timeout=5, cleanup=True)])

    def test_wrong_wireless_model_is_disconnected_before_app_or_ros(self):
        endpoint = '192.168.1.53:5555'
        wrong = backend.Device(endpoint, 'device', 'Quest_3', 'quest')
        self.command.side_effect = ['connected to ' + endpoint, '']
        with patch.object(self.session, 'list_devices', side_effect=[[], [wrong]]), \
                patch.object(self.session, '_ensure_app') as app, \
                self.assertRaisesRegex(backend.SetupError, '与所选'):
            self.session.connect_headset('quest3s', '192.168.1.53', 'wifi')
        app.assert_not_called()
        self.assertEqual(self.command.call_args.args[0], ['adb', 'disconnect', endpoint])
        self.popen.assert_not_called()

    def test_gui_parameters_are_written_to_the_actual_launch_yaml(self):
        from vr_profile import SessionOptions
        import yaml

        self.monitor.spin.side_effect = lambda timeout: self.session.stop()
        with patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'):
            self.assertTrue(self.session.run('quest', options=SessionOptions(
                robot_mode='arms', rviz=False, parameters={
                    'position_scale': 1.2, 'return_duration_s': 9,
                    'return_side_abduct_deg': 45})))
        args = self.popen.call_args.args[0]
        path = next(arg.split(':=', 1)[1] for arg in args if arg.startswith('config_file:='))
        config = yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
        self.assertEqual(config['position_scale'], 1.2)
        self.assertEqual(config['return_duration_s'], 9.0)
        self.assertEqual(config['return_side_abduct_deg'], 45.0)
        self.assertFalse(config['enabled'])
        self.assertIn('robot_mode:=arms', args)
        self.assertIn('rviz:=false', args)
        self.monitor.shutdown_hardware.assert_not_called()

    def hardware_options(self):
        from vr_profile import ARM_JOINTS, SessionOptions
        import yaml

        hardware = self.root / 'robot.yaml'
        hardware.write_text(yaml.safe_dump({
            'buses': {'can_interface_left': 'can0', 'can_interface_right': 'can1'},
            'joints': {'arm_joints': list(reversed(ARM_JOINTS))},
        }))
        calibration = self.root / 'calibration.yaml'
        directions = (-1, -1, 1, -1, 1, -1, -1, 1, -1, 1, -1, 1, 1, -1)
        calibration.write_text(yaml.safe_dump({
            name: {'id': (11 if index < 7 else 21) + index % 7,
                   'direction': directions[index], 'homing_offset': 0.1}
            for index, name in enumerate(ARM_JOINTS)}))
        return SessionOptions(mode='hardware', robot_mode='arms',
                              hardware_config=str(hardware), calibration_file=str(calibration))

    def test_hardware_is_explicit_owns_stack_and_never_auto_arms(self):
        from vr_profile import ARM_JOINTS

        self.monitor.spin.side_effect = lambda timeout: self.session.stop()

        def start_robot(options, *, vr_start_config=None):
            self.session.hardware_started = True

        with patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'), \
                patch.object(self.session, '_start_robot', side_effect=start_robot) as robot:
            self.assertTrue(self.session.run('quest', options=self.hardware_options()))
        robot.assert_called_once()
        self.monitor.ensure_robot_idle.assert_called_once()
        self.monitor.control.assert_not_called()
        configure = self.monitor.configure.call_args.kwargs
        self.assertEqual(configure['mode'], 'hardware')
        self.assertEqual(configure['joints'], list(reversed(ARM_JOINTS)))
        self.assertEqual(configure['robot_description_topic'],
                         self.session.hardware_description_topic)
        self.assertRegex(configure['robot_description_topic'],
                         r'^/vr_hardware/session_[0-9a-f]{32}/robot_description$')
        self.assertTrue(configure['cancelled']())
        args = self.popen.call_args.args[0]
        self.assertEqual(args[3], 'quest.launch.py')
        self.assertIn('mode:=hardware', args)
        self.monitor.shutdown_hardware.assert_called_once()

    def test_hardware_model_topic_is_unique_and_shared_with_the_owned_stack(self):
        from ament_index_python.packages import get_package_prefix

        first_topic = self.session.hardware_description_topic
        other = backend.Session(root=self.root)
        self.assertNotEqual(other.hardware_description_topic, first_topic)
        options = self.hardware_options()
        prefix = self.root / 'install-vr/lite_bringup'
        reason = '运动已锁止：运行期间机器人模型改变；SHA256 first -> second'
        self.monitor.status.return_value = reason
        self.monitor.spin.side_effect = lambda timeout: self.session.stop()
        with patch('ament_index_python.packages.get_package_prefix', side_effect=lambda name: (
                str(self.root / 'install-vr' / name) if name in ('bar_bringup_lite', 'lite_driver', 'lite_bringup', 'lite_bridge') else get_package_prefix(name))), \
                patch('vr_can.prepare_can'), \
                patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'), \
                patch.object(self.session, '_prepare_pico'):
            self.assertTrue(self.session.run('pico', options=options))
        real_launch = next(c.args[0] for c in self.popen.call_args_list
                           if 'lite_bringup.launch.py' in c.args[0])
        topic = self.monitor.configure.call_args.kwargs['robot_description_topic']
        self.assertEqual(topic, first_topic)
        self.assertIn('robot_description_topic:=' + topic, real_launch)
        vr_launch = next(c.args[0] for c in self.popen.call_args_list
                         if 'pico.launch.py' in c.args[0])
        vr_config = next(arg.removeprefix('config_file:=') for arg in vr_launch
                         if arg.startswith('config_file:='))
        self.assertTrue(Path(vr_config).is_file())
        self.assertIn('controller:=modes', real_launch)
        self.assertIn('source_names:=teleop', real_launch)
        self.monitor.control.assert_not_called()
        log_path, = (self.root / 'log-vr/launcher').glob('*.log')
        saved_log = log_path.read_text()
        self.assertIn('本次真机独立模型话题：' + topic, saved_log)
        self.assertIn('会话状态：' + reason, saved_log)

    def test_simulation_does_not_use_the_hardware_model_topic(self):
        self.assertTrue(self.run_simulation('quest'))
        self.assertNotIn('robot_description_topic', self.monitor.configure.call_args.kwargs)
        self.assertFalse(any('lite_bringup.launch.py' in c.args[0] for c in self.popen.call_args_list))

    def test_existing_robot_stack_rejects_start_before_any_device_operation(self):
        self.monitor.ensure_robot_idle.side_effect = RuntimeError('robot exists')
        with patch.object(self.session, '_device') as device:
            self.assertFalse(self.session.run('quest', options=self.hardware_options()))
        device.assert_not_called()
        self.popen.assert_not_called()
        self.monitor.shutdown_hardware.assert_not_called()

    def test_can_renumber_during_headset_setup_cannot_launch_with_old_monitor_sources(self):
        import yaml
        from ament_index_python.packages import get_package_prefix
        import vr_can
        options = self.hardware_options()
        path = Path(options.hardware_config)
        config = yaml.safe_load(path.read_text())
        config['buses'].update(left_can_serial='AA', right_can_serial='BB')
        path.write_text(yaml.safe_dump(config))
        ports = [{'name': 'can7', 'serial': 'AA'}, {'name': 'can8', 'serial': 'BB'}]

        def prepare(*_):
            ports[0]['name'] = 'can9'
            return 'SERIAL'

        with patch('vr_can.list_can_ports', side_effect=lambda: ports), \
                patch('ament_index_python.packages.get_package_prefix',
                      side_effect=lambda name: (str(self.root / 'install-vr' / name)
                                                if name in ('lite_bringup', 'lite_driver', 'lite_bridge')
                                                else get_package_prefix(name))), \
                patch.object(self.session, '_prepare_headset', side_effect=prepare), \
                patch.object(self.session, '_spawn') as spawn:
            self.assertFalse(self.session.run('quest', options=options))
            self.assertEqual(self.monitor.configure.call_args.kwargs['driver_sources'],
                             ('lite_driver/can7', 'lite_driver/can8'))
            spawn.assert_not_called()
            self.assertIsNone(self.session.can_reservation)
            # Failed setup releases both physical identities for a new owner.
            lease = vr_can.CanReservation(config)
            self.assertEqual(lease.config['buses']['can_interface_left'], 'can9')
            lease.close()

    def test_start_robot_prepares_can_before_launch_and_checks_it_in_launch(self):
        import yaml

        options = self.hardware_options()
        prefix = self.root / 'install-vr/lite_bringup'
        events = []

        def record_can(*args):
            events.append('can')

        with patch('ament_index_python.packages.get_package_prefix',
                   side_effect=lambda name: str(prefix.parent / name)), \
                patch('vr_can.prepare_can', side_effect=record_can) as can, \
                patch.object(
                    self.session, '_spawn',
                    side_effect=lambda *args, **kwargs: events.append('launch')) as launch:
            self.session._start_robot(options)
        self.assertEqual(events, ['can', 'launch'])
        can.assert_called_once_with(
            self.session, yaml.safe_load(Path(options.hardware_config).read_text()), prefix)
        self.assertIn('use_fake_hardware:=false', launch.call_args.args[1])
        self.assertIn('lite_bringup.launch.py', launch.call_args.args[1])
        self.assertTrue(self.session.hardware_started)
        self.session.hardware_started = False  # Only a mocked launch was created.

    def test_can_preparation_failure_prevents_real_robot_launch(self):
        options = self.hardware_options()
        prefix = self.root / 'install-vr/lite_bringup'
        with patch('ament_index_python.packages.get_package_prefix',
                   side_effect=lambda name: str(prefix.parent / name)), \
                patch('vr_can.prepare_can', side_effect=backend.SetupError('CAN not ready')), \
                patch.object(self.session, '_spawn') as launch:
            with self.assertRaisesRegex(backend.SetupError, 'CAN not ready'):
                self.session._start_robot(options)
        launch.assert_not_called()
        self.assertFalse(self.session.hardware_started)

    def test_hardware_damp_happens_before_owned_processes_stop_even_on_error(self):
        events = []
        self.session.hardware_started = True
        self.session.monitor = self.monitor
        self.session.processes.append(self.child)

        def failed_damp():
            events.append('damp')
            raise RuntimeError('DAMP not confirmed')

        self.monitor.shutdown_hardware.side_effect = failed_damp
        self.stopped.side_effect = lambda _: events.append('stop process')
        with self.assertRaisesRegex(backend.SetupError, 'DAMP not confirmed'):
            self.session._cleanup()
        self.assertEqual(events, ['damp', 'stop process'])
        self.monitor.close.assert_called_once()

    def test_damp_interrupts_inflight_motion_and_discards_queued_rearming(self):
        self.session.control('remote')
        self.assertEqual(self.session._next_action(), ('remote', None))
        self.session.control('load')
        self.session.control('remote')
        self.session.control('damp')
        self.assertTrue(self.session._control_cancelled())
        self.session.control('remote')  # Rejected while the stop is pending.
        action, generation = self.session._next_action()
        self.assertEqual(action, 'damp')
        self.assertTrue(self.session.actions.empty())
        self.session._finish_action(action, generation)
        self.assertFalse(self.session._control_cancelled())
        self.session.control('load')  # A new, explicit operator action is required.
        self.assertEqual(self.session._next_action(), ('load', None))

    def test_second_damp_cannot_be_erased_by_first_damp_completion(self):
        self.session.control('damp')
        action, generation = self.session._next_action()
        self.session.control('damp')
        self.session._finish_action(action, generation)
        self.assertTrue(self.session._control_cancelled())
        self.session._finish_action(*self.session._next_action())
        self.session.stop()
        self.assertTrue(self.session._control_cancelled())

    def test_start_is_deduplicated_while_queued_and_while_running(self):
        self.session.control('start')
        self.session.control('start')
        action = self.session._next_action()
        self.assertEqual(action, ('start', None))
        self.session.control('start')
        self.assertTrue(self.session.actions.empty())
        self.session._finish_action(*action)
        self.assertTrue(self.session.actions.empty())
        self.session.control('start')
        self.assertEqual(self.session._next_action(), ('start', None))

    def test_damp_cancels_queued_start_and_recovery_needs_new_click(self):
        self.session.control('start')
        self.session.control('damp')
        self.session.control('start')
        self.assertFalse(self.session.start_pending)
        self.assertTrue(self.session.actions.empty())
        self.session._finish_action(*self.session._next_action())
        self.assertTrue(self.session.actions.empty())
        self.session.control('start')
        self.assertEqual(self.session._next_action(), ('start', None))

    def test_start_progress_is_visible_and_logged_once_per_change(self):
        with io.StringIO() as output:
            self.session.logfile = output
            for _ in range(2):
                self.session._start_progress('请戴好头显，拿起手柄')
            self.assertEqual(output.getvalue(), '请戴好头显，拿起手柄\n')
            self.assertEqual(self.events, [('status', '请戴好头显，拿起手柄'),
                                           ('log', '请戴好头显，拿起手柄')])
        self.session.logfile = None

    def test_start_percent_updates_gui_each_change_but_logs_only_ten_percent_milestones(self):
        with io.StringIO() as output:
            self.session.logfile = output
            for percent in range(101):
                message = f'正在缓慢接入遥操：{percent}%'
                self.session._start_progress(message)
                self.session._start_progress(message)
            statuses = [text for kind, text in self.events if kind == 'status']
            logs = [text for kind, text in self.events if kind == 'log']
            self.assertEqual(statuses, [f'正在缓慢接入遥操：{percent}%' for percent in range(101)])
            self.assertEqual(logs, [f'正在缓慢接入遥操：{percent}%' for percent in range(0, 101, 10)])
            self.assertEqual(output.getvalue().splitlines(), logs)
        self.session.logfile = None

    def test_start_progress_skipped_milestones_and_nonpercentage_messages_stay_visible(self):
        messages = [
            '正在缓慢接入遥操：3%', '正在缓慢接入遥操：4%', '正在缓慢接入遥操：9%',
            '正在缓慢接入遥操：12%', '正在缓慢接入遥操：19%', '正在缓慢接入遥操：25%',
            '等待设备恢复', '正在缓慢接入遥操：26%', '正在缓慢接入遥操：100%', '遥操已开启',
        ]
        for message in messages:
            self.session._start_progress(message)
        self.assertEqual([text for kind, text in self.events if kind == 'status'], messages)
        self.assertEqual([text for kind, text in self.events if kind == 'log'],
                         [message for i, message in enumerate(messages) if i not in (1, 2, 4)])

    def test_failed_explicit_start_is_not_retried_and_reason_stays_visible(self):
        options = self.hardware_options()
        self.session.control('start')
        self.session.control('start')
        spins = []

        def spin(timeout):
            spins.append(timeout)
            self.monitor.status.return_value = f'当前检查状态 {len(spins)}'
            if len(spins) >= 2:
                self.session.stop()

        self.monitor.spin.side_effect = spin
        self.monitor.control.side_effect = RuntimeError('等待手柄超过 30 秒，请再次点击 START')
        with patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'), \
                patch.object(self.session, '_start_robot'):
            self.assertTrue(self.session.run('quest', options=options))
        self.monitor.control.assert_called_once_with('start')
        self.assertFalse(self.session.start_pending)
        self.assertTrue(self.session.actions.empty())
        self.assertTrue(callable(self.monitor.configure.call_args.kwargs['progress']))
        statuses = [text for kind, text in self.events if kind == 'status']
        self.assertIn('START 未完成：等待手柄超过 30 秒，请再次点击 START\n当前检查状态 2', statuses)
        logs = [text for kind, text in self.events if kind == 'log']
        self.assertEqual(sum('等待手柄超过 30 秒' in text for text in logs), 1)
        self.assertFalse(any(text.startswith('会话状态：START 未完成：') for text in logs))

    def test_start_failure_is_logged_once_while_readings_update_and_new_fault_stays_visible(self):
        self.session.control('start')
        reason = '启动检查未完成；机器人仍保持阻尼；请再次点击 START'
        self.monitor.control.side_effect = RuntimeError(reason)
        states = [
            '等待 START｜左肘偏差 -0.0°',
            '等待 START｜左肘偏差 +0.0°',
            '等待 START｜左肘偏差 -0.1°',
            '运动已锁止：运行期间机器人模型改变',
        ]
        spins = []

        def spin(timeout):
            self.monitor.status.return_value = states[len(spins)]
            spins.append(timeout)
            if len(spins) == len(states):
                self.session.stop()

        self.monitor.spin.side_effect = spin
        with patch.object(self.session, '_device', return_value='SELECTED'), \
                patch.object(self.session, '_ensure_app'), \
                patch.object(self.session, '_start_robot'):
            self.assertTrue(self.session.run('quest', options=self.hardware_options()))
        self.monitor.control.assert_called_once_with('start')
        logs = [text for kind, text in self.events if kind == 'log']
        self.assertEqual(sum(reason in text for text in logs), 1)
        self.assertEqual([text for text in logs if text.startswith('会话状态：')],
                         ['会话状态：' + states[0], '会话状态：' + states[-1]])
        statuses = [text for kind, text in self.events if kind == 'status']
        self.assertIn('START 未完成：启动检查未完成\n' + states[2], statuses)
        self.assertIn('START 未完成：启动检查未完成\n' + states[-1], statuses)
        log_path, = (self.root / 'log-vr/launcher').glob('*.log')
        saved = log_path.read_text()
        self.assertEqual(saved.count(reason), 1)
        self.assertIn(states[-1], saved)

    def test_explicit_new_start_or_damp_clears_previous_failed_start_display(self):
        for next_action in ('start', 'damp'):
            with self.subTest(action=next_action):
                events = []
                session = backend.Session(
                    lambda kind, text: events.append((kind, text)), root=self.root,
                    monitor_factory=lambda: self.monitor)
                session.control('start')
                spins = []

                def spin(timeout):
                    spins.append(timeout)
                    self.monitor.status.return_value = f'当前检查状态 {len(spins)}'
                    if len(spins) == 2:
                        session.control(next_action)
                    elif len(spins) == 3:
                        session.stop()

                self.monitor.spin.side_effect = spin
                self.monitor.control.reset_mock()
                self.monitor.control.side_effect = [RuntimeError('本次 START 失败'), (True, '已完成')]
                with patch.object(session, '_command', return_value=''), \
                        patch.object(session, '_device', return_value='SELECTED'), \
                        patch.object(session, '_ensure_app'), \
                        patch.object(session, '_start_robot'):
                    self.assertTrue(session.run('quest', options=self.hardware_options()))
                self.assertEqual(self.monitor.control.call_args_list,
                                 [call('start'), call(next_action)])
                statuses = [text for kind, text in events if kind == 'status']
                self.assertEqual(statuses[-1], '当前检查状态 3')


class ProcessGroupTest(unittest.TestCase):
    def test_parent_exit_does_not_skip_surviving_descendants(self):
        process = Mock(pid=987654)
        process.poll.return_value = 0
        with patch('vr_session.os.killpg', side_effect=[None, None, ProcessLookupError]) as kill, \
                patch('vr_session.time.sleep'):
            backend.stop_process(process)
        self.assertEqual(kill.call_args_list, [
            call(process.pid, signal.SIGINT), call(process.pid, 0), call(process.pid, 0)])
        process.wait.assert_called_once_with(timeout=2)

    def spawn_ready(self, script):
        process = subprocess.Popen(
            [sys.executable, '-u', '-c', script], text=True, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, start_new_session=True)
        self.addCleanup(self.cleanup_process, process)
        with selectors.DefaultSelector() as selector:
            selector.register(process.stdout, selectors.EVENT_READ)
            self.assertTrue(selector.select(timeout=2), 'Python child did not become ready')
        return process, process.stdout.readline().strip()

    @staticmethod
    def cleanup_process(process):
        with contextlib.suppress(ProcessLookupError):
            os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=2)
        process.stdout.close()

    @staticmethod
    def stop_fast(process):
        # Exercise the actual signals/waits, scaling only the six-second budget.
        clock = time.monotonic
        with patch('vr_session.time.monotonic', side_effect=lambda: clock() * 30):
            backend.stop_process(process)

    def test_real_child_ignoring_int_and_term_is_killed(self):
        process, ready = self.spawn_ready(
            'import signal,time\n'
            'signal.signal(signal.SIGINT,signal.SIG_IGN)\n'
            'signal.signal(signal.SIGTERM,signal.SIG_IGN)\n'
            'print("ready",flush=True)\n'
            'time.sleep(10)\n')
        self.assertEqual(ready, 'ready')
        real_killpg = os.killpg
        with patch('vr_session.os.killpg', wraps=real_killpg) as kill:
            self.stop_fast(process)
        self.assertEqual(process.returncode, -signal.SIGKILL)
        sent = [args.args[1] for args in kill.call_args_list if args.args[1]]
        self.assertEqual(sent, [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])

    @unittest.skipUnless(sys.platform == 'linux', 'Linux process groups and subreaper required')
    def test_real_descendant_is_stopped_after_parent_exits(self):
        # Adopt/reap this test's orphan, avoiding reliance on container PID 1.
        libc = ctypes.CDLL(None, use_errno=True)
        previous = ctypes.c_int()
        if libc.prctl(37, ctypes.byref(previous), 0, 0, 0) != 0:
            self.skipTest('cannot query child subreaper state')
        self.assertEqual(libc.prctl(36, 1, 0, 0, 0), 0)
        self.addCleanup(libc.prctl, 36, previous.value, 0, 0, 0)
        process, line = self.spawn_ready(
            'import os,time\n'
            'if os.fork(): os._exit(0)\n'
            'print(os.getpid(),flush=True)\n'
            'time.sleep(10)\n')
        child_pid = int(line)
        process.wait(timeout=2)
        waited = 0
        try:
            self.stop_fast(process)
            waited, _ = os.waitpid(child_pid, os.WNOHANG)
            self.assertEqual(waited, child_pid, 'surviving descendant was not terminated')
        finally:
            if not waited:
                with contextlib.suppress(ProcessLookupError):
                    os.kill(child_pid, signal.SIGKILL)
                os.waitpid(child_pid, 0)
        with self.assertRaises(ProcessLookupError):
            os.killpg(process.pid, 0)


if __name__ == '__main__':
    unittest.main()
