"""Exercise the actual launcher parser and interactive controls without hardware."""

from dataclasses import asdict
import io
import os
from pathlib import Path
import signal
import tempfile
import threading
import unittest
from unittest.mock import call, Mock, patch

import vr_launcher as cli
from vr_profile import save_profile, SessionOptions


class LauncherArgumentsTest(unittest.TestCase):
    def test_no_device_and_serial_only_open_the_web_entry(self):
        with patch.object(cli, 'web_graphical', return_value=0) as web:
            self.assertEqual(cli.main([]), 0)
            self.assertEqual(cli.main(['--serial', 'USB']), 0)
        self.assertEqual(web.call_args_list, [call([]), call([])])

    def test_gui_entry_still_opens_tk(self):
        with patch.object(cli, 'graphical', return_value=0) as gui:
            self.assertEqual(cli.main(['gui']), 0)
        self.assertEqual(gui.call_args_list, [call('')])

    def test_all_models_and_family_aliases_reach_session_options(self):
        with patch.object(cli, 'terminal', return_value=0) as terminal:
            for model in ('pico4u', 'pico5', 'quest3', 'quest3s', 'pico', 'quest'):
                with self.subTest(model=model):
                    self.assertEqual(cli.main([model]), 0)
                    options, = terminal.call_args.args
                    self.assertEqual((options.device, options.mode, options.connection),
                                     (model, 'simulation', 'usb'))

    def test_profile_then_explicit_cli_overrides(self):
        with tempfile.TemporaryDirectory() as tmp:
            profile = Path(tmp) / 'saved.json'
            save_profile(asdict(SessionOptions(device='pico5', serial='ORIGINAL',
                                               parameters={'position_scale': 1.2})), profile)
            args = ['quest3s', '--profile', str(profile), '--mode', 'hardware', '--no-rviz',
                    '--serial', '192.168.1.2:5555', '--connection', 'wifi', '--robot-mode',
                    'arms', '--hardware-config', '/tmp/hw.yaml', '--calibration-file',
                    '/tmp/cal.yaml', '--ik-backend', 'moveit']
            with patch.object(cli, 'terminal', return_value=0) as terminal:
                self.assertEqual(cli.main(['--profile', str(profile)]), 0)
                saved, = terminal.call_args.args
                self.assertEqual((saved.device, saved.serial, saved.mode),
                                 ('pico5', 'ORIGINAL', 'simulation'))
                self.assertEqual(cli.main(args), 0)
                options, = terminal.call_args.args
            self.assertEqual(options, SessionOptions(
                device='quest3s', serial='192.168.1.2:5555', connection='wifi', mode='hardware',
                robot_mode='arms', hardware_config='/tmp/hw.yaml', calibration_file='/tmp/cal.yaml',
                rviz=False, ik_backend='moveit', parameters=saved.parameters))
            self.assertEqual(options.parameters['position_scale'], 1.2)

    def test_bad_explicit_profile_never_falls_back_to_default_session(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(cli, 'terminal') as start:
            profile = Path(tmp) / 'missing.json'
            with patch.object(cli.sys, 'stderr', new_callable=io.StringIO):
                self.assertEqual(cli.main(['--profile', str(profile)]), 2)
                profile.write_text('{}')
                self.assertEqual(cli.main(['--profile', str(profile)]), 2)
        start.assert_not_called()

    def test_check_validates_selected_configuration_without_starting(self):
        with patch('check_env.main', return_value=0) as check, \
                patch.object(cli, 'terminal') as start, \
                patch.object(cli, 'validate_options') as validate:
            self.assertEqual(cli.main(['--check']), 0)
            check.assert_called_with(['--device', 'both', '--headless'])
            self.assertEqual(cli.main(['quest3s', '--check', '--mode', 'hardware']), 0)
            self.assertEqual(validate.call_args.args[0].mode, 'hardware')
            check.assert_called_with(['--device', 'quest', '--headless'])
            start.assert_not_called()

    def test_hardware_subcommand_is_forwarded_unchanged(self):
        args = ['scan', '--robot-mode', 'arms', '--hardware-config', 'lab.yaml']
        with patch('vr_hardware.main', return_value=3) as hardware:
            self.assertEqual(cli.main(['hardware', *args]), 3)
        hardware.assert_called_once_with(args)


class TerminalControlTest(unittest.TestCase):
    def setUp(self):
        self.session = Mock()
        self.stopped = threading.Event()
        self.session.stop.side_effect = lambda _: self.stopped.set()
        self.factory = self.enterContext(patch('vr_session.Session', return_value=self.session))
        self.stdin = self.enterContext(patch.object(cli.sys, 'stdin'))
        self.enterContext(patch.object(cli.sys, 'stdout', new_callable=io.StringIO))
        self.stdin.isatty.return_value = True
        self.ready = threading.Event()

        def run(*args, **kwargs):
            self.ready.set()
            return self.stopped.wait(3)

        self.session.run.side_effect = run

    def run_commands(self, mode, commands):
        lines = iter(commands)

        def read():
            if self.stopped.is_set():
                return ''
            item = next(lines)
            if item == 'ready':
                self.factory.call_args.kwargs['emit']('motion_ready', True)
                item = next(lines)
            return item + '\n'

        self.stdin.readline.side_effect = read

        def select_ready(readers, _writes, _errors, timeout):
            self.assertTrue(self.ready.wait(2))
            return readers, [], []

        with patch.object(cli.select, 'select', side_effect=select_ready):
            options = SessionOptions(device='quest3s', connection='wifi', mode=mode, serial='ADDR')
            self.assertEqual(cli.terminal(options), 0)
        self.session.run.assert_called_once_with('quest3s', serial='ADDR', options=options)
        self.assertEqual(self.session.stop.call_args_list[0], call('操作员在终端输入 stop'))

    def test_hardware_requires_ready_and_exact_start_command(self):
        self.run_commands('hardware', ['START', 'ready', 'start', 'START', 'START', 'pause',
                                       'damp', 'stop'])
        self.assertEqual(self.session.control.call_args_list, [call('start'), call('damp')])

    def test_simulation_only_accepts_simulation_actions(self):
        self.run_commands('simulation', ['damp', 'START', 'pause', 'resume', 'reset', 'stop'])
        self.assertEqual(self.session.control.call_args_list,
                         [call('pause'), call('resume'), call('reset')])

    def test_real_sigint_without_tty_waits_for_session_cleanup(self):
        previous = signal.getsignal(signal.SIGINT)
        self.stdin.isatty.return_value = False

        def run(*_, **__):
            os.kill(os.getpid(), signal.SIGINT)
            return self.stopped.wait(2)

        self.session.run.side_effect = run
        with patch.object(cli.select, 'select') as select_input:
            self.assertEqual(cli.terminal(SessionOptions(mode='hardware')), 0)
        self.session.stop.assert_any_call('收到退出信号 SIGINT')
        self.assertIs(signal.getsignal(signal.SIGINT), previous)
        self.session.control.assert_not_called()
        self.stdin.readline.assert_not_called()
        select_input.assert_not_called()


if __name__ == '__main__':
    unittest.main()
