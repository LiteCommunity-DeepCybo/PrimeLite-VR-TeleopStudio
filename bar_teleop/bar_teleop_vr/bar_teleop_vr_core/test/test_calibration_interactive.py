"""Exercise the stdin phase protocol with virtual time and synthetic feedback."""

import json
import math
import os
from pathlib import Path
import threading
from types import SimpleNamespace

from bar_teleop_ik.model import ARM_JOINTS, JOINTS
from bar_teleop_vr import calibration as module
import pytest
import yaml


def test_prompt_aborts_source_fault_without_waiting_for_operator_input(monkeypatch):
    read_fd, write_fd = os.pipe()
    checks = []
    try:
        with os.fdopen(read_fd) as stream:
            monkeypatch.setattr(module.sys, 'stdin', stream)

            def check():
                checks.append(True)
                if len(checks) == 2:
                    raise ValueError('robot_description changed')

            with pytest.raises(ValueError, match='robot_description changed'):
                module._prompt('gripper_sampling', '采集夹爪', check=check)
            assert len(checks) == 2
    finally:
        os.close(write_fd)


@pytest.mark.parametrize('closed', [False, True])
def test_guarded_prompt_preserves_enter_and_distinguishes_closed_input(monkeypatch, closed):
    read_fd, write_fd = os.pipe()
    if not closed:
        os.write(write_fd, b'\n')
    os.close(write_fd)
    with os.fdopen(read_fd) as stream:
        monkeypatch.setattr(module.sys, 'stdin', stream)
        if closed:
            with pytest.raises(EOFError, match='未保存'):
                module._prompt('pose_ready', '确认姿态', check=lambda: None)
        else:
            assert module._prompt('pose_ready', '确认姿态', check=lambda: None) == ''


def specs(grippers=False):
    return {name: module.JointSpec(
        name, (11 if name.startswith('left_') else 21)
        + (JOINTS.index(name) % 7 if not name.endswith('gripper') else 7),
        -1, -2. if not name.endswith('gripper') else 0.,
        2. if not name.endswith('gripper') else .047, name.endswith('gripper'))
        for name in (JOINTS if grippers else ARM_JOINTS)}


def gripper_entries(capture):
    """Valid legacy-sign endpoints for every gripper in the capture."""
    result = {}
    for name, spec in capture.collector.specs.items():
        if not spec.is_gripper:
            continue
        closed = 1.3
        result[name] = {
            'id': spec.can_id, 'direction': spec.direction, 'homing_offset': 0.,
            'interface_type': 'gripper_opening', 'closed_position': closed,
            'open_position': closed - math.radians(module.GRIPPER_OPEN_SPAN_DEG)}
    return result


class VirtualCapture:
    def __init__(self, monkeypatch, method, output, grippers=False):
        self.now, self.sequence = 10., 0
        self.collector = module.CalibrationCollector(specs(grippers), method)
        self.collector.last_fresh = self.now
        self.adapter = SimpleNamespace(
            collector=self.collector, lock=threading.RLock(), fatal='')
        self.args = SimpleNamespace(method=method, output=str(output),
                                    joint_group='all', auto_save=True)
        self.steady = {name: (2. if not spec.is_gripper else .2)
                       for name, spec in self.collector.specs.items()}
        self.positions = dict(self.steady)
        monkeypatch.setattr(module, 'time', SimpleNamespace(
            monotonic=lambda: self.now, sleep=self.advance, time_ns=lambda: 10000))

    def ingest(self, positions):
        self.sequence += 1
        stamp = SimpleNamespace(sec=1, nanosec=self.sequence)
        message = SimpleNamespace(
            header=SimpleNamespace(stamp=stamp), joint_names=list(self.collector.specs),
            interface_values=[SimpleNamespace(
                interface_names=list(module.HardwareFeedback.FIELDS),
                values=[float(positions[name]), 0., 0., 0., self.sequence])
                for name in self.collector.specs])
        assert self.collector.ingest(message, now=self.now)

    def advance(self, seconds):
        self.now += seconds
        self.ingest(self.positions)

    def sweep(self, complete=True, gripper=.2):
        self.now += .02
        self.ingest({name: spec.lower + 3. if not spec.is_gripper else gripper
                     for name, spec in self.collector.specs.items()})
        self.now += .02
        self.ingest({name: (spec.upper if complete else 0.) + 3.
                     if not spec.is_gripper else gripper
                     for name, spec in self.collector.specs.items()})


def capture_file(output):
    return yaml.safe_load(Path(output).read_text())


def bind_hardware(monkeypatch, capture, tmp_path):
    """Give the capture a bound hardware YAML and a matching live inventory."""
    hardware = tmp_path / 'hardware.yaml'
    hardware.write_text(yaml.safe_dump({'buses': {
        'can_interface_left': 'can0', 'can_interface_right': 'can1',
        'left_can_serial': 'AAA', 'right_can_serial': 'BBB'}}))
    capture.args.hardware_config = str(hardware)
    monkeypatch.setattr(module, 'can_port_inventory',
                        lambda root=None: {'can0': 'AAA', 'can1': 'BBB'})
    return hardware


def markers(capsys):
    """Return (progress, result) payloads from the machine-readable lines."""
    progress, result = [], []
    for line in capsys.readouterr().out.splitlines():
        if line.startswith(module.PROGRESS_PREFIX):
            progress.append(json.loads(line[len(module.PROGRESS_PREFIX):]))
        elif line.startswith(module.RESULT_PREFIX):
            result.append(json.loads(line[len(module.RESULT_PREFIX):]))
    return progress, result


def test_range_all_finishes_and_saves_all_16_axes_without_a_menu(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'range', output, grippers=True)
    bind_hardware(monkeypatch, capture, tmp_path)
    phases = []

    def prompt(phase, _text, **_kwargs):
        phases.append(phase)
        if phase == 'sampling':
            capture.sweep()
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['sampling']
    data = capture_file(output)
    assert set(data) == set(JOINTS)
    for name in ARM_JOINTS:
        assert data[name]['homing_offset'] == pytest.approx(-3.)
    assert data['left_gripper']['closed_position'] == pytest.approx(.2)
    assert data['left_gripper']['open_position'] == pytest.approx(
        .2 - math.radians(module.GRIPPER_OPEN_SPAN_DEG))
    progress, result = markers(capsys)
    assert [item['stage'] for item in progress] == ['sample', 'save', 'done']
    assert [item['label'] for item in progress] == ['标定采样', '校验并保存', '本机标定完成']
    assert [item['step'] for item in progress] == [3, 4, 5]
    assert result and result[-1]['ok'] is True
    assert result[-1]['message'].startswith('16 轴标定和序列号已核对')
    assert [row['name'] for row in result[-1]['axis']] == list(JOINTS)
    assert all(row['state'] == 'ok' for row in result[-1]['axis'])
    assert result[-1]['gripper_mode'] is None


def test_quick_all_reuses_valid_grippers_and_finishes_in_one_confirmation(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    bind_hardware(monkeypatch, capture, tmp_path)
    previous = gripper_entries(capture)
    module.save_calibration(output, previous, {})
    phases = []
    monkeypatch.setattr(
        module, '_prompt', lambda phase, _text, **_kwargs: phases.append(phase) or '')
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['pose_ready']
    data = capture_file(output)
    assert set(data) == set(JOINTS)
    assert all(data[name] == entry for name, entry in previous.items())
    assert data['left_shoulder_pitch']['homing_offset'] == pytest.approx(-2.)
    progress, result = markers(capsys)
    assert result[-1]['ok'] is True
    assert result[-1]['gripper_mode'] == 'reuse'
    assert {item['source'] for item in result[-1]['grippers']} == {'reused'}
    assert result[-1]['message'].startswith('16 轴标定和序列号已核对')


def test_quick_all_samples_only_the_gripper_closed_end_then_infers_open(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    bind_hardware(monkeypatch, capture, tmp_path)
    phases = []
    monkeypatch.setattr(
        module, '_prompt', lambda phase, _text, **_kwargs: phases.append(phase) or '')
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['pose_ready', 'gripper_sampling']
    data = capture_file(output)
    assert data['left_shoulder_pitch']['homing_offset'] == pytest.approx(-2.)
    assert data['left_gripper']['closed_position'] == pytest.approx(.2)
    assert data['left_gripper']['open_position'] == pytest.approx(
        .2 - math.radians(module.GRIPPER_OPEN_SPAN_DEG))
    assert module.load_existing(output)  # Strictly valid for the next startup.
    _progress, result = markers(capsys)
    assert result[-1]['gripper_mode'] == 'capture'
    assert {item['source'] for item in result[-1]['grippers']} == {'captured'}


def test_quick_mixed_grippers_report_reuse_and_capture(monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    previous = gripper_entries(capture)
    # A 321-degree legacy span with the wrong direction must be resampled.
    previous['left_gripper']['direction'] = 1
    wire = {name: entry for name, entry in previous.items()
            if name == 'right_gripper'}
    module.save_calibration(output, wire, {})
    monkeypatch.setattr(module, '_prompt', lambda _phase, _text, **_kwargs: '')
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    _progress, result = markers(capsys)
    assert result[-1]['gripper_mode'] == 'mixed'
    sources = {item['name']: item['source'] for item in result[-1]['grippers']}
    assert sources == {'left_gripper': 'captured', 'right_gripper': 'reused'}


def test_capture_failure_prints_reasons_retries_and_writes_only_when_valid(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'range', output)
    sweeps = 0

    def prompt(phase, _text, **_kwargs):
        nonlocal sweeps
        assert phase == 'sampling'
        sweeps += 1
        if sweeps > 1:
            capture.sweep()
        else:
            capture.sweep(complete=False)
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert sweeps == 2
    out = capsys.readouterr().out
    assert '采集未通过（本次未写入文件）' in out
    assert 'below 95%' in out
    assert len(capture_file(output)) == 14
    assert '标定已保存' in out


def test_capture_attempts_are_bounded_and_no_file_is_written(monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'range', output)
    phases = []
    monkeypatch.setattr(
        module, '_prompt', lambda phase, _text, **_kwargs: phases.append(phase) or '')
    with pytest.raises(ValueError, match='连续 10 次采集未通过'):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['sampling'] * module.MAX_CAPTURE_ATTEMPTS
    assert not output.exists()
    assert not list(tmp_path.glob('*.bak-*'))
    _progress, result = markers(capsys)
    assert result and result[-1]['ok'] is False


def test_can_binding_failure_aborts_before_prompting_or_writing(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    hardware = tmp_path / 'hardware.yaml'
    hardware.write_text(yaml.safe_dump({'buses': {
        'can_interface_left': 'can0', 'can_interface_right': 'can1',
        'left_can_serial': 'AAA', 'right_can_serial': 'BBB'}}))
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    capture.args.hardware_config = str(hardware)
    monkeypatch.setattr(module, 'can_port_inventory',
                        lambda root=None: {'can0': 'BBB', 'can1': 'AAA'})
    monkeypatch.setattr(
        module, '_prompt', lambda *args, **kwargs: pytest.fail('must not prompt'))
    with pytest.raises(ValueError, match='CAN 串号绑定核对失败'):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert not output.exists()


def test_can_binding_change_during_capture_does_not_replace_the_file(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    hardware = tmp_path / 'hardware.yaml'
    hardware.write_text(yaml.safe_dump({'buses': {
        'can_interface_left': 'can0', 'can_interface_right': 'can1',
        'left_can_serial': 'AAA', 'right_can_serial': 'BBB'}}))
    capture = VirtualCapture(monkeypatch, 'range', output)
    capture.args.hardware_config = str(hardware)
    monkeypatch.setattr(module, 'can_port_inventory',
                        lambda root=None: {'can0': 'AAA', 'can1': 'BBB'})
    calls = {'count': 0}
    real = module.verify_can_binding

    def flaky(path, ports=None):
        calls['count'] += 1
        if calls['count'] == 2:
            raise ValueError('CAN 串号绑定核对失败：模拟采集期间重新编号')
        return real(path, ports)

    monkeypatch.setattr(module, 'verify_can_binding', flaky)

    def prompt(phase, _text, **_kwargs):
        assert phase == 'sampling'
        capture.sweep()
        if calls['count'] > 1:
            raise EOFError('标定输入已关闭，本次未保存')
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    with pytest.raises(EOFError):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert not output.exists()
    assert calls['count'] == 2
    assert '保存前校验未通过' in capsys.readouterr().out


def test_cancel_at_legacy_menu_keeps_existing_bytes(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    existing = {'left_shoulder_pitch': {'id': 11, 'direction': -1, 'homing_offset': 1.}}
    module.save_calibration(output, existing, {})
    original = output.read_bytes()
    capture = VirtualCapture(monkeypatch, 'range', output)
    capture.args.joint_group = 'arms'
    capture.args.auto_save = False

    def prompt(phase, _text, **_kwargs):
        if phase == 'sampling':
            capture.sweep()
            return ''
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    assert not module._interactive(capture.adapter, capture.args, lambda: False)
    assert output.read_bytes() == original
    assert list(tmp_path.glob('*.bak-*')) == []


def test_legacy_menu_can_still_save_only_the_selected_can_id(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'range', output)
    capture.args.joint_group = 'arms'
    capture.args.auto_save = False
    phases = []

    def prompt(phase, _text, **_kwargs):
        phases.append(phase)
        if phase == 'sampling':
            capture.sweep()
            return ''
        return {'menu': '4', 'can_ids': '11'}[phase]

    monkeypatch.setattr(module, '_prompt', prompt)
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['sampling', 'menu', 'can_ids']
    assert set(module.load_existing(output)) == {'left_shoulder_pitch'}
    assert '100.0%' in capsys.readouterr().out


def test_legacy_arms_only_quick_save_preserves_gripper_values(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    capture.args.joint_group = 'arms'
    previous = gripper_entries(capture)
    module.save_calibration(output, previous, {})
    phases = []
    monkeypatch.setattr(
        module, '_prompt', lambda phase, _text, **_kwargs: phases.append(phase) or '')
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['pose_ready']
    data = capture_file(output)
    assert set(data) == set(ARM_JOINTS) | set(previous)
    assert all(data[name] == entry for name, entry in previous.items())


def test_independent_gripper_recapture_samples_the_closed_end(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    capture.args.joint_group = 'grippers'
    previous = {name: {'id': spec.can_id, 'direction': spec.direction,
                       'homing_offset': .7}
                for name, spec in capture.collector.specs.items() if not spec.is_gripper}
    module.save_calibration(output, previous, {})
    phases = []

    def prompt(phase, _text, **_kwargs):
        phases.append(phase)
        assert phase == 'gripper_sampling'
        for _ in range(20):
            capture.now += .05
            capture.ingest({name: (.2 if spec.is_gripper else 2.)
                            for name, spec in capture.collector.specs.items()})
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['gripper_sampling']
    data = capture_file(output)
    assert set(data) == set(JOINTS)
    assert all(data[name] == entry for name, entry in previous.items())
    assert data['left_gripper']['closed_position'] == pytest.approx(.2)
    assert data['right_gripper']['open_position'] == pytest.approx(
        .2 - math.radians(module.GRIPPER_OPEN_SPAN_DEG))


@pytest.mark.parametrize('phase', ['pose_ready', 'gripper_sampling'])
def test_model_change_is_reported_instead_of_can_timeout_and_cannot_save(
        monkeypatch, tmp_path, capsys, phase):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    reason = '机器人描述发生变化（robot_description changed）；来源 viewer；SHA256 old -> new'

    def fail_model():
        capture.adapter.fatal = reason
        capture.now += 1.  # Would otherwise fall through to misleading CAN timeout.

    def prompt(current, _text, **_kwargs):
        if current == phase:
            fail_model()
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    with pytest.raises(ValueError, match='robot_description changed'):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert not Path(capture.args.output).exists()
    assert 'CAN 反馈中断' not in capsys.readouterr().out


def test_fatal_during_final_consistency_check_preserves_file_and_reports_cause(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    previous = gripper_entries(capture)
    module.save_calibration(output, previous, {})
    before = output.read_bytes()
    fingerprint = module._fingerprint
    checks = 0
    reason = 'robot_description changed during final consistency check'

    def final_check_faults(path):
        nonlocal checks
        checks += 1
        result = fingerprint(path)
        if checks == 2:
            capture.adapter.fatal = reason
        return result

    monkeypatch.setattr(module, '_fingerprint', final_check_faults)
    monkeypatch.setattr(module, '_prompt', lambda _phase, _text, **_kwargs: '')
    with pytest.raises(ValueError, match=reason):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert checks == 2
    assert output.read_bytes() == before
    assert not list(tmp_path.glob('.calibration.yaml*'))
    assert '标定已保存' not in capsys.readouterr().out


def test_model_callback_lock_covers_final_check_and_atomic_commit(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    module.save_calibration(output, gripper_entries(capture), {})
    fingerprint, replace = module._fingerprint, module.os.replace
    guarded = []

    def assert_callback_excluded(label):
        acquired = []

        def callback():
            success = capture.adapter.lock.acquire(blocking=False)
            acquired.append(success)
            if success:
                capture.adapter.lock.release()

        worker = threading.Thread(target=callback)
        worker.start()
        worker.join(timeout=1.)
        assert not worker.is_alive()
        assert acquired == [False]
        guarded.append(label)

    def guarded_fingerprint(path):
        assert_callback_excluded('file_check')
        return fingerprint(path)

    def guarded_replace(source, target):
        assert_callback_excluded('commit')
        return replace(source, target)

    monkeypatch.setattr(module, '_fingerprint', guarded_fingerprint)
    monkeypatch.setattr(module.os, 'replace', guarded_replace)
    monkeypatch.setattr(module, '_prompt', lambda _phase, _text, **_kwargs: '')
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert guarded == ['file_check', 'file_check', 'commit']
    assert set(module.load_existing(output)) == set(JOINTS)


def test_quick_reference_cancel_during_capture_never_saves(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    module.save_calibration(output, gripper_entries(capture), {})
    original = output.read_bytes()
    phases = []
    monkeypatch.setattr(
        module, '_prompt', lambda phase, _text, **_kwargs: phases.append(phase) or '')
    assert not module._interactive(
        capture.adapter, capture.args, lambda: capture.now > 10.4)
    assert phases == ['pose_ready']
    assert output.read_bytes() == original
    assert list(tmp_path.glob('*.bak-*')) == []


@pytest.mark.parametrize('exception', [EOFError, KeyboardInterrupt])
@pytest.mark.parametrize('group', ['all', 'grippers'])
def test_interruption_while_prompting_is_not_save(monkeypatch, tmp_path, exception, group):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    capture.args.joint_group = group
    module.save_calibration(output, gripper_entries(capture), {})
    original = output.read_bytes()

    def prompt(_phase, _text, **_kwargs):
        raise exception()

    monkeypatch.setattr(module, '_prompt', prompt)
    with pytest.raises(exception):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert output.read_bytes() == original
    assert list(tmp_path.glob('*.bak-*')) == []


def test_quick_arms_rejects_damaged_unselected_gripper_file(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    capture.args.joint_group = 'arms'
    module.save_calibration(output, gripper_entries(capture), {})
    # Nonfinite/corrupt unselected data must not be rewritten as valid YAML.
    output.write_text(output.read_text().replace('open_position: -4.45', 'open_position: .nan'))
    original = output.read_bytes()
    with pytest.raises(ValueError, match='finite number'):
        module._interactive(capture.adapter, capture.args, lambda: False)
    assert output.read_bytes() == original


def test_legacy_arms_save_keeps_an_invalid_preserved_gripper_without_failing(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output, grippers=True)
    capture.args.joint_group = 'arms'
    previous = gripper_entries(capture)
    previous['left_gripper'].update(closed_position=.0042, open_position=0.)
    output.write_text(yaml.safe_dump(previous))
    before = output.read_bytes()
    phases = []
    monkeypatch.setattr(
        module, '_prompt', lambda phase, _text, **_kwargs: phases.append(phase) or '')
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    assert phases == ['pose_ready']
    data = capture_file(output)
    assert all(data[name] == entry for name, entry in previous.items())
    assert data['left_shoulder_pitch']['homing_offset'] == pytest.approx(-2.)
    assert '含夹爪真机连接将拒绝' in capsys.readouterr().out
    assert output.read_bytes() != before


def test_main_flow_recovers_from_a_strictly_invalid_legacy_file(
        monkeypatch, tmp_path, capsys):
    output = tmp_path / 'calibration.yaml'
    output.write_text('left_gripper: [not, a, mapping]\n')
    before = output.read_bytes()
    capture = VirtualCapture(monkeypatch, 'range', output, grippers=True)

    def prompt(phase, _text, **_kwargs):
        assert phase == 'sampling'
        capture.sweep()
        return ''

    monkeypatch.setattr(module, '_prompt', prompt)
    assert module._interactive(capture.adapter, capture.args, lambda: False)
    out = capsys.readouterr().out
    assert '原标定文件未通过严格核对' in out
    assert '标定已保存' in out
    assert set(module.load_existing(output)) == set(JOINTS)
    backups = list(tmp_path.glob('*.bak-*'))
    assert len(backups) == 1 and backups[0].read_bytes() == before


def test_unsupported_joint_group_is_rejected_before_prompting(monkeypatch, tmp_path):
    output = tmp_path / 'calibration.yaml'
    capture = VirtualCapture(monkeypatch, 'ii_pose', output)
    capture.args.joint_group = 'neck'
    monkeypatch.setattr(
        module, '_prompt', lambda *args, **kwargs: pytest.fail('must not prompt'))
    with pytest.raises(ValueError, match='joint_group'):
        module._interactive(capture.adapter, capture.args, lambda: False)


@pytest.mark.parametrize('arguments', [
    ['--joint-group', 'grippers', '--robot-mode', 'arms'],
])
def test_invalid_quick_cli_options_rejected_before_ros(arguments, tmp_path):
    with pytest.raises(SystemExit) as exc:
        module.main(['--output', str(tmp_path / 'calibration.yaml'), *arguments])
    assert exc.value.code == 2
