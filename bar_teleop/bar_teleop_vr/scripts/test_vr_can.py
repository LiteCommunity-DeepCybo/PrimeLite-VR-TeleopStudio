"""CAN preparation regression with temporary sysfs and fully mocked commands."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import vr_can
from vr_session import Cancelled, SetupError


@pytest.fixture
def can_env(tmp_path, monkeypatch):
    net = tmp_path / 'net'
    net.mkdir()
    monkeypatch.setattr(vr_can, '_SYS_CLASS_NET', net)
    prefix = tmp_path / 'install'
    script = prefix / 'lib/lite_bringup/setup_can_lite.sh'
    script.parent.mkdir(parents=True)
    script.write_text('# Test fixture: never executed.\n')
    for name in ('can0', 'can1'):
        folder = net / name
        folder.mkdir()
        for key, value in {'flags': '0x40081', 'type': '280',
                           'carrier': '1', 'operstate': 'up'}.items():
            (folder / key).write_text(value)
    config = {'buses': {'can_interface_left': 'can0', 'can_interface_right': 'can1'}}
    session = SimpleNamespace(_check_cancel=Mock(), _command=Mock(return_value='configured'),
                              _log=Mock(), emit=Mock(), monitor=Mock())
    return SimpleNamespace(net=net, prefix=prefix, config=config, session=session, script=script)


def prepare(env):
    return vr_can.prepare_can(env.session, env.config, env.prefix)


def set_ready(env, name):
    for key, value in {'flags': '0x40081', 'carrier': '1', 'operstate': 'up'}.items():
        (env.net / name / key).write_text(value)


def test_healthy_links_do_not_request_authorization_or_reset(can_env):
    can_env.script.unlink()  # Not required unless configuration is necessary.
    prepare(can_env)
    can_env.session._command.assert_not_called()
    can_env.session.monitor.ensure_robot_idle.assert_not_called()
    assert '已就绪' in can_env.session._log.call_args.args[0]


def test_unknown_operstate_with_carrier_is_healthy(can_env):
    (can_env.net / 'can0/operstate').write_text('unknown')
    prepare(can_env)
    can_env.session._command.assert_not_called()


def test_only_unready_link_is_prepared_and_postchecked(can_env):
    (can_env.net / 'can1/flags').write_text('0x40080')
    (can_env.net / 'can1/carrier').unlink()
    can_env.session._command.side_effect = lambda *args, **kwargs: (
        set_ready(can_env, 'can1') or 'can1 UP')
    prepare(can_env)
    can_env.session.monitor.ensure_robot_idle.assert_called_once_with()
    can_env.session._command.assert_called_once_with([
        'pkexec', 'env', 'IFACES=can1', 'BITRATE=1000000',
        'bash', str(can_env.script),
    ], timeout=90)
    assert '复查通过' in can_env.session._log.call_args.args[0]


def test_bus_off_carrier_loss_can_be_prepared_before_robot_start(can_env):
    (can_env.net / 'can0/carrier').write_text('0')
    can_env.session._command.side_effect = lambda *args, **kwargs: (
        set_ready(can_env, 'can0') or 'ready')
    prepare(can_env)
    assert 'IFACES=can0' in can_env.session._command.call_args.args[0]


def test_shared_bus_is_deduplicated(can_env):
    can_env.config['buses']['can_interface_right'] = 'can0'
    (can_env.net / 'can0/flags').write_text('0x40080')
    can_env.session._command.side_effect = lambda *args, **kwargs: (
        set_ready(can_env, 'can0') or 'ready')
    prepare(can_env)
    assert 'IFACES=can0' in can_env.session._command.call_args.args[0]


def test_success_exit_without_ready_links_is_failure(can_env):
    (can_env.net / 'can0/flags').write_text('0x40080')
    with pytest.raises(SetupError, match='准备后仍未就绪.*can0'):
        prepare(can_env)
    can_env.session._command.assert_called_once()


def test_postcheck_covers_previously_healthy_link_too(can_env):
    (can_env.net / 'can0/flags').write_text('0x40080')

    def finish(*args, **kwargs):
        set_ready(can_env, 'can0')
        (can_env.net / 'can1/carrier').write_text('0')
        return 'can0 UP'

    can_env.session._command.side_effect = finish
    with pytest.raises(SetupError, match='准备后仍未就绪.*can1'):
        prepare(can_env)


@pytest.mark.parametrize('invalid', ['missing', 'ethernet', 'bad_type', 'bad_flags',
                                     'unreadable', 'bad_carrier', 'bad_operstate'])
def test_bad_interface_blocks_all_privileged_operations(can_env, invalid):
    # A valid but down first bus must not be changed before discovering the
    # second bus is not eligible for preparation.
    (can_env.net / 'can0/flags').write_text('0x40080')
    if invalid == 'missing':
        (can_env.net / 'can1').rename(can_env.net / 'renamed')
    elif invalid == 'ethernet':
        (can_env.net / 'can1/type').write_text('1')
    elif invalid == 'bad_type':
        (can_env.net / 'can1/type').write_text('broken')
    elif invalid == 'bad_flags':
        (can_env.net / 'can1/flags').write_text('-1')
    elif invalid == 'unreadable':
        (can_env.net / 'can1/carrier').unlink()
    elif invalid == 'bad_carrier':
        (can_env.net / 'can1/carrier').write_text('broken')
    else:
        (can_env.net / 'can1/operstate').write_text('broken')
    with pytest.raises(SetupError):
        prepare(can_env)
    can_env.session._command.assert_not_called()


@pytest.mark.parametrize('value', ['../can0', '/tmp/can0', 'can0 can1', '..', '', None])
def test_invalid_config_interface_name_cannot_reach_command(can_env, value):
    can_env.config['buses']['can_interface_left'] = value
    with pytest.raises(SetupError, match='有效'):
        prepare(can_env)
    can_env.session._command.assert_not_called()


def test_missing_setup_tool_fails_before_authorization(can_env):
    can_env.script.unlink()
    (can_env.net / 'can0/flags').write_text('0x40080')
    with pytest.raises(SetupError, match='缺少已安装'):
        prepare(can_env)
    can_env.session._command.assert_not_called()


def test_new_external_robot_stack_prevents_preparation(can_env):
    (can_env.net / 'can0/flags').write_text('0x40080')
    can_env.session.monitor.ensure_robot_idle.side_effect = SetupError('机器人栈已运行')
    with pytest.raises(SetupError, match='机器人栈已运行'):
        prepare(can_env)
    can_env.session._command.assert_not_called()


@pytest.mark.parametrize('during_command', [False, True])
def test_cancellation_propagates_without_retry(can_env, during_command):
    (can_env.net / 'can0/flags').write_text('0x40080')
    if during_command:
        can_env.session._command.side_effect = Cancelled()
    else:
        can_env.session._check_cancel.side_effect = Cancelled()
    with pytest.raises(Cancelled):
        prepare(can_env)
    assert can_env.session._command.call_count == int(during_command)


def test_authorization_denial_does_not_retry_or_claim_success(can_env):
    (can_env.net / 'can0/flags').write_text('0x40080')
    can_env.session._command.side_effect = SetupError('pkexec 返回 126：授权被取消')
    with pytest.raises(SetupError, match='授权被取消'):
        prepare(can_env)
    can_env.session._command.assert_called_once()
    assert all('复查通过' not in call.args[0] for call in can_env.session._log.call_args_list)


def test_bind_serial_follows_port_renumbering_and_refuses_missing_or_duplicate(tmp_path, monkeypatch):
    import yaml
    cfg = {'buses': {'can_interface_left': 'can0', 'can_interface_right': 'can1'},
           'joints': {'arm_joints': ['retained']}}
    initial = [{'name': 'can0', 'serial': 'ABC'}, {'name': 'can1', 'serial': 'DEF'}]
    monkeypatch.setattr(vr_can, 'list_can_ports', lambda: initial)
    template = tmp_path / 'template.yaml'
    template.write_text(yaml.safe_dump(cfg))
    output = vr_can.bind_can_ports(template, 'can0', 'can1', tmp_path / 'binding.yaml')
    assert yaml.safe_load(template.read_text()) == cfg
    binding = yaml.safe_load(output.read_text())
    swapped = [{'name': 'can1', 'serial': 'ABC'}, {'name': 'can0', 'serial': 'DEF'}]
    buses = vr_can.resolve_can_config(binding, swapped)['buses']
    assert (buses['can_interface_left'], buses['can_interface_right']) == ('can1', 'can0')
    assert binding['joints'] == cfg['joints']
    for invalid in (swapped[:1], swapped + [{'name': 'can2', 'serial': 'ABC'}]):
        with pytest.raises(vr_can.SetupError, match='USB CAN'):
            vr_can.resolve_can_config(binding, invalid)
    old = output.read_bytes()
    initial[0]['serial'] = ''
    with pytest.raises(vr_can.SetupError):
        vr_can.bind_can_ports(template, 'can0', 'can1', output)
    assert output.read_bytes() == old


def test_port_inventory_reads_nearest_usb_device_and_ignores_noncan(tmp_path, monkeypatch):
    net = tmp_path / 'net'
    net.mkdir()
    usb = tmp_path / 'devices/usb1/1-3'
    (usb / '1-3:1.0').mkdir(parents=True)
    (usb / 'idVendor').write_text('1d50')
    (usb / 'serial').write_text('43210001\n')
    for name, kind in (('can2', '280'), ('vcan0', '280'), ('wlan0', '1')):
        (net / name).mkdir()
        (net / name / 'type').write_text(kind)
    (net / 'can2/device').symlink_to(usb / '1-3:1.0')
    monkeypatch.setattr(vr_can, '_SYS_CLASS_NET', net)
    assert vr_can.list_can_ports() == [{'name': 'can2', 'serial': '43210001'},
                                       {'name': 'vcan0', 'serial': ''}]


@pytest.mark.parametrize('suffix', ['', ' 141579'])
def test_exclusive_scan_rejects_socketcan_readers_with_or_without_inode(tmp_path, suffix):
    table = tmp_path / 'rcvlist_all'
    table.write_text('device can_id can_mask function userdata matches ident sk\n'
                     'can2 00000000 00000000 0 0 104 raw' + suffix)
    vr_can.require_free_can(['can0'], proc=tmp_path)
    with pytest.raises(vr_can.SetupError, match='can2'):
        vr_can.require_free_can(['can2'], proc=tmp_path)


def _profile(left, right):
    return {'buses': {'can_interface_left': left, 'can_interface_right': right}}


def test_can_lock_is_global_across_domains_and_workspaces(tmp_path, monkeypatch):
    import os
    from pathlib import Path
    import subprocess
    import sys

    monkeypatch.setattr(vr_can, '_CAN_LOCK_DIR', tmp_path)
    monkeypatch.setattr(vr_can, '_SYS_CLASS_NET', tmp_path / 'net')
    monkeypatch.setattr(vr_can, 'list_can_ports', lambda: [])
    monkeypatch.setenv('ROS_DOMAIN_ID', '17')
    owner = vr_can.CanReservation(_profile('can2', 'can1'))
    other_workspace = tmp_path / 'workspace-b'
    other_workspace.mkdir()
    child = '''
import sys
from pathlib import Path
import vr_can
vr_can._CAN_LOCK_DIR = Path(sys.argv[1])
vr_can._SYS_CLASS_NET = Path(sys.argv[1], "net")
vr_can.list_can_ports = lambda: []
try:
    lease = vr_can.CanReservation({'buses': {'can_interface_left': 'can1', 'can_interface_right': 'can2'}})
except vr_can.SetupError as exc:
    print(exc)
    sys.exit(2)
lease.close()
'''
    env = dict(os.environ, ROS_DOMAIN_ID='63', TMPDIR=str(other_workspace),
               PYTHONPATH=str(Path(vr_can.__file__).parent))
    def run():
        return subprocess.run([sys.executable, '-c', child, str(tmp_path)], cwd=other_workspace,
                              env=env, capture_output=True, text=True, timeout=5)
    try:
        result = run()
        assert result.returncode == 2 and '占用' in result.stdout
        inode = (tmp_path / 'lite-teleop-can-if-can1.lock').stat().st_ino
    finally:
        owner.close()
    assert run().returncode == 0
    assert (tmp_path / 'lite-teleop-can-if-can1.lock').stat().st_ino == inode


def test_can_lock_partial_failure_releases_acquired_names_in_stable_order(tmp_path, monkeypatch):
    monkeypatch.setattr(vr_can, '_CAN_LOCK_DIR', tmp_path)
    monkeypatch.setattr(vr_can, '_SYS_CLASS_NET', tmp_path / 'net')
    monkeypatch.setattr(vr_can, 'list_can_ports', lambda: [])
    busy = vr_can.CanReservation(_profile('can2', 'can2'))
    real_lock = vr_can._lock_resource
    attempts = []
    def lock(key):
        attempts.append(key)
        return real_lock(key)
    monkeypatch.setattr(vr_can, '_lock_resource', lock)
    try:
        for left, right in (('can1', 'can2'), ('can2', 'can1')):
            attempts.clear()
            with pytest.raises(vr_can.SetupError, match='占用'):
                vr_can.CanReservation(_profile(left, right))
            assert attempts == ['if-can1', 'if-can2']
            vr_can.CanReservation(_profile('can1', 'can1')).close()
    finally:
        busy.close()


def test_usb_reservation_covers_renumbering_even_for_a_name_only_tool(tmp_path, monkeypatch):
    ports = [{'name': 'can0', 'serial': 'usbA'}, {'name': 'can1', 'serial': 'usbB'}]
    monkeypatch.setattr(vr_can, '_CAN_LOCK_DIR', tmp_path)
    monkeypatch.setattr(vr_can, '_SYS_CLASS_NET', tmp_path / 'net')
    monkeypatch.setattr(vr_can, 'list_can_ports', lambda: ports)
    cfg = _profile('can0', 'can1')
    cfg['buses'].update(left_can_serial='usbA', right_can_serial='usbB')
    owner = vr_can.CanReservation(cfg)
    try:
        ports[0]['name'] = 'can7'
        ports[1]['name'] = 'can8'
        with pytest.raises(vr_can.SetupError, match='占用'):
            vr_can.CanReservation(_profile('can7', 'can8'))
        with pytest.raises(vr_can.SetupError, match='重新编号'):
            owner.verify(force=True)
        ports[0]['name'] = 'can0'
        ports[1]['name'] = 'can1'
        with pytest.raises(vr_can.SetupError, match='重新编号'):
            owner.verify()
    finally:
        owner.close()
    vr_can.CanReservation(cfg).close()


def test_name_only_reservation_detects_same_name_new_ifindex(tmp_path, monkeypatch):
    net = tmp_path / 'net'
    (net / 'can1').mkdir(parents=True)
    (net / 'can1/ifindex').write_text('21')
    (net / 'can1/type').write_text('280')
    monkeypatch.setattr(vr_can, '_SYS_CLASS_NET', net)
    monkeypatch.setattr(vr_can, '_CAN_LOCK_DIR', tmp_path)
    owner = vr_can.CanReservation(_profile('can1', 'can1'))
    try:
        (net / 'can1/ifindex').write_text('28')
        with pytest.raises(vr_can.SetupError, match='重新枚举'):
            owner.verify(force=True)
    finally:
        owner.close()
