import socket
import sys
import threading
from types import ModuleType, SimpleNamespace

import pytest

from bar_teleop_quest import reader as quest_reader
from bar_teleop_quest.reader import QuestPacketBuffer, QuestReader, parse_packet
from bar_teleop_vr.devices import DeviceSample, fill_vr_state, quest_buttons


MATRIX = '1 0 0 0.2 0 1 0 0.3 0 0 1 -0.5 0 0 0 1'
PACKET = 'l:' + MATRIX + '&L,X,leftTrig 0.75,leftGrip 0.25'


def test_logcat_arrival_timestamp_is_immutable_during_cached_reads():
    now = [100]
    buffer = QuestPacketBuffer(lambda: now[0])
    assert buffer.accept_line('I/wE9ryARX( 123): ' + PACKET)
    first = buffer.snapshot()
    assert first.acquired_ns == 100
    now[0] = 200
    assert buffer.snapshot() is first
    assert buffer.snapshot().sequence == 1
    assert buffer.accept_line('10-12 12:00:00.000 123 456 I wE9ryARX: ' + PACKET)
    assert buffer.snapshot().acquired_ns == 200
    assert buffer.snapshot().sequence == 2


def test_missing_one_side_is_invalid_and_buttons_are_normalized():
    poses, buttons = parse_packet(PACKET)
    assert set(poses) == {'left'}
    assert poses['left'][0] == pytest.approx([-0.2, -0.5, 0.3])
    assert buttons['X'] is True
    assert buttons['left_trigger'] == 0.75
    assert buttons['left_grip'] == 0.25
    assert buttons['right_trigger'] == 0


def test_malformed_side_does_not_become_an_identity_target():
    poses, _ = parse_packet('l:1 2 3|r:' + MATRIX + '&R,A')
    assert set(poses) == {'right'}
    poses, _ = parse_packet('l:' + MATRIX.replace('0.2', 'nan') + '&L,X')
    assert not poses


def test_unrelated_or_malformed_log_does_not_advance_source():
    buffer = QuestPacketBuffer(lambda: 100)
    assert not buffer.accept_line('different tag: ' + PACKET)
    assert not buffer.accept_line('wE9ryARX: bad packet')
    assert buffer.snapshot() is None


def test_analog_fallback_and_invalid_values():
    buttons = quest_buttons({'LTr': True, 'RG': True, 'leftGrip': (float('nan'),)})
    assert buttons['left_trigger'] == 1
    assert buttons['right_grip'] == 1
    assert buttons['left_grip'] == 0


def test_historical_or_delayed_log_events_cannot_get_fresh_timestamps():
    device_now = [1_800_000_001.0]
    buffer = QuestPacketBuffer(lambda: 2_000_000_000, lambda: device_now[0],
                               cutoff_epoch=1_800_000_000.0, timeout_s=0.25)

    def line(epoch):
        return f'{epoch:.6f} 123 456 I wE9ryARX: ' + PACKET
    assert not buffer.accept_line(line(1_799_999_999.9))
    assert not buffer.accept_line(line(1_800_000_000.5))
    assert buffer.accept_line(line(1_800_000_000.9))
    stamp = buffer.snapshot().acquired_ns
    assert 1_889_990_000 <= stamp <= 1_890_010_000
    assert not buffer.accept_line(line(1_800_000_000.9))
    device_now[0] += 1
    assert buffer.snapshot().acquired_ns == stamp
    assert not buffer.accept_line(line(1_800_000_001.0))


def test_clock_uncertainty_is_charged_against_source_ttl():
    # An asymmetric 400 ms ADB clock query can underestimate true source age
    # by 200 ms. A nominally 100 ms old event could really be 310 ms old.
    buffer = QuestPacketBuffer(
        lambda: 2_000_000_000, lambda: 1_800_000_001.0,
        cutoff_epoch=1_800_000_000.0, timeout_s=0.25,
        clock_uncertainty_s=0.21,
    )
    assert not buffer.accept_line('1800000000.900000 123 456 I wE9ryARX: ' + PACKET)
    assert buffer.snapshot() is None


def test_header_uses_oldest_possible_source_acquisition_with_clock_uncertainty():
    buffer = QuestPacketBuffer(
        lambda: 2_000_000_000, lambda: 1_800_000_001.0,
        cutoff_epoch=1_800_000_000.0, timeout_s=0.25,
        clock_uncertainty_s=0.04,
    )
    assert buffer.accept_line('1800000000.900000 123 456 I wE9ryARX: ' + PACKET)
    age_ns = 2_000_000_000 - buffer.snapshot().acquired_ns
    assert 139_990_000 <= age_ns <= 140_010_000


def test_small_apparent_future_event_is_backdated_by_remaining_uncertainty():
    buffer = QuestPacketBuffer(
        lambda: 2_000_000_000, lambda: 1_800_000_001.0,
        cutoff_epoch=1_800_000_000.0, timeout_s=0.25,
        clock_uncertainty_s=0.04,
    )
    assert buffer.accept_line('1800000001.010000 123 456 I wE9ryARX: ' + PACKET)
    age_ns = 2_000_000_000 - buffer.snapshot().acquired_ns
    assert 29_990_000 <= age_ns <= 30_010_000


@pytest.mark.parametrize('serial', ['', '192.168.4.3:5555', 'adb-serial-key._adb-tls-connect._tcp'])
def test_adb_startup_and_short_commands_use_bounded_connections(monkeypatch, serial):
    timeouts = []
    commands = []

    class FakeDevice:
        def __init__(self, client, serial):
            self.client = client
            self.serial = serial

        def is_installed(self, package):
            self.client.create_connection()
            return True

        def shell(self, command, *args, **kwargs):
            commands.append((self.serial, command))
            self.client.create_connection(timeout=kwargs.get('timeout'))
            return '1800000001.000000000' if command.startswith('date ') else ''

    class FakeClient:
        def __init__(self, **kwargs):
            pass

        def create_connection(self, timeout=None):
            timeouts.append(timeout)

        def devices(self):
            self.create_connection()
            return [FakeDevice(self, entry) for entry in (
                'TEST_USB_QUEST', '192.168.4.3:5555', 'adb-serial-key._adb-tls-connect._tcp')]

    class FakeThread:
        def __init__(self, **kwargs):
            pass

        def start(self):
            pass

        def join(self, timeout=None):
            assert timeout == 1.0

    ppadb = ModuleType('ppadb')
    client_module = ModuleType('ppadb.client')
    client_module.Client = FakeClient
    monkeypatch.setitem(sys.modules, 'ppadb', ppadb)
    monkeypatch.setitem(sys.modules, 'ppadb.client', client_module)
    monkeypatch.setattr(quest_reader.subprocess, 'run', lambda *args, **kwargs: None)
    monkeypatch.setattr(quest_reader.threading, 'Thread', FakeThread)
    reader = QuestReader(lambda: 100, serial=serial, keep_awake=True)
    reader.wake()
    reader._run()
    reader.stop()
    assert {endpoint for endpoint, _ in commands} == {serial or 'TEST_USB_QUEST'}
    assert any(command.startswith('logcat -T 1 -v epoch') for _, command in commands)
    assert timeouts and all(timeout == 2.0 for timeout in timeouts)


def test_log_stream_eof_reports_error_and_closes_connection():
    receiving, sending = socket.socketpair()
    sending.close()
    receiving.settimeout(2.0)
    closed = []
    connection = SimpleNamespace(socket=receiving,
                                 close=lambda: (closed.append(True), receiving.close()))
    reader = QuestReader.__new__(QuestReader)
    reader._running = threading.Event()
    reader._running.set()
    reader.error = ''
    reader.buffer = QuestPacketBuffer(lambda: 100)
    reader._read_stream(connection)
    assert receiving.gettimeout() is None
    assert 'stream closed' in reader.error
    assert closed == [True]


def test_message_stamp_and_validity_are_atomic_and_invalid_side_controls_are_suppressed():
    def pose():
        return SimpleNamespace(position=SimpleNamespace(x=0, y=0, z=0),
                               orientation=SimpleNamespace(x=0, y=0, z=0, w=0))
    message = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=''),
        left_pose=pose(), right_pose=pose(), head_pose=pose(),
        head_header=SimpleNamespace(stamp=SimpleNamespace(sec=0, nanosec=0), frame_id=''),
    )
    sample = DeviceSample(1_000_000_123, 1, {'left': ([1, 2, 3], [0, 0, 0, 1])},
                          {'X': True, 'A': True, 'right_grip': 1.0})
    fill_vr_state(message, sample, 'vr_tracking')
    assert (message.header.stamp.sec, message.header.stamp.nanosec) == (1, 123)
    assert message.left_valid and message.left_follow
    assert not message.right_valid and not message.right_follow
    assert message.right_grip == 0
    assert message.right_pose.orientation.w == 1


def test_head_packet_preserves_head_relative_hand_and_exposes_tracking_origin_head():
    # Head translation (OpenXR) and a different head-relative hand translation
    # must remain different values; h is not transformed relative to itself.
    head = '1 0 0 1 0 0 -1 1.6 0 1 0 -2 0 0 0 1'
    poses, buttons = parse_packet('h:' + head + '|l:' + MATRIX + '&L,X')
    assert poses['head'][0] == pytest.approx([-1, -2, 1.6])
    assert poses['left'][0] == pytest.approx([-.2, -.5, .3])
    assert abs(poses['head'][1][0]) == pytest.approx(2**-.5)
    assert buttons['X']


def test_head_only_source_keeps_acquisition_time_and_does_not_fabricate_hands():
    now = [1_000_000_001]
    buffer = QuestPacketBuffer(lambda: now[0])
    assert buffer.accept_line('wE9ryARX: h:' + MATRIX + '&')
    sample = buffer.snapshot()
    assert sample.head.pose[0] == pytest.approx([-.2, -.5, .3])
    assert not sample.poses
    assert sample.head.acquired_ns == sample.acquired_ns == now[0]
    assert set(sample.tracking_poses) == {'head'}
    assert sample.tracking_poses['head'] is sample.head
    now[0] += 1_000_000_000
    assert buffer.snapshot() is sample
    assert buffer.snapshot().head.acquired_ns == 1_000_000_001


@pytest.mark.parametrize('head', ['', 'h:1 2 3|', 'h:' + MATRIX.replace('0.2', 'nan') + '|'])
def test_absent_or_invalid_head_never_reuses_last_head_or_damages_hand(head):
    buffer = QuestPacketBuffer(lambda: 123)
    assert buffer.accept_line('wE9ryARX: h:' + MATRIX + '|l:' + MATRIX + '&L')
    assert buffer.snapshot().head.pose is not None
    assert buffer.accept_line('wE9ryARX: ' + head + PACKET)
    sample = buffer.snapshot()
    assert sample.head.pose is None
    assert sample.tracking_poses == {}
    assert sample.poses['left'][0] == pytest.approx([-.2, -.5, .3])


def test_head_stamp_includes_source_age_and_clock_uncertainty():
    buffer = QuestPacketBuffer(lambda: 2_000_000_000, lambda: 1_800_000_001.0,
                               cutoff_epoch=1_800_000_000., timeout_s=.25)
    assert buffer.accept_line('1800000000.980000 123 456 I wE9ryARX: h:' + MATRIX + '&')
    sample = buffer.snapshot()
    assert sample.head.acquired_ns == sample.acquired_ns
    assert 29_990_000 <= 2_000_000_000 - sample.head.acquired_ns <= 30_010_000
