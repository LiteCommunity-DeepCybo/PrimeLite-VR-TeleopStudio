"""Real ROS node callbacks recover virtual outages without devices or sleeps."""

from types import SimpleNamespace
import uuid

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_vr.recovery import StopKind
import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs first', allow_module_level=True)
Context = pytest.importorskip('rclpy.context').Context
Parameter = pytest.importorskip('rclpy.parameter').Parameter
Time = pytest.importorskip('rclpy.time').Time
DynamicJointState = pytest.importorskip('control_msgs.msg').DynamicJointState
InterfaceValue = pytest.importorskip('control_msgs.msg').InterfaceValue
SetBool = pytest.importorskip('std_srvs.srv').SetBool
Trigger = pytest.importorskip('std_srvs.srv').Trigger
xacro = pytest.importorskip('xacro')
runtime = pytest.importorskip('bar_teleop_vr.vr_teleop')


@pytest.fixture(scope='module')
def robot_xml():
    model = canonical_model_path()
    return xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()


@pytest.fixture
def node_factory(robot_xml, monkeypatch, tmp_path):
    clock = SimpleNamespace(now=100.)
    monkeypatch.setattr(runtime, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path))
    context = Context()
    rclpy.init(context=context)
    nodes = []

    def create(**overrides):
        parameters = {'mode': 'simulation', 'robot_description': robot_xml, **overrides}
        node = runtime.VRTeleop(
            context=context, namespace='/recovery_' + uuid.uuid4().hex[:8],
            parameter_overrides=[Parameter(name, value=value)
                                 for name, value in parameters.items()])
        node.get_clock = lambda: SimpleNamespace(
            now=lambda: Time(nanoseconds=round(clock.now * 1_000_000_000)))
        nodes.append(node)
        return Pair(node, clock)

    try:
        yield create
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown(context=context)


class Pair:
    def __init__(self, node, clock):
        self.node, self.clock = node, clock
        self.feedback_sequence = 0
        self.frame = messages.VRState()
        self.frame.header.frame_id = 'operator/session_a/epoch_0'
        self.frame.left_valid = self.frame.right_valid = True
        self.frame.left_pose.orientation.w = self.frame.right_pose.orientation.w = 1.

    def receive(self, dt=.02, *, feedback=False, stamp=None):
        self.clock.now += dt
        self.frame.header.stamp = stamp or self.node.get_clock().now().to_msg()
        if feedback:
            self.feedback_sequence += 1
            state = DynamicJointState()
            state.header.stamp = self.node.get_clock().now().to_msg()
            state.joint_names = self.node.engine.names
            state.interface_values = [
                InterfaceValue(
                    interface_names=['position', 'velocity', 'effort',
                                     'feedback_age_s', 'feedback_sequence'],
                    values=[0., 0., 0., 0., float(self.feedback_sequence)])
                for _ in state.joint_names]
            self.node.on_dynamic_joint_state(state)
        self.node.on_input(self.frame)

    def released_stream(self, duration=.35, *, feedback=False):
        for _ in range(round(duration / .05)):
            self.receive(.05, feedback=feedback)

    def enable(self, value=True):
        request = SetBool.Request()
        request.data = value
        response = self.node.on_enable(request, SetBool.Response())
        if value and response.success and self.node.direct_hardware:
            assert self.node.on_start_ramp(Trigger.Request(), Trigger.Response()).success
            self.node._ramp_started -= runtime.HARDWARE_RAMP_SECONDS
            self.node.tick()
        return response

    def lose_source(self):
        self.clock.now += 3.
        self.node.tick()
        assert not self.node.engine.enabled
        assert self.node.engine.stop_kind == StopKind.SOURCE_TIMEOUT


def test_three_second_outage_and_new_epoch_recover_to_held_pose_then_fresh_anchor(node_factory):
    pair = node_factory()
    pair.receive()
    pair.frame.left_follow = True
    pair.receive()
    pair.node.tick()
    assert pair.node.engine.holding['left']
    held = pair.node.engine.state.copy()
    pair.lose_source()
    pair.frame.header.frame_id = 'operator/session_a/epoch_1'
    pair.frame.left_follow = False
    pair.frame.left_pose.position.x = .7
    pair.receive()
    assert pair.node.engine.stop_kind == StopKind.REFERENCE_CHANGED
    assert pair.node.engine.status == (
        'simulation recovering; restore tracking and release X/A/Y/B/Trigger/Grip for 0.3 s')
    for _ in range(5):
        pair.receive(.05)
        assert not pair.node.engine.enabled
    pair.receive(.05)
    assert pair.node.engine.enabled
    assert not any(pair.node.engine.holding.values())
    assert not pair.node.engine.return_plans
    np.testing.assert_array_equal(pair.node.engine.command, held)
    pair.frame.left_follow = True
    pair.receive()
    pair.node.tick()
    np.testing.assert_array_equal(pair.node.engine.command, held)
    assert pair.node.engine.anchors['left'][0][0, 3] == pytest.approx(.7)


@pytest.mark.parametrize('field', [
    'left_follow', 'right_follow', 'left_reset', 'right_reset',
    'left_trigger', 'right_trigger', 'left_grip', 'right_grip',
])
def test_any_held_control_blocks_recovery_and_release_needs_full_interval(node_factory, field):
    pair = node_factory()
    pair.receive()
    pair.lose_source()
    setattr(pair.frame, field, True if field.endswith(('follow', 'reset')) else .5)
    pair.released_stream(.5)
    assert not pair.node.engine.enabled
    setattr(pair.frame, field, False if field.endswith(('follow', 'reset')) else 0.)
    pair.receive()
    for _ in range(5):
        pair.receive(.05)
        assert not pair.node.engine.enabled
    pair.receive(.05)
    assert pair.node.engine.enabled and not pair.node.engine.return_plans


def test_tracking_loss_requires_neutral_valid_tracking_for_point_three_seconds(node_factory):
    pair = node_factory()
    pair.receive()
    pair.frame.left_valid = pair.frame.right_valid = False
    pair.receive()
    assert pair.node.engine.stop_kind == StopKind.TRACKING_LOST
    pair.released_stream(.5)
    assert not pair.node.engine.enabled
    pair.frame.left_valid = pair.frame.right_valid = True
    pair.receive()
    pair.released_stream()
    assert pair.node.engine.enabled


def test_cached_replay_resets_release_timer_without_erasing_recovery_eligibility(node_factory):
    pair = node_factory()
    pair.receive()
    pair.lose_source()
    pair.receive()
    for _ in range(4):
        pair.receive(.05)
    cached = pair.frame.header.stamp
    pair.frame.left_follow = True
    pair.receive(.05, stamp=cached)
    assert not pair.node.engine.enabled
    assert pair.node.engine.stop_kind == StopKind.SOURCE_TIMEOUT
    pair.frame.left_follow = False
    pair.receive()
    for _ in range(5):
        pair.receive(.05)
        assert not pair.node.engine.enabled
    pair.receive(.05)
    assert pair.node.engine.enabled


def test_manual_pause_remains_paused_after_source_and_epoch_recovery(node_factory):
    pair = node_factory()
    pair.receive()
    pair.lose_source()
    pair.receive()
    assert pair.enable(False).success
    pair.frame.header.frame_id = 'operator/session_b/epoch_0'
    pair.released_stream(.6)
    assert not pair.node.engine.enabled
    assert pair.node.engine.stop_kind == StopKind.MANUAL
    assert pair.node.engine.status == 'disabled by operator'
    assert pair.enable().success


def test_simulation_tracking_jump_recovers_after_release_and_fresh_input(node_factory):
    pair = node_factory()
    pair.receive()
    pair.frame.left_follow = True
    pair.receive()
    pair.node.tick()
    held = pair.node.engine.state.copy()
    pair.frame.left_pose.position.x += 1.
    pair.receive()
    assert not pair.node.engine.enabled
    assert pair.node.engine.stop_kind == StopKind.TRACKING_LOST
    pair.frame.left_follow = False
    pair.released_stream(.35)
    assert pair.node.engine.enabled
    np.testing.assert_array_equal(pair.node.engine.command, held)
    pair.frame.left_follow = True
    pair.receive()
    pair.node.tick()
    np.testing.assert_array_equal(pair.node.engine.command, held)


@pytest.mark.parametrize('fault', ['quaternion', 'nonfinite', 'ik_exception'])
def test_nonrecoverable_fault_stays_latched_despite_neutral_new_epoch(
        node_factory, monkeypatch, fault):
    pair = node_factory()
    pair.receive()
    if fault == 'ik_exception':
        pair.frame.left_follow = True
        pair.receive()
        pair.node.tick()
    if fault == 'quaternion':
        pair.frame.left_pose.orientation.w = 0.
    elif fault == 'nonfinite':
        pair.frame.left_trigger = float('nan')
    else:
        def fail(*_, **__):
            raise RuntimeError('injected IK exception')
        monkeypatch.setattr(pair.node.engine.chains['left'], 'track', fail)
    pair.receive()
    if fault == 'ik_exception':
        pair.node.tick()
    assert pair.node.engine.stop_kind == StopKind.FAULT
    reason = pair.node.engine.status
    pair.frame.left_follow = False
    pair.frame.left_trigger = 0.
    pair.frame.left_pose.orientation.w = 1.
    pair.frame.header.frame_id = 'operator/session_b/epoch_0'
    pair.released_stream(.6)
    assert not pair.node.engine.enabled
    assert pair.node.engine.stop_kind == StopKind.FAULT
    assert pair.node.engine.status == reason


@pytest.mark.parametrize('mode,auto', [('simulation', False), ('hardware', True)])
def test_manual_configuration_and_hardware_never_auto_recover(node_factory, mode, auto):
    pair = node_factory(mode=mode, simulation_auto_enable=auto)
    hardware = mode == 'hardware'
    pair.receive(feedback=hardware)
    assert not pair.node.engine.enabled
    assert pair.enable().success
    pair.lose_source()
    pair.frame.header.frame_id = 'operator/session_b/epoch_0'
    pair.released_stream(.6, feedback=hardware)
    assert not pair.node.engine.enabled
    assert pair.enable().success


@pytest.mark.parametrize('mode,kind', [
    ('simulation', StopKind.SOURCE_TIMEOUT), ('hardware', StopKind.FAULT),
])
def test_post_solve_ttl_boundary_keeps_source_and_feedback_failures_distinct(
        node_factory, monkeypatch, mode, kind):
    pair = node_factory(mode=mode)
    hardware = mode == 'hardware'
    pair.receive(feedback=hardware)
    if hardware:
        assert pair.enable().success
    original = pair.node.engine.step

    def crosses_ttl(now):
        result = original(now)
        pair.clock.now += .002
        return result

    monkeypatch.setattr(pair.node.engine, 'step', crosses_ttl)
    pair.clock.now += .149
    pair.node.tick()
    assert not pair.node.engine.enabled
    assert pair.node.engine.stop_kind == kind
    monkeypatch.setattr(pair.node.engine, 'step', original)
    pair.receive(feedback=hardware)
    pair.released_stream(.35, feedback=hardware)
    assert pair.node.engine.enabled is not hardware


def test_cached_reconnect_callback_before_watchdog_timer_still_recovers(node_factory):
    pair = node_factory()
    pair.receive()
    assert pair.node.engine.enabled
    old_stamp = pair.frame.header.stamp
    pair.clock.now += 3.  # Deliberately do not call tick: subscription wins the race.
    pair.receive(stamp=old_stamp)
    assert not pair.node.engine.enabled
    assert pair.node.engine.stop_kind == StopKind.SOURCE_TIMEOUT
    assert pair.node.last_input_stamp == old_stamp.sec * 10**9 + old_stamp.nanosec
    pair.frame.header.frame_id = 'operator/session_a/epoch_after_sleep'
    pair.receive()
    assert not pair.node.engine.enabled
    pair.released_stream(.35)
    assert pair.node.engine.enabled
    assert not any(pair.node.engine.holding.values())
