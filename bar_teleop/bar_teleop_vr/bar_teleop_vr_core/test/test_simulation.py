"""Run the ROS simulation node without robot feedback or command endpoints."""

import time
import uuid

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_vr.safety import ARM_JOINTS, JOINTS
import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs with VRState first', allow_module_level=True)

Context = pytest.importorskip('rclpy.context').Context
SingleThreadedExecutor = pytest.importorskip('rclpy.executors').SingleThreadedExecutor
Node = pytest.importorskip('rclpy.node').Node
Parameter = pytest.importorskip('rclpy.parameter').Parameter
qos_profile_sensor_data = pytest.importorskip('rclpy.qos').qos_profile_sensor_data
JointState = pytest.importorskip('sensor_msgs.msg').JointState
SetBool = pytest.importorskip('std_srvs.srv').SetBool
Trigger = pytest.importorskip('std_srvs.srv').Trigger
xacro = pytest.importorskip('xacro')
VRTeleop = pytest.importorskip('bar_teleop_vr.vr_teleop').VRTeleop


@pytest.fixture
def simulation_factory(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    context = Context()
    rclpy.init(context=context)
    model = canonical_model_path()
    xml = xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()
    executor = SingleThreadedExecutor(context=context)
    pairs = []

    def create(**overrides):
        namespace = '/vr_sim_test_' + uuid.uuid4().hex[:8]
        params = {'mode': 'simulation', 'robot_description': xml, **overrides}
        target = VRTeleop(
            context=context, namespace=namespace,
            parameter_overrides=[Parameter(name, value=value) for name, value in params.items()])
        source = Node('source', namespace=namespace, context=context)
        executor.add_node(target)
        executor.add_node(source)
        pair = SimulationPair(target, source, executor)
        pairs.append(pair)
        return pair

    try:
        yield create
    finally:
        for pair in pairs:
            executor.remove_node(pair.source)
            executor.remove_node(pair.target)
            pair.source.destroy_node()
            pair.target.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)


class SimulationPair:
    def __init__(self, target, source, executor):
        self.target, self.source, self.executor = target, source, executor
        self.input_pub = source.create_publisher(
            messages.VRState, 'vr/input', qos_profile_sensor_data)
        self.previews = []
        self.preview_sub = source.create_subscription(
            JointState, 'vr/preview_joint_states', self.previews.append, 1)
        self.frame = messages.VRState()
        self.frame.header.frame_id = 'simulation_operator/session/epoch_0'
        self.frame.left_valid = self.frame.right_valid = True
        self.frame.left_pose.orientation.w = self.frame.right_pose.orientation.w = 1.0

    def receive(self, frame=None):
        frame = frame or self.frame
        frame.header.stamp = self.source.get_clock().now().to_msg()
        self.target.on_input(frame)

    def pump(self, seconds, *, vr=True):
        end = time.monotonic() + seconds
        start_tick = self.target.engine.last_tick
        while time.monotonic() < end:
            if vr:
                self.frame.header.stamp = self.source.get_clock().now().to_msg()
                self.input_pub.publish(self.frame)
            self.executor.spin_once(timeout_sec=0.005)
        # A loaded runner can fit no control tick into the requested window, so
        # keep spinning until the engine advances one tick. Bounded: a stopped
        # engine never ticks, and that must not hang the test.
        grace = time.monotonic() + 0.2
        while self.target.engine.last_tick == start_tick and time.monotonic() < grace:
            if vr:
                self.frame.header.stamp = self.source.get_clock().now().to_msg()
                self.input_pub.publish(self.frame)
            self.executor.spin_once(timeout_sec=0.005)

    def ticks(self, count):
        """Drive an exact number of control ticks, independent of machine load."""
        for _ in range(count):
            self.receive()
            self.target.tick()

    def enable(self, value=True):
        request = SetBool.Request()
        request.data = value
        return self.target.on_enable(request, SetBool.Response())

    def reset(self):
        return self.target.on_reset_simulation(Trigger.Request(), Trigger.Response())


@pytest.mark.parametrize('names', [ARM_JOINTS, JOINTS])
def test_simulation_moves_both_arms_and_keeps_internal_state_without_hardware(
        simulation_factory, names):
    pair = simulation_factory(joint_names=list(names))
    target, frame = pair.target, pair.frame
    q0 = target.engine.state.copy()
    pair.pump(0.15)
    assert target.engine.enabled and target.simulation and not target.hardware
    assert target.command_pub is None
    assert not target.get_publishers_info_by_topic('lite_bridge/motion_command')
    assert not target.get_subscriptions_info_by_topic('lite/joint_states')
    frame.left_follow = frame.right_follow = True
    frame.left_trigger = frame.right_trigger = 1.0
    pair.pump(0.05)
    assert target.engine.state[:14] == pytest.approx(q0[:14])
    frame.left_pose.position.x += 0.02
    frame.right_pose.position.x += 0.02
    pair.pump(0.20)
    moved = target.engine.state.copy()
    assert not np.allclose(moved[:7], q0[:7], atol=1e-4)
    assert not np.allclose(moved[7:14], q0[7:14], atol=1e-4)
    assert np.isfinite(moved).all()
    for side in ('left', 'right'):
        chain, indices = target.engine.chains[side], target.engine.indices[side]
        assert np.all(moved[indices] >= chain.lower)
        assert np.all(moved[indices] <= chain.upper)
    if len(names) == 16:
        assert np.all(moved[14:] > q0[14:])
        assert np.all(moved[14:] <= 0.047)
        frame.left_trigger = frame.right_trigger = 0.0
        frame.left_grip = frame.right_grip = 1.0
        pair.pump(0.05)
        assert np.all(target.engine.state[14:] < moved[14:])
    frame.left_follow = frame.right_follow = False
    frame.left_grip = frame.right_grip = 0.0
    pair.pump(0.04)
    held = target.engine.state.copy()
    frame.left_pose.position.x += 0.1
    frame.right_pose.position.x -= 0.1
    pair.pump(0.08)
    assert target.engine.state == pytest.approx(held)
    assert pair.previews
    assert pair.previews[-1].name == list(names)
    assert pair.previews[-1].position == pytest.approx(held)


@pytest.mark.parametrize('button', ['left_follow', 'right_follow', 'left_reset', 'right_reset'])
def test_auto_enable_waits_for_all_xyab_buttons_to_release(simulation_factory, button):
    pair = simulation_factory()
    setattr(pair.frame, button, True)
    pair.receive()
    assert not pair.target.engine.enabled
    setattr(pair.frame, button, False)
    pair.receive()
    assert pair.target.engine.enabled


def test_auto_enable_requires_valid_tracking_and_fresh_pose(simulation_factory):
    pair = simulation_factory()
    pair.frame.left_valid = pair.frame.right_valid = False
    pair.receive()
    assert not pair.target.engine.enabled
    pair.frame.left_valid = True
    pair.frame.left_pose.orientation.w = 0.0
    pair.receive()
    assert not pair.target.engine.enabled
    pair.frame.left_pose.orientation.w = 1.0
    pair.frame.header.stamp = pair.source.get_clock().now().to_msg()
    pair.frame.header.stamp.sec -= 1
    pair.target.on_input(pair.frame)
    assert not pair.target.engine.enabled
    pair.receive()
    # A malformed tracked quaternion is a latched fault, not ordinary loss.
    assert not pair.target.engine.enabled
    assert pair.enable().success
    assert pair.target.engine.need_release['right']


@pytest.mark.parametrize('mode', ['preview', 'hardware'])
def test_simulation_auto_enable_cannot_arm_other_modes(simulation_factory, mode):
    pair = simulation_factory(mode=mode, simulation_auto_enable=True)
    pair.receive()
    assert not pair.target.engine.enabled
    assert not pair.target.simulation
    service_names = {name for name, _ in pair.target.get_service_names_and_types()}
    assert pair.target.get_fully_qualified_name() + '/reset_simulation' not in service_names
    assert not pair.reset().success
    if mode == 'hardware':
        assert pair.target.engine.state is None
        assert not pair.enable().success


def test_timeout_holds_pose_and_short_neutral_stream_does_not_rearm(simulation_factory):
    pair = simulation_factory()
    pair.receive()
    assert pair.target.engine.enabled
    pair.frame.left_follow = True
    pair.frame.left_trigger = 1.0
    pair.pump(0.08)
    before_loss = pair.target.engine.state.copy()
    pair.pump(pair.target.engine.cfg.input_timeout_s + 0.08, vr=False)
    assert not pair.target.engine.enabled
    # The expiry surfaces either as the VR source timeout or, when the follow
    # loop was mid-IK, as the IK expiry path; both mean the same shutdown.
    assert ('timeout' in pair.target.engine.status
            or 'expired during IK' in pair.target.engine.status)
    held = pair.target.engine.state.copy()
    assert held[:14] == pytest.approx(before_loss[:14])
    # Loss is detected on the first tick after the timeout, and the published
    # state trails the command by one more tick, so allow both.
    lag_s = 2.0 / pair.target.rate
    assert held[14] - before_loss[14] <= (
        pair.target.engine.cfg.max_gripper_speed
        * (pair.target.engine.cfg.input_timeout_s + lag_s))
    pair.pump(0.05, vr=False)
    assert pair.target.engine.state == pytest.approx(held)
    pair.frame.left_follow = False
    pair.pump(0.05)
    assert not pair.target.engine.enabled
    assert pair.target.engine.state == pytest.approx(held)
    assert pair.enable().success


def test_reference_epoch_change_requires_a_neutral_release_interval(simulation_factory):
    pair = simulation_factory()
    pair.receive()
    pair.frame.left_follow = True
    pair.receive()
    pair.target.tick()
    assert pair.target.engine.holding['left']
    pair.frame.header.frame_id = 'simulation_operator/session/epoch_1'
    pair.receive()
    assert not pair.target.engine.enabled
    assert not pair.enable().success
    pair.frame.left_follow = False
    pair.receive()
    assert not pair.target.engine.enabled
    assert pair.enable().success


@pytest.mark.parametrize('auto_enable', [False, True])
def test_manual_disable_cancels_pending_auto_enable(simulation_factory, auto_enable):
    pair = simulation_factory(simulation_auto_enable=auto_enable)
    assert pair.enable(False).success
    pair.receive()
    assert not pair.target.engine.enabled
    assert pair.enable().success
    pair.frame.header.frame_id += '/new_epoch'
    pair.receive()
    assert not pair.target.engine.enabled
    pair.receive()
    assert not pair.target.engine.enabled


def test_reset_service_restores_initial_state_and_requires_a_new_released_frame(
        simulation_factory):
    pair = simulation_factory()
    initial = pair.target.engine.state.copy()
    pair.pump(0.15)
    pair.frame.left_follow = True
    pair.frame.left_trigger = 1.0
    pair.pump(0.06)
    pair.frame.left_pose.position.x = 0.02
    pair.pump(0.12)
    assert not np.allclose(pair.target.engine.state, initial, atol=1e-4)
    assert pair.target.engine.anchors
    last_source_stamp = pair.target.last_input_stamp
    # This valid but not yet delivered acquisition predates the reset cutoff.
    queued = messages.VRState()
    queued.header.stamp = pair.source.get_clock().now().to_msg()
    queued.header.frame_id = pair.frame.header.frame_id
    queued.left_valid = queued.right_valid = True
    queued.left_pose.orientation.w = queued.right_pose.orientation.w = 1.0
    client = pair.source.create_client(Trigger, 'vr_teleop/reset_simulation')
    assert client.wait_for_service(timeout_sec=1.0)
    future = client.call_async(Trigger.Request())
    pair.executor.spin_until_future_complete(future, timeout_sec=1.0)
    assert future.done() and future.result().success
    engine = pair.target.engine
    assert not engine.enabled and engine.command is None and engine.hands is None
    assert not engine.anchors and not engine.filtered and not any(engine.holding.values())
    assert engine.last_tick is None
    assert engine.state == pytest.approx(initial)
    # Queued pre-reset frames may still be delivered while the service spins;
    # what matters is that none of them rewinds the accepted input stamp.
    assert pair.target.last_input_stamp >= last_source_stamp
    pair.target.on_input(queued)
    pair.target.tick()
    assert engine.hands is None and not engine.enabled
    assert not pair.enable().success
    pair.receive()  # X still held after reset.
    assert not engine.enabled
    pair.frame.left_follow = False
    pair.frame.left_trigger = 0.0
    pair.receive()
    assert engine.enabled
    # Reengage at a very different absolute pose: the old anchor cannot survive.
    pair.frame.left_pose.position.x = 0.4
    pair.frame.left_follow = True
    pair.receive()
    pair.target.tick()
    assert engine.holding['left']
    assert engine.state == pytest.approx(initial)
    assert engine.anchors['left'][0][0, 3] == 0.4


def test_reset_respects_disabled_auto_enable_setting_and_source_replay_guard(simulation_factory):
    pair = simulation_factory(simulation_auto_enable=False)
    pair.receive()
    assert not pair.target.engine.enabled
    assert pair.enable().success
    old_message = pair.frame
    old_stamp = pair.target.last_input_stamp
    assert pair.reset().success
    pair.target.on_input(old_message)
    assert pair.target.last_input_stamp == old_stamp
    assert not pair.target.engine.enabled
    pair.receive()
    assert not pair.target.engine.enabled
    assert pair.enable().success


def test_ros_messages_restore_independent_grippers_and_xyab_return_priority(simulation_factory):
    """Grippers, return and reclutch act on the command, not on published lag.

    The published state trails the command by a control tick, so every
    direction and invariance check below reads ``engine.command``: it is what
    the engine actually decides each tick, and it does not depend on how many
    executor cycles a loaded machine fits into a pump window.
    """
    pair = simulation_factory()
    target, frame = pair.target, pair.frame
    pair.receive()  # Startup auto-arm first requires neutral controls, including grippers.
    pair.ticks(1)  # The command only exists once the engine is armed.
    assert target.engine.enabled
    q0 = target.engine.command.copy()
    # Both devices publish this same atomic contract. Neither follow button is pressed.
    frame.left_trigger = frame.right_trigger = 1.0
    pair.ticks(8)
    opened = target.engine.command.copy()
    np.testing.assert_array_equal(opened[:14], q0[:14])
    assert np.all(opened[14:] > q0[14:])
    frame.left_trigger = frame.right_trigger = 0.0
    frame.left_grip = frame.right_grip = 1.0
    pair.ticks(4)
    assert np.all(target.engine.command[14:] < opened[14:])
    frame.left_grip = frame.right_grip = 0.0
    pair.ticks(2)
    grippers = target.engine.command[14:].copy()
    frame.left_reset = frame.right_reset = True
    pair.ticks(4)
    # Both requested arms start their own staged route in the same control
    # cycle; neither waits for the other to finish.
    assert set(target.engine.return_plans) == {'left', 'right'}
    assert not any(target.engine.home_pending.values())
    # Y/B drives the arms only: both grippers keep the opening the release left
    # them at, and the command stops changing once the return is running.
    np.testing.assert_array_equal(target.engine.command[14:], grippers)
    # Even with Y/B held, X/A cancels the return and anchors at the current pose.
    before = target.engine.command.copy()
    frame.left_follow = frame.right_follow = True
    pair.ticks(4)
    assert not target.engine.return_plans
    np.testing.assert_allclose(target.engine.command, before, atol=1e-12)
    assert all(target.engine.holding.values())
    assert target.command_pub is None
