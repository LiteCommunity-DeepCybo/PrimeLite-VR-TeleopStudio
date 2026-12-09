"""Exercise real ROS messages, enable service and watchdog without robot hardware."""

import time
from types import SimpleNamespace
import uuid

from bar_teleop_ik.model import canonical_model_path
from bar_teleop_ik.collision import FullBodyCollision
import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs with VRState first', allow_module_level=True)

# Optional ROS dependencies may only be imported after the skip guards above.
from bar_teleop_vr.devices import DeviceSample, fill_vr_state  # noqa: E402, I100
from bar_teleop_vr.safety import JOINTS  # noqa: E402
from bar_teleop_vr.vr_teleop import VRTeleop  # noqa: E402
from control_msgs.msg import DynamicJointState, InterfaceValue  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from robstride_msgs.msg import MotionCommand  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
import xacro  # noqa: E402


def feedback_message(stamp, positions, sequence):
    message = DynamicJointState()
    message.header.stamp = stamp
    message.joint_names = list(JOINTS)
    message.interface_values = [
        InterfaceValue(
            interface_names=['position', 'velocity', 'effort',
                             'feedback_age_s', 'feedback_sequence'],
            values=[float(q), 0., 0., 0., float(sequence)])
        for q in positions]
    return message


def test_hardware_requires_can_metadata_not_joint_state_heartbeat(ros_pair):
    target, source, _, _ = ros_pair
    assert isinstance(target.engine.collision_checker, FullBodyCollision)
    state = JointState()
    state.header.stamp = source.get_clock().now().to_msg()
    state.name = list(JOINTS)
    state.position = [0.] * len(JOINTS)
    assert target.on_joint_state(state) is False
    assert target.engine.state is None
    assert not np.isfinite(target.engine.state_time)


@pytest.mark.parametrize('joint,value', [
    ('left_shoulder_pitch', 1.4), ('right_elbow_pitch', -0.4),
    ('left_gripper', 0.06),
])
def test_out_of_range_hardware_is_visible_without_becoming_a_valid_control_state(
        ros_pair, monkeypatch, joint, value):
    target, source, _, _ = ros_pair
    previews, commands = [], []
    monkeypatch.setattr(target.preview_pub, 'publish', previews.append)
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)
    positions = [0.] * len(JOINTS)
    positions[JOINTS.index(joint)] = value
    accepted = target.on_dynamic_joint_state(feedback_message(
        source.get_clock().now().to_msg(), positions, 1))
    if joint.endswith('_gripper'):
        assert accepted is False
        assert target.engine.state is None
        assert not np.isfinite(target.engine.state_time)
        assert joint in target.engine.status
        assert 'outside' in target.engine.status
    else:
        # Hardware arm encoders remain readable. START, not each feedback
        # callback, checks the original demo's ten-degree measurement window.
        assert accepted is True
        ok, reason = target.engine.enable(time.monotonic())
        assert not ok and joint in reason and 'startup tolerance' in reason
        np.testing.assert_array_equal(target.engine.raw_state, positions)
        assert target.engine.state[JOINTS.index(joint)] != value
    target.tick()
    assert not commands
    assert not target.engine.enabled
    assert not target.engine.enable(time.monotonic())[0]
    assert len(previews) == 1
    assert previews[0].header.frame_id == 'hardware_measured_diagnostic'
    assert previews[0].name == list(JOINTS)
    # The fault must remain visible exactly as measured, not clamped or replaced
    # with a plausible zero pose that hides a calibration error.
    assert list(previews[0].position) == positions


def test_hardware_straight_elbow_preview_and_collision_geometry_keep_actual_measurement(
        ros_pair, monkeypatch):
    from bar_teleop_vr.postures import DEMO_HOME

    target, source, _, _ = ros_pair
    previews = []
    monkeypatch.setattr(target.preview_pub, 'publish', previews.append)
    measured = np.r_[DEMO_HOME['left'], .02, DEMO_HOME['right'], .02]
    measured[JOINTS.index('right_elbow_pitch')] = -.0763
    assert target.on_dynamic_joint_state(feedback_message(
        source.get_clock().now().to_msg(), measured, 1))
    target.tick()
    np.testing.assert_array_equal(previews[0].position, measured)
    np.testing.assert_array_equal(target.engine.raw_state, measured)
    assert target.engine.state[JOINTS.index('right_elbow_pitch')] == 0.


def test_hardware_display_shows_measurement_even_when_a_command_target_differs(
        ros_pair, monkeypatch):
    target, source, _, _ = ros_pair
    previews, commands = [], []
    monkeypatch.setattr(target.preview_pub, 'publish', previews.append)
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)
    measured = [0.] * len(JOINTS)
    assert target.on_dynamic_joint_state(feedback_message(
        source.get_clock().now().to_msg(), measured, 1))
    requested = np.asarray(measured)
    requested[JOINTS.index('left_shoulder_pitch')] = -0.2
    target.engine.input_time = time.monotonic()
    monkeypatch.setattr(target.engine, 'step', lambda _: requested.copy())
    target.tick()
    assert len(commands) == 1
    assert list(commands[0].position) == list(requested)
    assert len(previews) == 1
    assert list(previews[0].position) == measured
    assert target.engine.state.tolist() == measured


@pytest.mark.parametrize('fault', ['nonfinite', 'missing', 'replay', 'stale_stamp'])
def test_invalid_hardware_feedback_cannot_republish_cached_pose_with_a_new_stamp(
        ros_pair, monkeypatch, fault):
    target, source, _, _ = ros_pair
    previews, commands = [], []
    monkeypatch.setattr(target.preview_pub, 'publish', previews.append)
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)
    message = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 1)
    assert target.on_dynamic_joint_state(message)
    target.tick()
    assert len(previews) == 1
    original_stamp = message.header.stamp
    message = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 2)
    if fault == 'nonfinite':
        message.interface_values[0].values[0] = float('nan')
    elif fault == 'missing':
        message.joint_names.pop()
        message.interface_values.pop()
    elif fault == 'replay':
        message.header.stamp = original_stamp
    else:
        message.header.stamp.sec -= 10
    assert target.on_dynamic_joint_state(message) is False
    assert target._hardware_display is None
    target.tick()
    assert len(previews) == 1
    assert not commands
    assert not target.engine.enabled
    assert not np.isfinite(target.engine.state_time)


def test_cached_hardware_display_expires_without_another_feedback_callback(ros_pair, monkeypatch):
    from bar_teleop_vr import vr_teleop

    target, _, _, _ = ros_pair
    clock = SimpleNamespace(now=100.)
    monkeypatch.setattr(vr_teleop, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(target, 'get_clock', lambda: SimpleNamespace(
        now=lambda: rclpy.time.Time(nanoseconds=round(clock.now * 1e9))))
    previews = []
    monkeypatch.setattr(target.preview_pub, 'publish', previews.append)
    assert target.on_dynamic_joint_state(feedback_message(
        target.get_clock().now().to_msg(), [0.] * len(JOINTS), 1))
    target.tick()
    assert len(previews) == 1
    clock.now += target.engine.cfg.state_timeout_s + 0.001
    target.tick()
    assert len(previews) == 1
    assert target.engine.state_time == 100.


def test_unarmed_hardware_status_tracks_feedback_without_enabling_motion(ros_pair, monkeypatch):
    from bar_teleop_vr import vr_teleop

    target, _, _, _ = ros_pair
    clock = SimpleNamespace(now=100.)
    monkeypatch.setattr(vr_teleop, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(target, 'get_clock', lambda: SimpleNamespace(
        now=lambda: rclpy.time.Time(nanoseconds=round(clock.now * 1e9))))
    statuses, commands = [], []
    monkeypatch.setattr(target.status_pub, 'publish',
                        lambda message: statuses.append(message.data))
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)
    target.tick()
    assert 'waiting for fresh hardware' in statuses[-1]
    assert target.on_dynamic_joint_state(feedback_message(
        target.get_clock().now().to_msg(), [0.] * len(JOINTS), 1))
    target.tick()
    assert statuses[-1] == (
        'hardware feedback ready; disabled; waiting for explicit VR enable')
    assert not target.engine.enabled
    assert not commands

    # Losing feedback before arming must not leave a false "ready" indicator.
    clock.now += target.engine.cfg.state_timeout_s + 0.001
    target.tick()
    assert 'waiting for fresh hardware' in statuses[-1]
    assert not target.engine.enabled
    assert not commands


@pytest.mark.parametrize('kind', ['MANUAL', 'FAULT'])
def test_fresh_feedback_does_not_overwrite_a_disabled_reason(ros_pair, monkeypatch, kind):
    from bar_teleop_vr.recovery import StopKind

    target, source, _, _ = ros_pair
    commands = []
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)
    target.engine.disable('preserve this stop reason', stop_kind=getattr(StopKind, kind))
    assert target.on_dynamic_joint_state(feedback_message(
        source.get_clock().now().to_msg(), [0.] * len(JOINTS), 1))
    target.tick()
    assert target.engine.status == 'preserve this stop reason'
    assert not target.engine.enabled
    assert not commands


def test_cached_can_samples_expire_despite_fresh_ros_heartbeats(ros_pair, monkeypatch):
    from bar_teleop_vr import vr_teleop

    target, _, _, _ = ros_pair
    clock = SimpleNamespace(now=100.)
    monkeypatch.setattr(vr_teleop, 'time', SimpleNamespace(monotonic=lambda: clock.now))
    monkeypatch.setattr(target, 'get_clock', lambda: SimpleNamespace(
        now=lambda: rclpy.time.Time(nanoseconds=round(clock.now * 1e9))))

    def receive():
        return target.on_dynamic_joint_state(feedback_message(
            target.get_clock().now().to_msg(), [0.] * len(JOINTS), 1))

    assert receive()
    first_time = target.engine.state_time
    clock.now += .1
    assert receive()
    assert target.engine.state_time == first_time
    target.engine.enabled = True
    clock.now += .1
    assert receive() is False
    assert not target.engine.enabled
    assert 'CAN feedback timeout' in target.engine.status
    assert target.hardware_effort is None


@pytest.fixture
def ros_pair(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    context = Context()
    rclpy.init(context=context)
    namespace = '/vr_test_' + uuid.uuid4().hex[:8]
    model = canonical_model_path()
    xml = xacro.process_file(str(model), mappings={'emit_ros2_control': 'false'}).toxml()
    retarget = VRTeleop(context=context, namespace=namespace, parameter_overrides=[
        Parameter('mode', value='hardware'),
        Parameter('robot_description', value=xml),
    ])
    assert all(chain.tracking_backend == 'lite_differential'
               for chain in retarget.engine.chains.values())
    source = Node('source', namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(retarget)
    executor.add_node(source)
    try:
        yield retarget, source, executor, xml
    finally:
        executor.remove_node(source)
        executor.remove_node(retarget)
        source.destroy_node()
        retarget.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)


def test_mit_contract_clutch_and_source_loss(ros_pair):
    target, source, executor, _ = ros_pair
    assert target.preview_pub.topic_name != target.resolve_topic_name('lite/joint_states')
    state_pub = source.create_publisher(DynamicJointState, 'lite/dynamic_joint_states', 1)
    input_pub = source.create_publisher(messages.VRState, 'vr/input', qos_profile_sensor_data)
    commands = []
    sub = source.create_subscription(
        MotionCommand, 'lite_bridge/motion_command', commands.append, 1)
    client = source.create_client(SetBool, 'vr_teleop/enable')
    q0 = [0.3, -1.0, 0., -1.7, -0.7, 0., 0.3,
          0.3, 1.0, 0., 1.7, 0.7, 0., -0.3, 0.02, 0.02]
    frame = messages.VRState()
    frame.header.frame_id = 'test_operator'
    frame.left_valid = frame.right_valid = True
    frame.left_pose.orientation.w = frame.right_pose.orientation.w = 1.0

    feedback_sequence = 0

    def pump(seconds, *, vr=True, feedback=True):
        nonlocal feedback_sequence
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            stamp = source.get_clock().now().to_msg()
            if vr:
                frame.header.stamp = stamp
                input_pub.publish(frame)
            if feedback:
                feedback_sequence += 1
                state_pub.publish(feedback_message(stamp, q0, feedback_sequence))
            executor.spin_once(timeout_sec=0.005)

    def enable(value=True):
        request = SetBool.Request()
        request.data = value
        future = client.call_async(request)
        end = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < end:
            pump(0.01)
        assert future.done(), 'enable service did not respond'
        return future.result()

    pump(0.25)
    assert not commands
    assert enable().success
    pump(0.08)
    assert commands
    first = commands[-1]
    assert first.source == 'teleop' and first.mode == first.MODE_MIT and first.timeout_ms == 100.
    assert list(first.kp) == list(first.kd) == [0.] * 16
    assert first.joint_names == list(JOINTS)
    assert first.position == pytest.approx(q0)
    for field in ('position', 'velocity', 'effort', 'kp', 'kd'):
        assert len(getattr(first, field)) == len(JOINTS)
        assert np.isfinite(getattr(first, field)).all()
    assert list(first.velocity) == [0.] * 16
    assert list(first.effort) == [0.] * 16
    assert target.hardware_phase == 'prepared'
    ramp = source.create_client(Trigger, 'vr_teleop/start_ramp')
    assert ramp.wait_for_service(timeout_sec=1.)
    future = ramp.call_async(Trigger.Request())
    pump(.15)
    assert future.done() and future.result().success
    assert target.hardware_phase == 'ramping'
    assert all(0 < gain < full for gain, full in zip(commands[-1].kp, target.stiffness))
    pump(5.)
    assert target.hardware_phase == 'active'
    assert list(commands[-1].kp) == target.stiffness and list(commands[-1].kd) == target.damping
    frame.left_follow = True
    frame.left_trigger = 1.0
    pump(0.08)
    # Absolute controller pose on engagement cannot jump the arm.
    assert commands[-1].position[:14] == pytest.approx(q0[:14])
    assert q0[14] < commands[-1].position[14] <= 0.047
    assert commands[-1].position[15] == q0[15]
    frame.left_pose.position.x += 0.01
    pump(0.15)
    assert not np.allclose(commands[-1].position[:7], q0[:7], atol=1e-4)
    assert commands[-1].position[7:14] == pytest.approx(q0[7:14])

    # Continue live feedback but stop source input. Cached commands must expire.
    pump(0.25, vr=False)
    count = len(commands)
    pump(0.10, vr=False)
    assert len(commands) == count
    assert not target.engine.enabled
    # A source reconnect with X still held cannot automatically restart motion.
    pump(0.05)
    assert not enable().success
    frame.left_follow = False
    frame.left_trigger = 0.
    # The encoder can settle just beyond a wrist stop. Retain its raw sample
    # for validation and keep every outgoing target within the model.
    wrist_limit = target.engine.chains['left'].upper[5]
    q0[5] = wrist_limit + .01
    pump(0.03)
    assert enable().success
    pump(0.06)
    assert len(commands) > count
    assert list(commands[-1].kp) == [0.] * 16
    assert target.engine.raw_state[5] == pytest.approx(wrist_limit + .01)
    assert commands[-1].position[5] == pytest.approx(wrist_limit)
    frame.left_grip = 1.0
    pump(.04)
    assert target.hardware_phase == 'disabled' and not target.engine.enabled
    assert not target.on_start_ramp(Trigger.Request(), Trigger.Response()).success
    source.destroy_subscription(sub)


@pytest.mark.parametrize('fault', ['exception', 'input_expired', 'feedback_expired'])
def test_moveit_failure_or_overrun_cannot_publish_a_fresh_mit_command(
        ros_pair, monkeypatch, fault):
    target, _, _, _ = ros_pair
    engine = target.engine
    engine.enabled = True
    engine.state = np.zeros(len(JOINTS))
    engine.input_time = engine.state_time = time.monotonic()
    commands = []
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)

    def delayed_or_failed_step(_):
        if fault == 'exception':
            raise RuntimeError('injected native solver failure')
        if fault == 'input_expired':
            engine.input_time -= 1.0
        else:
            engine.state_time -= 1.0
        return engine.state.copy()

    monkeypatch.setattr(engine, 'step', delayed_or_failed_step)
    target.tick()
    assert not engine.enabled
    assert not commands
    assert ('MoveIt solve failed' if fault == 'exception'
            else 'expired during IK') in engine.status


@pytest.mark.parametrize('alias', [
    'identical', 'absolute', 'private', 'preview_remap', 'feedback_remap', 'both_remap',
])
def test_hardware_rejects_feedback_preview_aliases_after_namespace_and_remapping(ros_pair, alias):
    _, source, _, xml = ros_pair
    namespace = source.get_namespace() + '/alias_guard'
    feedback_topic, preview_topic = 'measured', 'planned'
    remaps = []
    if alias == 'identical':
        preview_topic = feedback_topic
    elif alias == 'absolute':
        preview_topic = namespace + '/measured'
    elif alias == 'private':
        feedback_topic = '~/measured'
        preview_topic = namespace + '/vr_teleop/measured'
    elif alias == 'preview_remap':
        remaps = ['-r', 'planned:=measured']
    elif alias == 'feedback_remap':
        remaps = ['-r', 'measured:=planned']
    else:
        remaps = ['-r', 'measured:=shared', '-r', 'planned:=shared']
    with pytest.raises(ValueError, match='feedback and preview must resolve to different topics'):
        VRTeleop(
            context=source.context, namespace=namespace,
            cli_args=['--ros-args', *remaps], use_global_arguments=False,
            parameter_overrides=[
                Parameter('mode', value='hardware'),
                Parameter('robot_description', value=xml),
                Parameter('joint_states_topic', value=feedback_topic),
                Parameter('preview_topic', value=preview_topic),
            ],
        )


def test_hardware_preview_cannot_refresh_missing_actual_feedback(ros_pair):
    target, source, executor, _ = ros_pair
    previews = []
    subscription = source.create_subscription(
        JointState, 'vr/preview_joint_states', previews.append, 1)
    state = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 1)
    target.on_dynamic_joint_state(state)
    last_actual_state_time = target.engine.state_time
    frame = messages.VRState()
    frame.header.frame_id = 'test_operator'
    frame.left_valid = frame.right_valid = True
    frame.left_pose.orientation.w = frame.right_pose.orientation.w = 1.0
    frame.header.stamp = source.get_clock().now().to_msg()
    target.on_input(frame)
    assert target.engine.enable(time.monotonic())[0]
    deadline = time.monotonic() + target.engine.cfg.state_timeout_s + 0.15
    try:
        # Keep VR live and let the real node publish preview JointStates. The
        # sole actual feedback sample must still expire while previews arrive.
        while time.monotonic() < deadline:
            frame.header.stamp = source.get_clock().now().to_msg()
            target.on_input(frame)
            executor.spin_once(timeout_sec=0.005)
        assert previews
        assert target.engine.state_time == last_actual_state_time
        assert not target.engine.enabled
        assert 'joint feedback timeout' in target.engine.status
    finally:
        source.destroy_subscription(subscription)


def test_persistent_reference_epoch_stops_following_even_if_invalid_transition_is_lost(ros_pair):
    target, source, _, _ = ros_pair
    sequence = 0

    def receive_sample(epoch, follow):
        nonlocal sequence
        sequence += 1
        target.on_dynamic_joint_state(feedback_message(
            source.get_clock().now().to_msg(), [0.] * len(JOINTS), sequence))
        sample = DeviceSample(
            acquired_ns=source.get_clock().now().nanoseconds,
            sequence=sequence,
            poses={side: ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0])
                   for side in ('left', 'right')},
            buttons={'X': follow},
            reference_epoch=epoch,
        )
        message = messages.VRState()
        fill_vr_state(message, sample, 'pico_tracking/session_test')
        target.on_input(message)
        return message.header.frame_id

    def enable():
        request = SetBool.Request()
        request.data = True
        return target.on_enable(request, SetBool.Response())

    old_frame = receive_sample(1, False)
    assert enable().success
    assert target.on_start_ramp(Trigger.Request(), Trigger.Response()).success
    target._ramp_started -= 5.
    target.tick()
    assert receive_sample(1, True) == old_frame
    assert target.engine.step(time.monotonic()) is not None
    assert target.engine.enabled and target.engine.holding['left']

    # Omit the invalid transition sample deliberately. BEST_EFFORT delivery
    # may lose it; the next valid sample must still carry the new epoch.
    new_frame = receive_sample(2, True)
    assert new_frame != old_frame
    assert not target.engine.enabled and not target.engine.holding['left']
    assert 'reference frame changed' in target.engine.status
    assert target.engine.step(time.monotonic()) is None
    assert not enable().success
    assert receive_sample(2, True) == new_frame
    assert target.engine.step(time.monotonic()) is None
    assert not enable().success

    assert receive_sample(2, False) == new_frame
    assert not target.engine.enabled  # Releasing alone does not re-enable.
    assert enable().success
    assert target.on_start_ramp(Trigger.Request(), Trigger.Response()).success
    target._ramp_started -= 5.
    target.tick()
    receive_sample(2, True)
    assert target.engine.step(time.monotonic()) is not None
    assert target.engine.holding['left']


def test_preview_has_no_hardware_command_publisher_and_rejects_bad_stamps(ros_pair):
    target, source, _, xml = ros_pair
    preview = VRTeleop(
        context=source.context, namespace=source.get_namespace() + '/preview',
        parameter_overrides=[
            Parameter('mode', value='preview'), Parameter('robot_description', value=xml),
        ])
    try:
        assert preview.command_pub is None
        assert len(preview.engine.state) == 16
        msg = messages.VRState()
        msg.left_valid = True
        msg.left_pose.orientation.w = 1.0
        msg.header.stamp = source.get_clock().now().to_msg()
        preview.on_input(msg)
        assert preview.engine.enable(time.monotonic())[0]
        preview.on_input(msg)  # Cached frame with an unchanged source stamp.
        assert not preview.engine.enabled
        assert not preview.engine.enable(time.monotonic())[0]
        msg.header.stamp = source.get_clock().now().to_msg()
        msg.left_pose.orientation.w = 0.0
        preview.on_input(msg)
        assert not preview.engine.enable(time.monotonic())[0]
        # DDS delay must count toward the source watchdog, rather than reset it.
        msg.header.stamp = rclpy.time.Time(
            nanoseconds=source.get_clock().now().nanoseconds - 100_000_000).to_msg()
        preview.last_input_stamp = 0
        msg.left_pose.orientation.w = 1.0
        preview.on_input(msg)
        assert time.monotonic() - preview.engine.input_time >= 0.099
    finally:
        preview.destroy_node()


def test_stopped_home_keeps_publishing_a_mit_hold_while_sources_are_healthy(ros_pair, monkeypatch):
    """SAFE_HOLD publishes the measured pose and never drops the MIT gains."""
    from bar_teleop_vr.safety import Hand

    target, _, _, _ = ros_pair
    engine = target.engine
    clock = [100.0]
    monkeypatch.setattr(time, 'monotonic', lambda: clock[0])
    commands = []
    monkeypatch.setattr(target.command_pub, 'publish', commands.append)
    q0 = [.3, -1., 0., -1.7, -.7, 0., .3, .3, 1., 0., 1.7, .7, 0., -.3, .02, .02]
    engine.update_state(JOINTS, q0, clock[0], velocities=[0.] * 16)
    engine.update_input({side: Hand(valid=True) for side in ('left', 'right')}, clock[0])
    assert engine.enable(clock[0])[0]
    for frame in range(1, 301):
        clock[0] = 100.0 + frame * .02
        # Fresh, valid feedback reports a mechanically stuck arm.
        engine.update_state(JOINTS, q0, clock[0], velocities=[0.] * 16)
        engine.update_input({'left': Hand(valid=True, reset=frame == 1),
                             'right': Hand(valid=True)}, clock[0])
        target.tick()
        if 'home blocked' in engine.status:
            break
    assert commands and engine.enabled
    assert 'home blocked' in engine.status
    # SAFE_HOLD overwrites the command with the measured pose instead of the
    # target the stuck arm never reached.
    held = engine.command.copy()
    np.testing.assert_allclose(held, np.asarray(q0), atol=1e-6)
    count = len(commands)
    for _ in range(5):
        clock[0] += .02
        engine.update_state(JOINTS, q0, clock[0], velocities=[0.] * 16)
        engine.update_input({side: Hand(valid=True) for side in ('left', 'right')}, clock[0])
        target.tick()
    assert len(commands) == count + 5
    assert all(np.array_equal(command.position, held) for command in commands[-5:])


def test_reordered_status_sample_cannot_latch_a_permanent_fault_before_arming(ros_pair):
    from bar_teleop_vr.recovery import StopKind
    target, source, _, _ = ros_pair
    # Bringup published on this topic before the VR session attached, so the
    # first sample the node sees can be an older one that still carries a
    # sequence number. It must not become a latched fault whose text would
    # never clear, and it must never be shown as fresh measured data.
    stale = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 5)
    assert target.on_dynamic_joint_state(stale)
    newer = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 6)
    assert target.on_dynamic_joint_state(newer)
    assert target.engine.stop_kind is StopKind.STARTUP
    reordered = feedback_message(stale.header.stamp, [0.] * len(JOINTS), 7)
    assert target.on_dynamic_joint_state(reordered) is False
    assert target.engine.stop_kind is StopKind.STARTUP
    assert target._hardware_display is None
    assert not np.isfinite(target.engine.state_time)
    # A genuinely newer sample restores readiness instead of leaving the
    # operator with a fault message that no action can clear.
    restored = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 8)
    assert target.on_dynamic_joint_state(restored)
    assert np.isfinite(target.engine.state_time)


def test_reordered_feedback_stops_a_running_engine_instead_of_being_ignored(ros_pair):
    target, source, _, _ = ros_pair
    message = feedback_message(source.get_clock().now().to_msg(), [0.] * len(JOINTS), 1)
    assert target.on_dynamic_joint_state(message)
    frame = messages.VRState()
    frame.header.frame_id = 'test_operator'
    frame.header.stamp = source.get_clock().now().to_msg()
    frame.left_valid = frame.right_valid = True
    frame.left_pose.orientation.w = frame.right_pose.orientation.w = 1.0
    target.on_input(frame)
    assert target.engine.enable(time.monotonic())[0]
    reordered = feedback_message(message.header.stamp, [0.] * len(JOINTS), 2)
    assert target.on_dynamic_joint_state(reordered) is False
    assert not target.engine.enabled
    assert 'out-of-order' in target.engine.status
