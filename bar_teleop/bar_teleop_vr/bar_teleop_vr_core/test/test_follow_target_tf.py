"""Robot-space follow goals reach TF without substituting raw tracking or FK."""

from copy import deepcopy
import math
import os
import time
from types import SimpleNamespace
import uuid

from bar_teleop_ik.model import canonical_model_path
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState'):
    pytest.skip('build and source bar_msgs with VRState first', allow_module_level=True)

from bar_teleop_vr import vr_teleop  # noqa: E402, I100
from bar_teleop_vr.follow_target_tf import follow_target_transforms  # noqa: E402
from bar_teleop_vr.safety import JOINTS  # noqa: E402
from control_msgs.msg import DynamicJointState, InterfaceValue  # noqa: E402
from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_srvs.srv import SetBool, Trigger  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402
import xacro  # noqa: E402


ROOT = 'vr_preview/world_root'
PREFIX = 'vr_preview/follow/'


def pose_fields(matrix):
    return {'position': matrix[:3, 3].tolist(),
            'orientation_xyzw': Rotation.from_matrix(matrix[:3, :3]).as_quat().tolist()}


def matrix_of(transform):
    result = np.eye(4)
    translation, rotation = transform.transform.translation, transform.transform.rotation
    result[:3, 3] = [translation.x, translation.y, translation.z]
    result[:3, :3] = Rotation.from_quat(
        [rotation.x, rotation.y, rotation.z, rotation.w]).as_matrix()
    return result


def by_side(batch):
    return {item.child_frame_id.removeprefix(PREFIX).removesuffix('_hand'): item
            for item in batch.transforms}


def test_tf_contains_only_this_tick_goals_with_control_completion_stamp():
    matrix = np.eye(4)
    matrix[:3, 3] = [.4, -.2, .8]
    matrix[:3, :3] = Rotation.from_euler('xyz', [.2, -.3, .4]).as_matrix()
    telemetry = {
        'left': {'desired_pose': pose_fields(matrix), 'command_pose': pose_fields(np.eye(4))},
        'right': {'returning': True, 'command_pose': pose_fields(np.eye(4))},
        'head': {'desired_pose': pose_fields(matrix)},
    }
    original = deepcopy(telemetry)
    stamp = Time(nanoseconds=123_456_789_123).to_msg()
    output = follow_target_transforms(telemetry, '/world_root/', stamp)
    assert len(output.transforms) == 1
    transform = output.transforms[0]
    assert transform.header.frame_id == ROOT
    assert transform.child_frame_id == PREFIX + 'left_hand'
    assert transform.header.stamp == stamp
    np.testing.assert_allclose(matrix_of(transform), matrix, atol=1e-14)
    transform.header.stamp.sec += 1
    transform.transform.translation.x = 99.
    assert stamp.sec == 123
    assert telemetry == original
    assert not follow_target_transforms({}, 'world_root', stamp).transforms


@pytest.mark.parametrize('field,value', [
    ('position', [float('nan'), 0., 0.]),
    ('position', [0., float('inf'), 0.]),
    ('position', [0., 0.]),
    ('orientation_xyzw', [0., 0., 0., 0.]),
    ('orientation_xyzw', [0., 0., 0., 2.]),
    ('orientation_xyzw', [0., 0., float('nan'), 1.]),
    ('orientation_xyzw', [0., 0., 1.]),
])
def test_invalid_side_does_not_create_a_frame_or_suppress_valid_other_side(field, value):
    left = pose_fields(np.eye(4))
    left[field] = value
    telemetry = {'left': {'desired_pose': left},
                 'right': {'desired_pose': pose_fields(np.eye(4))}}
    output = follow_target_transforms(telemetry, 'world_root', Time(seconds=100).to_msg())
    assert set(by_side(output)) == {'right'}


@pytest.fixture
def follow_node(tmp_path, monkeypatch):
    """Real ROS node and native KDL; all input/feedback is local synthetic data."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    context = Context()
    rclpy.init(context=context, domain_id=151 + os.getpid() % 30)
    xml = xacro.process_file(str(canonical_model_path()),
                             mappings={'emit_ros2_control': 'false'}).toxml()
    nodes = []

    def create(mode='preview', device='quest'):
        node = vr_teleop.VRTeleop(
            context=context, namespace='/follow_tf_' + uuid.uuid4().hex[:8],
            parameter_overrides=[Parameter(name, value=value) for name, value in {
                'mode': mode, 'device': device, 'robot_description': xml,
                'position_scale': 1.7, 'filter_tau_s': .04,
                'simulation_auto_enable': False,
            }.items()])
        nodes.append(node)
        for timer in node.timers:
            timer.cancel()
        clock = SimpleNamespace(now=100.)
        monkeypatch.setattr(vr_teleop, 'time', SimpleNamespace(monotonic=lambda: clock.now))
        monkeypatch.setattr(node, 'get_clock', lambda: SimpleNamespace(
            now=lambda: Time(nanoseconds=round(clock.now * 1e9))))
        initial = dict(left_shoulder_pitch=.3, left_shoulder_roll=-1.,
                       left_elbow_pitch=-1.7, left_wrist_yaw=-.7, left_wrist_pitch=.3,
                       right_shoulder_pitch=.3, right_shoulder_roll=1.,
                       right_elbow_pitch=1.7, right_wrist_yaw=.7, right_wrist_pitch=-.3)
        q = np.array([initial.get(name, .02 if name.endswith('_gripper') else 0.)
                      for name in JOINTS])
        if mode in ('hardware', 'policy'):
            feedback = DynamicJointState()
            feedback.header.stamp = node.get_clock().now().to_msg()
            feedback.joint_names = list(JOINTS)
            feedback.interface_values = [InterfaceValue(
                interface_names=['position', 'velocity', 'effort',
                                 'feedback_age_s', 'feedback_sequence'],
                values=[float(value), 0., 0., 0., 1.]) for value in q]
            assert node.on_dynamic_joint_state(feedback)
        else:
            assert node.engine.update_state(JOINTS, q, clock.now)
        batches = []
        original_publish = node.follow_tf_pub.publish

        def publish(message):
            batches.append(deepcopy(message))
            original_publish(message)

        monkeypatch.setattr(node.follow_tf_pub, 'publish', publish)
        frame = messages.VRState()
        frame.header.frame_id = 'synthetic_operator/session_follow/epoch_0'
        frame.left_valid = frame.right_valid = True
        for side, x in (('left', .3), ('right', -.3)):
            pose = getattr(frame, side + '_pose')
            pose.position.x, pose.position.y, pose.position.z = x, -.4, 1.3
            quat = Rotation.from_euler('xyz', [.15, -.1, .2]).as_quat()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat

        def receive(dt=.02):
            clock.now += dt
            frame.header.stamp = node.get_clock().now().to_msg()
            node.on_input(deepcopy(frame))

        def tick(dt=.02, fresh=True):
            if fresh:
                receive(dt)
            else:
                clock.now += dt
            node.tick()

        receive()
        response = node.on_enable(SetBool.Request(data=True), SetBool.Response())
        assert response.success, response.message
        if mode == 'hardware':
            assert node.on_start_ramp(Trigger.Request(), Trigger.Response()).success
            node._ramp_started -= vr_teleop.HARDWARE_RAMP_SECONDS
            node.tick()
        return SimpleNamespace(node=node, context=context, clock=clock, frame=frame,
                               batches=batches, q=q, receive=receive, tick=tick)

    try:
        yield create
    finally:
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown(context=context)


@pytest.mark.parametrize('device', ['pico', 'quest'])
def test_native_clutch_aligns_with_robot_tcp_then_publishes_scaled_filtered_goal(
        follow_node, device):
    test = follow_node(device=device)
    node = test.node
    origins = {side: node.engine.chains[side].forward(test.q[node.engine.indices[side]])
               for side in ('left', 'right')}
    test.frame.left_follow = test.frame.right_follow = True
    test.tick()
    first = by_side(test.batches[-1])
    assert set(first) == {'left', 'right'}
    for side in first:
        np.testing.assert_allclose(matrix_of(first[side]), origins[side], atol=1e-10)
    assert node.follow_tf_pub.topic_name == node.get_namespace() + '/vr_preview/tf'

    delta = np.array([.04, -.02, .01])
    rotation = Rotation.from_rotvec([.04, -.02, .03])
    pose = test.frame.left_pose
    pose.position.x += delta[0]
    pose.position.y += delta[1]
    pose.position.z += delta[2]
    q0 = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    quat = (rotation * Rotation.from_quat(q0)).as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
    test.tick()
    alpha = 1. - math.exp(-.02 / node.engine.cfg.filter_tau_s)
    expected = origins['left'].copy()
    expected[:3, 3] += alpha * 1.7 * delta
    expected[:3, :3] = Rotation.from_rotvec(alpha * rotation.as_rotvec()).as_matrix() @ (
        origins['left'][:3, :3])
    displayed = by_side(test.batches[-1])['left']
    np.testing.assert_allclose(matrix_of(displayed), expected, atol=1e-10)
    assert displayed.header.stamp == node.get_clock().now().to_msg()
    assert displayed.header.frame_id == ROOT
    np.testing.assert_allclose(
        node.engine.telemetry['left']['desired_pose']['position'], expected[:3, 3])
    # Display the absolute mapped goal, including intent beyond one solver step.
    assert np.linalg.norm(expected[:3, 3] - np.array(
        node.engine.telemetry['left']['attempted_pose']['position'])) > .005


def test_targets_update_each_control_tick_and_reclutch_at_current_robot_pose(follow_node):
    test = follow_node()
    test.frame.left_follow = True
    test.tick()
    test.frame.left_pose.position.x += .03
    test.tick()
    test.tick(fresh=False)  # Filtering continues while the source is still fresh.
    stamps = [batch.transforms[0].header.stamp for batch in test.batches]
    assert len(stamps) == 3
    assert [stamp.sec * 10**9 + stamp.nanosec for stamp in stamps] == [
        100_040_000_000, 100_060_000_000, 100_080_000_000]
    test.frame.left_follow = False
    test.tick()
    assert len(test.batches) == 3
    test.frame.left_pose.position.x += .1
    test.tick()
    current = test.node.engine.chains['left'].forward(
        test.node.engine.command[test.node.engine.indices['left']])
    test.frame.left_follow = True
    test.tick()
    assert len(test.batches) == 4
    np.testing.assert_allclose(matrix_of(test.batches[-1].transforms[0]), current, atol=1e-10)


@pytest.mark.parametrize('stop', ['disabled', 'release', 'tracking_lost', 'timeout', 'return'])
def test_follow_tf_stops_without_republishing_the_previous_goal(follow_node, stop):
    test = follow_node()
    test.frame.left_follow = True
    test.tick()
    count = len(test.batches)
    if stop == 'disabled':
        test.node.on_enable(SetBool.Request(data=False), SetBool.Response())
    elif stop == 'release':
        test.frame.left_follow = False
    elif stop == 'tracking_lost':
        test.frame.left_valid = False
    elif stop == 'return':
        test.frame.left_follow = False
        test.frame.left_reset = True
    if stop == 'timeout':
        test.tick(dt=.2, fresh=False)
    else:
        test.tick()
    assert len(test.batches) == count
    assert 'desired_pose' not in test.node.engine.telemetry.get('left', {})
    if stop == 'return':
        assert test.node.engine.telemetry['left']['return_phase'] >= 1


def test_one_invalid_hand_does_not_suppress_the_other_active_target(follow_node):
    test = follow_node()
    test.frame.left_follow = test.frame.right_follow = True
    test.tick()
    assert set(by_side(test.batches[-1])) == {'left', 'right'}
    test.frame.left_valid = False
    test.tick()
    assert set(by_side(test.batches[-1])) == {'right'}


@pytest.mark.parametrize('fault', ['exception', 'input_expired', 'feedback_expired'])
def test_solver_failure_or_completion_after_expiry_never_refreshes_goal_tf(
        follow_node, monkeypatch, fault):
    test = follow_node(mode='hardware')
    test.frame.left_follow = True
    test.tick()
    assert test.batches
    count = len(test.batches)
    engine = test.node.engine
    real_step = engine.step

    def delayed_step(now):
        result = real_step(now)
        assert engine.telemetry['left']['desired_pose']
        if fault == 'exception':
            raise RuntimeError('injected solver completion failure')
        if fault == 'input_expired':
            engine.input_time -= 1.
        else:
            engine.state_time -= 1.
        return result

    monkeypatch.setattr(engine, 'step', delayed_step)
    test.tick()
    assert not engine.enabled
    assert len(test.batches) == count


def test_real_dds_target_tree_connects_to_robot_root_and_stays_off_global_tf(follow_node):
    test = follow_node()
    node = test.node
    topic = node.get_namespace() + '/vr_preview/tf'
    observer = Node('follow_tf_observer', context=test.context, use_global_arguments=False,
                    cli_args=['--ros-args', '-r', '/tf:=' + topic,
                              '-r', '/tf_static:=' + topic + '_static'])
    executor = SingleThreadedExecutor(context=test.context)
    executor.add_node(node)
    executor.add_node(observer)
    buffer = Buffer()
    listener = TransformListener(buffer, observer, spin_thread=False)
    received = []
    observer.create_subscription(TFMessage, topic, received.append, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + 3.
        while node.follow_tf_pub.get_subscription_count() < 2 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.01)
        assert node.follow_tf_pub.get_subscription_count() >= 2
        test.frame.left_follow = test.frame.right_follow = True
        test.tick()
        deadline = time.monotonic() + 3.
        while (not received or not all(buffer.can_transform(ROOT, PREFIX + side + '_hand',
                                                            Time())
                                       for side in ('left', 'right'))):
            assert time.monotonic() < deadline
            executor.spin_once(timeout_sec=.01)
        assert received == test.batches
        for side, transform in by_side(received[-1]).items():
            resolved = buffer.lookup_transform(ROOT, PREFIX + side + '_hand', Time())
            np.testing.assert_allclose(matrix_of(resolved), matrix_of(transform), atol=1e-14)
            assert resolved.header.stamp == transform.header.stamp
        assert not buffer.can_transform('world_root', PREFIX + 'left_hand', Time())
        assert not buffer.can_transform(ROOT, 'vr_preview/tracking/head', Time())
        assert node.count_publishers('/tf') == 0
    finally:
        listener.unregister()
        executor.remove_node(observer)
        executor.remove_node(node)
        observer.destroy_node()
        executor.shutdown()


def test_policy_mode_uses_measured_anchor_and_has_no_joint_command_publisher(follow_node, monkeypatch):
    test = follow_node(mode='policy')
    assert test.node.command_pub is None
    assert test.node.engine.hardware and test.node.hardware_feedback is not None
    outgoing = []
    monkeypatch.setattr(test.node.policy_target_pub, 'publish', outgoing.append)
    test.frame.left_follow = True
    test.tick()
    assert len(outgoing) == 1 and outgoing[0] == test.batches[-1]
    assert test.node.policy_target_pub.topic_name.endswith('/vr/policy_follow_targets')
    test.node.engine.state_time -= 1.
    test.tick()
    assert len(outgoing) == 1 and not test.node.engine.enabled


def test_rejected_ik_goal_stays_visible_but_is_not_sent_as_a_policy_command(follow_node, monkeypatch):
    test = follow_node(mode='policy')
    outgoing = []
    monkeypatch.setattr(test.node.policy_target_pub, 'publish', outgoing.append)
    test.frame.left_follow = True
    test.tick()
    assert len(outgoing) == 1
    monkeypatch.setattr(test.node.engine.collision_checker, 'check_path',
                        lambda *_: SimpleNamespace(safe=False, reason='test collision'))
    test.frame.left_pose.position.x += .01
    test.tick()
    assert test.node.engine.telemetry['left']['reason'].startswith('collision_hold')
    assert len(test.batches) == 2 and len(outgoing) == 1
