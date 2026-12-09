"""Exercise headset input publication without starting ADB or a headset app."""

import time
from types import SimpleNamespace
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState') or not hasattr(messages.VRState(), 'head_header'):
    pytest.skip('build and source the new bar_msgs first', allow_module_level=True)

from bar_teleop_quest import quest_input
from bar_teleop_quest.control_reference import QuestControlReference
from bar_teleop_quest.reader import QuestPacketBuffer
from bar_teleop_vr.devices import DeviceSample, HeadSample
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def test_poll_preserves_head_only_legacy_and_timeout_behavior():
    head = HeadSample(900_000_000, 1, ([.1, .2, 1.6], [0., 0., 0., 1.]))
    pending = [DeviceSample(900_000_000, 1, head=head, tracking_poses={'head': head})]
    states, heads, warnings, tracking = [], [], [], []
    node = SimpleNamespace(
        _reader=SimpleNamespace(error='', buffer=SimpleNamespace(snapshot=lambda: pending[0])),
        _publisher=SimpleNamespace(publish=states.append),
        _head_publisher=SimpleNamespace(publish=heads.append),
        _tracking_tf=SimpleNamespace(publish=lambda poses, now: tracking.append((poses, now))),
        _last_sequence=0, _last_error='', _head_warning_emitted=False,
        _control_reference=QuestControlReference('dynamic'),
        _timeout_ns=250_000_000, _frame_id='hands/session_test',
        _head_frame_id='tracking/session_test',
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        get_logger=lambda: SimpleNamespace(warning=warnings.append),
    )
    quest_input.QuestInput._poll(node)
    quest_input.QuestInput._poll(node)
    assert len(heads) == len(states) == 1
    assert states[0].head_valid and not states[0].left_valid and not states[0].right_valid
    assert heads[0].header == states[0].head_header
    assert heads[0].pose == states[0].head_pose
    assert heads[0].header.stamp.nanosec == 900_000_000
    assert tracking == [({'head': head}, 1_000_000_000)]

    pending[0] = DeviceSample(900_000_001, 2, {'left': head.pose})
    quest_input.QuestInput._poll(node)
    assert len(states) == 2 and len(heads) == 1
    assert states[-1].left_valid and not states[-1].head_valid
    assert len(warnings) == 1
    assert tracking[-1] == ({}, 1_000_000_000)
    for stamp, sequence in ((700_000_000, 3), (1_100_000_000, 4)):
        pending[0] = DeviceSample(stamp, sequence, head=HeadSample(stamp, sequence, head.pose))
        quest_input.QuestInput._poll(node)
    assert len(states) == 2 and len(heads) == 1
    assert len(tracking) == 2


@pytest.mark.parametrize('mode', ['latched', 'dynamic'])
def test_head_protocol_reaches_real_ros_subscribers(monkeypatch, tmp_path, mode):
    readers = []

    class FakeReader:
        def __init__(self, clock_ns, **kwargs):
            self.buffer = QuestPacketBuffer(clock_ns)
            self.error = ''
            self.stopped = False
            readers.append(self)

        def stop(self):
            self.stopped = True

        def wake(self):
            pass

    monkeypatch.setattr(quest_input, 'QuestReader', FakeReader)
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    namespace = '/quest_head_test_' + uuid.uuid4().hex[:8]
    rclpy.init(args=['--ros-args', '-r', '__ns:=' + namespace,
                     '-p', 'head_reference_mode:=' + mode])
    node = observer = executor = listener = None
    try:
        node = quest_input.QuestInput()
        for timer in node.timers:
            timer.cancel()
        observer = Node('observer', namespace=namespace, use_global_arguments=False)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        executor.add_node(observer)
        heads, states = [], []
        observer.create_subscription(PoseStamped, 'vr/head_pose', heads.append,
                                     qos_profile_sensor_data)
        observer.create_subscription(messages.VRState, 'vr/input', states.append,
                                     qos_profile_sensor_data)
        transforms = Buffer(node=observer)
        listener = TransformListener(transforms, observer)
        children = {name: namespace.strip('/') + '/quest/' + name
                    for name in ('head', 'left_hand', 'right_hand')}

        def wait_until(predicate):
            deadline = time.monotonic() + 3.0
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.01)
            assert predicate()

        wait_until(lambda: node._head_publisher.get_subscription_count() > 0
                   and node._publisher.get_subscription_count() > 0
                   and node.count_subscribers('/tf') > 0)
        assert readers[0].buffer.accept_line(
            'I wE9ryARX: h:1 0 0 0.2 0 1 0 1.6 0 0 1 -0.3 0 0 0 1&')
        node._poll()
        wait_until(lambda: len(heads) == len(states) == 1)
        assert states[0].head_valid
        assert not states[0].left_valid and not states[0].right_valid
        assert heads[0].pose == states[0].head_pose
        assert heads[0].header == states[0].head_header
        assert heads[0].header.frame_id.startswith('vr_head_tracking/session_')
        assert states[0].header.frame_id.startswith('vr_head_' + mode + '/session_')
        assert (heads[0].pose.position.x, heads[0].pose.position.y,
                heads[0].pose.position.z) == pytest.approx([-.2, -.3, 1.6])
        parent = heads[0].header.frame_id
        wait_until(lambda: transforms.can_transform(parent, children['head'], Time()))
        head_tf = transforms.lookup_transform(parent, children['head'], Time())
        assert head_tf.header == heads[0].header
        assert (head_tf.transform.translation.x, head_tf.transform.translation.y,
                head_tf.transform.translation.z) == pytest.approx([-.2, -.3, 1.6])
        assert head_tf.transform.rotation == heads[0].pose.orientation
        assert not transforms.can_transform(parent, children['left_hand'], Time())
        assert not transforms.can_transform(parent, children['right_hand'], Time())
        node._poll()  # Polling does not re-stamp or re-publish cached poses.
        for _ in range(5):
            executor.spin_once(timeout_sec=.01)
        assert len(heads) == len(states) == 1
        assert transforms.lookup_transform(parent, children['head'], Time()).header == head_tf.header

        # All three TFs share the tracking parent. Querying head -> hand must
        # recover the original head-relative hand message despite head rotation.
        assert readers[0].buffer.accept_line(
            'I wE9ryARX: h:0 0 1 0.4 0 1 0 1.6 -1 0 0 -0.7 0 0 0 1|'
            'l:0 -1 0 0.2 1 0 0 -0.3 0 0 1 -0.5 0 0 0 1|'
            'r:1 0 0 -0.2 0 0 -1 -0.1 0 1 0 -0.4 0 0 0 1&L,R')
        node._poll()
        wait_until(lambda: len(heads) == len(states) == 2 and all(
            transforms.can_transform(parent, child, Time()) for child in children.values()))
        stamp = Time.from_msg(states[-1].head_header.stamp)
        for side in ('left', 'right'):
            wait_until(lambda: transforms.can_transform(
                children['head'], children[side + '_hand'], stamp))
            relative_tf = transforms.lookup_transform(
                children['head'], children[side + '_hand'], stamp)
            relative_pose = getattr(states[-1], side + '_pose')
            assert (relative_tf.transform.translation.x, relative_tf.transform.translation.y,
                    relative_tf.transform.translation.z) == pytest.approx(
                        [relative_pose.position.x, relative_pose.position.y,
                         relative_pose.position.z], abs=1e-12)
            # Quaternion sign is arbitrary; compare its represented rotation.
            actual = relative_tf.transform.rotation
            expected = relative_pose.orientation
            dot = sum(getattr(actual, axis) * getattr(expected, axis) for axis in 'xyzw')
            assert abs(dot) == pytest.approx(1., abs=1e-12)

        # An old APK is usable only with explicit dynamic compatibility mode.
        # Neither mode invents a tracking-space TF or a fresh TF stamp.
        assert readers[0].buffer.accept_line(
            'I wE9ryARX: l:1 0 0 0.3 0 1 0 -0.2 0 0 1 -0.4 0 0 0 1&L')
        node._poll()
        wait_until(lambda: len(states) == 3)
        assert len(heads) == 2 and not states[-1].head_valid
        assert states[-1].left_valid == (mode == 'dynamic')
        for child in children.values():
            assert transforms.lookup_transform(parent, child, Time()).header.stamp == stamp.to_msg()
    finally:
        if executor is not None:
            executor.shutdown()
        if listener is not None:
            listener.unregister()
        if observer is not None:
            observer.destroy_node()
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
    assert readers[0].stopped
