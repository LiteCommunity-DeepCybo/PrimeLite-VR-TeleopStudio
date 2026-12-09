"""Head publication is independent of controller publication and its watchdog."""

import os
import sys
import time
from types import ModuleType, SimpleNamespace
import uuid

import pytest

rclpy = pytest.importorskip('rclpy')
messages = pytest.importorskip('bar_msgs.msg')
if not hasattr(messages, 'VRState') or not hasattr(messages.VRState(), 'head_header'):
    pytest.skip('build and source bar_msgs with the head interface first', allow_module_level=True)

from bar_teleop_pico.pico_input import PicoInput
from bar_teleop_vr.devices import DeviceSample, HeadSample
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def test_poll_publishes_new_head_even_when_no_controller_sample_is_available():
    head = HeadSample(900_000_000, 1, ([1., 2., 3.], [0., 0., 0., 1.]))
    pending = [None]
    reader = SimpleNamespace(head_sample=head, tracking_samples={}, read=lambda now: pending[0])
    hands, heads, errors = [], [], []
    node = SimpleNamespace(
        _reader=reader,
        _tracking_tf=SimpleNamespace(publish=lambda samples, now: None),
        _publisher=SimpleNamespace(publish=hands.append),
        _head_publisher=SimpleNamespace(publish=heads.append),
        _frame_id='vr_tracking/session_hands',
        _head_frame_id='vr_head_tracking/session_head',
        _last_head_sequence=0,
        _last_error='',
        get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_000_000_000)),
        get_logger=lambda: SimpleNamespace(error=errors.append),
    )
    PicoInput._poll(node)
    assert not errors
    assert len(heads) == 1 and not hands
    assert heads[0].header.stamp.nanosec == 900_000_000
    assert heads[0].header.frame_id == 'vr_head_tracking/session_head/epoch_0'
    assert heads[0].pose.position.x == 1.0

    # A new timer tick cannot re-stamp or re-publish the cached head.
    PicoInput._poll(node)
    assert len(heads) == 1 and not hands
    reader.head_sample = HeadSample(1_000_000_000, 2)
    PicoInput._poll(node)
    assert len(heads) == 1 and not hands  # Invalid head has no PoseStamped.

    reader.head_sample = HeadSample(990_000_000, 3, head.pose, reference_epoch=1)
    pending[0] = DeviceSample(
        acquired_ns=980_000_000, sequence=4,
        poses={'left': ([0., 0., 0.], [0., 0., 0., 1.])},
        head=reader.head_sample,
    )
    PicoInput._poll(node)
    assert not errors
    assert len(heads) == 2 and len(hands) == 1
    message = hands[0]
    assert message.header.stamp.nanosec == 980_000_000
    assert message.header.frame_id == 'vr_tracking/session_hands/epoch_0'
    assert message.head_header.stamp.nanosec == 990_000_000
    assert message.head_header.frame_id == 'vr_head_tracking/session_head/epoch_1'
    assert message.head_valid and message.left_valid


def test_real_dds_head_only_updates_do_not_republish_hands(tmp_path, monkeypatch):
    """Exercise the actual input node and generated ROS serialization locally."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    sdk = ModuleType('pico_head_fake_sdk_' + uuid.uuid4().hex)
    sdk.SNAPSHOT_API_VERSION = 1
    sdk.init = lambda: None
    sdk.close = lambda: None
    sdk.sequence = 1
    sdk.head_source = 1
    sdk.hand_source = 1
    sdk.head_valid = True
    sdk.head_age = 0.0
    sdk.hand_age = 0.0
    sdk.head_position = [0.1, 1.5, -0.5]

    def snapshot():
        def state(position, source, age, valid=True):
            return dict(pose=position + [0, 0, 0, 1], valid=valid, age_s=age,
                        source_timestamp_ns=source, primary=False, secondary=False)
        return dict(
            sequence=sdk.sequence, epoch=0, source_timestamp_ns=sdk.sequence,
            head=state(sdk.head_position, sdk.head_source, sdk.head_age, sdk.head_valid),
            left=state([0.3, 1.0, -0.4], sdk.hand_source, sdk.hand_age),
            right={},
        )

    sdk.get_snapshot = snapshot
    monkeypatch.setitem(sys.modules, sdk.__name__, sdk)
    namespace = '/pico_head_dds_' + uuid.uuid4().hex[:8]
    # Use a separate local domain as well as unique topics, avoiding any running
    # robot's ROS graph. SDK import is the fake module above, never real hardware.
    rclpy.init(args=[
        '--ros-args', '-r', '__ns:=' + namespace,
        '-p', 'sdk_module:=' + sdk.__name__, '-p', 'source_timeout_s:=10.0',
    ], domain_id=41 + os.getpid() % 40)
    source = sink = executor = tf_listener = None
    try:
        source = PicoInput()
        for timer in source.timers:
            timer.cancel()  # Poll explicitly to make publication counts exact.
        sink = Node('head_pose_sink', namespace=namespace, use_global_arguments=False)
        executor = SingleThreadedExecutor()
        executor.add_node(source)
        executor.add_node(sink)
        heads, hands = [], []
        sink.create_subscription(PoseStamped, 'vr/head_pose', heads.append, qos_profile_sensor_data)
        sink.create_subscription(messages.VRState, 'vr/input', hands.append, qos_profile_sensor_data)
        tf_buffer = Buffer()
        tf_listener = TransformListener(tf_buffer, sink, spin_thread=False)
        frame_prefix = namespace.lstrip('/') + '/pico'
        head_child, left_child = frame_prefix + '/head', frame_prefix + '/left_hand'

        def wait_for(predicate, timeout=2.0):
            deadline = time.monotonic() + timeout
            while not predicate() and time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            assert predicate()

        def drain():
            deadline = time.monotonic() + 0.05
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.005)

        wait_for(lambda: source._head_publisher.get_subscription_count() == 1 and
                 source._publisher.get_subscription_count() == 1 and
                 source.count_subscribers('/tf') == 1)
        source._poll()
        wait_for(lambda: len(heads) == 1 and len(hands) == 1)
        assert heads[0].pose.position.x == pytest.approx(-0.1)
        assert heads[0].pose.position.y == pytest.approx(-0.5)
        assert heads[0].pose.position.z == pytest.approx(1.5)
        assert hands[0].head_valid and hands[0].left_valid
        assert hands[0].head_header == heads[0].header
        tracking_frame = heads[0].header.frame_id
        wait_for(lambda: tf_buffer.can_transform(tracking_frame, head_child, Time()) and
                 tf_buffer.can_transform(tracking_frame, left_child, Time()))
        head_tf = tf_buffer.lookup_transform(tracking_frame, head_child, Time())
        left_tf = tf_buffer.lookup_transform(tracking_frame, left_child, Time())
        assert head_tf.header == heads[0].header
        assert head_tf.transform.translation.x == pytest.approx(-0.1)
        assert left_tf.transform.translation.x == pytest.approx(-0.3)
        assert left_tf.transform.translation.y == pytest.approx(-0.4)
        assert left_tf.transform.translation.z == pytest.approx(1.0)
        assert left_tf.transform.translation.x != pytest.approx(hands[0].left_pose.position.x)
        initial_left_stamp = left_tf.header.stamp

        sdk.sequence = sdk.head_source = 2
        sdk.head_position = [0.4, 1.6, -0.6]
        sdk.hand_age = 0.02
        source._poll()
        wait_for(lambda: len(heads) == 2)
        drain()
        assert len(hands) == 1  # A new head cannot refresh the hand watchdog.
        assert heads[-1].pose.position.x == pytest.approx(-0.4)
        latest_head = heads[-1]
        assert tf_buffer.lookup_transform(
            tracking_frame, head_child, Time()).header.stamp == latest_head.header.stamp
        assert tf_buffer.lookup_transform(
            tracking_frame, left_child, Time()).header.stamp == initial_left_stamp

        source._poll()
        drain()
        assert len(heads) == 2 and len(hands) == 1  # No cache re-publication.

        sdk.sequence = sdk.hand_source = 3
        sdk.hand_age = 0.0
        sdk.head_age = 0.05
        source._poll()
        wait_for(lambda: len(hands) == 2)
        drain()
        assert len(heads) == 2
        assert hands[-1].head_header == latest_head.header
        assert hands[-1].head_pose == latest_head.pose
        assert hands[-1].header.stamp != latest_head.header.stamp
        assert hands[-1].header.frame_id != latest_head.header.frame_id
        assert tf_buffer.lookup_transform(
            tracking_frame, left_child, Time()).header.stamp == hands[-1].header.stamp
        assert tf_buffer.lookup_transform(
            tracking_frame, head_child, Time()).header.stamp == latest_head.header.stamp

        sdk.sequence = sdk.hand_source = 4
        sdk.head_valid = False
        source._poll()
        wait_for(lambda: len(hands) == 3)
        drain()
        assert not hands[-1].head_valid and hands[-1].left_valid
        assert len(heads) == 2
        # tf2 retains the last transform; invalid tracking stops updates rather
        # than falsely refreshing that cached transform or deleting its history.
        assert tf_buffer.lookup_transform(
            tracking_frame, head_child, Time()).header.stamp == latest_head.header.stamp
        latest_left_stamp = tf_buffer.lookup_transform(
            tracking_frame, left_child, Time()).header.stamp

        sdk.sequence = sdk.head_source = 5
        sdk.head_valid = True
        sdk.head_age = 0.0
        source._poll()
        wait_for(lambda: len(heads) == 3)
        drain()
        assert len(hands) == 3
        assert tf_buffer.lookup_transform(
            tracking_frame, head_child, Time()).header.stamp == heads[-1].header.stamp
        assert tf_buffer.lookup_transform(
            tracking_frame, left_child, Time()).header.stamp == latest_left_stamp
    finally:
        if executor is not None:
            executor.shutdown()
        if tf_listener is not None:
            tf_listener.unregister()
        if sink is not None:
            sink.destroy_node()
        if source is not None:
            source.destroy_node()
        rclpy.shutdown()
