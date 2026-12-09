"""Run the optional Cartesian policy source against each real ROS wire contract."""

import time
import uuid

import pytest

from bar_teleop_vr.follow_target_tf import follow_target_transforms
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_msgs.msg import TFMessage


@pytest.mark.parametrize('wire_type', ['tf2', 'move_targets'])
def test_policy_preserves_coordinates_and_source_stamp_and_rejects_replay(wire_type):
    pytest.importorskip('dcpolicy')
    move = pytest.importorskip('move_msgs.msg', reason='external Lite Move Controller interfaces')
    from bar_teleop_vr.abc_policy_source_node import VrPolicySourceNode
    transport = TFMessage if wire_type == 'tf2' else move.MoveTargetArray
    ctx = Context()
    rclpy.init(context=ctx)
    ns = '/abc_' + uuid.uuid4().hex[:8]
    node = VrPolicySourceNode(context=ctx, namespace=ns, parameter_overrides=[
        Parameter('task_target_topic', value=ns + '/task_target'),
        Parameter('status_topic', value=ns + '/status')])
    peer = Node('mock_mc', context=ctx, namespace=ns)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    ex.add_node(peer)
    try:
        received = []
        peer.create_subscription(transport, 'task_target', received.append, 1)
        status_pub = peer.create_publisher(move.MoveStatus, 'status', 1)
        feed = peer.create_publisher(TFMessage, 'vr/policy_follow_targets', 1)
        status = move.MoveStatus(state=move.MoveStatus.STATE_RUNNING, bridge_mode=2,
                                 arms=['left', 'right'], bridge_authorized=True)
        end = time.monotonic() + 3
        while time.monotonic() < end and (node.output is None
                                           or node.output.get_subscription_count() == 0):
            ex.spin_once(timeout_sec=.01)
        assert node.output is not None and node.transport is transport
        pose = {'position': [.2, .3, .4], 'orientation_xyzw': [0., 0., 0., 1.]}
        telemetry = {side: {'desired_pose': pose} for side in ('left', 'right')}

        def pump(condition, timeout):
            deadline = time.monotonic() + timeout
            while not condition() and time.monotonic() < deadline:
                ex.spin_once(timeout_sec=.005)

        def sample():
            return follow_target_transforms(telemetry, 'world_root', peer.get_clock().now().to_msg())

        feed.publish(sample())
        pump(lambda: bool(received), .03)
        assert not received
        status.header.stamp = peer.get_clock().now().to_msg()
        status_pub.publish(status)
        pump(lambda: node.status is not None, .5)
        goal = sample()
        feed.publish(goal)
        pump(lambda: bool(received), .15)
        assert len(received) == 1
        if transport is TFMessage:
            for actual, original in zip(received[0].transforms, goal.transforms, strict=True):
                assert actual.header.stamp == original.header.stamp
                assert actual.header.frame_id == 'world_root'
                side = original.child_frame_id.split('/')[-1].split('_')[0]
                assert actual.child_frame_id == 'gripper_' + side
                assert actual.transform == original.transform
        else:
            for actual, original in zip(received[0].targets, goal.transforms, strict=True):
                assert actual.header.stamp == original.header.stamp
                assert actual.frame_id == 'world_root' and actual.target_type == actual.TARGET_POSE
                assert [actual.position.x, actual.position.y, actual.position.z] == pose['position']
                assert actual.orientation == original.transform.rotation
        feed.publish(goal)
        pump(lambda: len(received) > 1, .03)
        assert len(received) == 1
        status.bridge_authorized = False
        status.header.stamp = peer.get_clock().now().to_msg()
        status_pub.publish(status)
        pump(lambda: not node.status.bridge_authorized, .15)
        feed.publish(sample())
        pump(lambda: len(received) > 1, .03)
        assert len(received) == 1
    finally:
        ex.remove_node(node)
        ex.remove_node(peer)
        node.destroy_node()
        peer.destroy_node()
        ex.shutdown()
        rclpy.shutdown(context=ctx)
