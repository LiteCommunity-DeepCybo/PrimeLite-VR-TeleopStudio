"""Forward fresh follow targets to the public Cartesian Lite Move Controller input."""

import math
import time

from dcpolicy.clock import MonotonicClock
from dcpolicy.schema import ObservationSchema
from dcpolicy.source import ArmTipPose, pose_schema
from geometry_msgs.msg import TransformStamped
from integrations.lite_move_controller import MoveControllerSink, TOPIC_STATUS, TOPIC_TASK_TARGET
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage

from bar_teleop_vr.abc_pose_source import ARMS, VrFollowPoseSource, preview_frames


class FollowBatch:
    """One incoming TFMessage is one sample, with no interpolation or cached arm."""

    def __init__(self):
        self.poses = {}

    def sample(self):
        return self.poses


def read_follow_batch(message, now_ns, last_stamp, max_age_s):
    parent, children = preview_frames()
    sides = {frame: side for side, frame in children.items()}
    poses, stamps = {}, {}
    for tf in message.transforms:
        side = sides.get(tf.child_frame_id)
        if side is None or side in poses or tf.header.frame_id != parent:
            return {}, {}
        stamp = tf.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (now_ns - stamp_ns) / 1e9
        if (not 0 <= stamp.nanosec < 1_000_000_000 or stamp_ns <= last_stamp.get(side, 0)
                or not -.01 <= age < max_age_s):
            return {}, {}
        p, q = tf.transform.translation, tf.transform.rotation
        position, quat = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
        if not all(map(math.isfinite, position + quat)) or abs(math.hypot(*quat) - 1) > 1e-3:
            return {}, {}
        poses[side] = ArmTipPose(position, quat, age_s=max(age, 0.), tracked=True)
        stamps[side] = stamp
    return poses, stamps


def as_tf_message(targets, stamps):
    result = TFMessage()
    for target in targets:
        tf = TransformStamped()
        side = target['arm']
        tf.header.stamp = stamps[side]
        tf.header.frame_id = target['frame_id']
        tf.child_frame_id = f'gripper_{side}'
        p, q = tf.transform.translation, tf.transform.rotation
        p.x, p.y, p.z = target['position']
        q.x, q.y, q.z, q.w = target['orientation']
        result.transforms.append(tf)
    return result


class VrPolicySourceNode(Node):
    def __init__(self, **options):
        super().__init__('vr_policy_source', **options)
        try:
            from move_msgs.msg import MoveStatus, MoveTarget, MoveTargetArray
        except ImportError as exc:
            raise RuntimeError(
                'vr_policy_source needs move_msgs from the external Lite Move Controller. '
                'Source that ROS workspace before starting the Cartesian policy node.') from exc

        self.max_age = self.declare_parameter('max_age_s', .15).value
        self.require_both = self.declare_parameter('require_both_arms', True).value
        if not 0 < self.max_age <= .2:
            raise ValueError('max_age_s must be in (0, 0.2]')
        self.topic = self.declare_parameter('task_target_topic', TOPIC_TASK_TARGET).value
        self.target_types = {'tf2_msgs/msg/TFMessage': TFMessage,
                             'move_msgs/msg/MoveTargetArray': MoveTargetArray}
        self.move_target = MoveTarget
        self.output = self.transport = None
        self.status = None
        self.status_at = -math.inf
        self.status_stamp = 0
        self.last_stamp = {}
        self.sequence = 0
        self.batch = FollowBatch()
        self.clock = MonotonicClock('control')
        self.sources = {}
        for arms in (ARMS, ('left',), ('right',)):
            schema = pose_schema(frame='world_root', arms=arms)
            self.sources[arms] = (
                VrFollowPoseSource(self.batch, clock=self.clock, schema=schema, max_age_s=self.max_age),
                MoveControllerSink(schema, clock=self.clock, publish_pose=self._publish,
                                   read_state=lambda: None, frame_id='world_root',
                                   obs_schema=ObservationSchema(state_dims=schema.dims, frame=schema.frame)))
        self.create_subscription(
            MoveStatus, self.declare_parameter('status_topic', TOPIC_STATUS).value, self.on_status, 1)
        self.create_subscription(TFMessage, 'vr/policy_follow_targets', self.on_follow, 1)
        self.create_timer(.25, self.discover)

    def discover(self):
        subscribers = {entry.topic_type for entry in self.get_subscriptions_info_by_topic(self.topic)}
        # A mixed graph is ambiguous. Do not create an alternate writer while an
        # external trajectory source or another policy instance owns this topic.
        publishers = self.get_publishers_info_by_topic(self.topic)
        other_writer = len(publishers) > (1 if self.output else 0) or any(
            (endpoint.node_name, endpoint.node_namespace) != (self.get_name(), self.get_namespace())
            for endpoint in publishers)
        transport = self.target_types.get(next(iter(subscribers))) if len(subscribers) == 1 else None
        if other_writer:
            transport = None
        if self.transport is not transport:
            if self.output is not None:
                self.destroy_publisher(self.output)
            self.transport = transport
            self.output = self.create_publisher(transport, self.topic, 1) if transport else None

    def on_status(self, message):
        stamp = message.header.stamp
        ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.get_clock().now().nanoseconds - ns) / 1e9
        if ns <= self.status_stamp or not -.01 <= age <= .25:
            self.status = None
            return
        self.status_stamp = ns
        self.status, self.status_at = message, time.monotonic() - max(0., age)

    def on_follow(self, message):
        status = self.status
        if (self.output is None or not self.output.get_subscription_count()
                or status is None or time.monotonic() - self.status_at > .25
                or status.state not in (status.STATE_RUNNING, status.STATE_DWELL)
                or not status.bridge_authorized or status.bridge_mode != 2
                or status.bridge_arbitration_state == 'FAULT' or status.control_mode == 'gravity_compensation'):
            return
        poses, stamps = read_follow_batch(message, self.get_clock().now().nanoseconds,
                                          self.last_stamp, self.max_age)
        arms = tuple(side for side in ARMS if side in poses)
        if not arms or not set(arms).issubset(status.arms) or (self.require_both and arms != ARMS):
            return
        self.batch.poses, self.stamps = poses, stamps
        source, sink = self.sources[arms]
        packet = source.poll(None, self.clock.now())
        if packet is not None:
            sink.send(packet)
        for side, stamp in stamps.items():
            self.last_stamp[side] = stamp.sec * 1_000_000_000 + stamp.nanosec

    def _publish(self, payload):
        targets = payload['targets']
        if self.transport is TFMessage:
            self.output.publish(as_tf_message(targets, self.stamps))
            return
        self.sequence += 1
        result = self.transport()
        for target in targets:
            mt = self.move_target()
            mt.arm, mt.target_type, mt.frame_id = target['arm'], mt.TARGET_POSE, target['frame_id']
            mt.header.frame_id, mt.header.stamp = mt.frame_id, self.stamps[mt.arm]
            mt.position.x, mt.position.y, mt.position.z = target['position']
            q = mt.orientation
            q.x, q.y, q.z, q.w = target['orientation']
            mt.timeout_ms, mt.sequence = target['timeout_ms'], self.sequence
            result.targets.append(mt)
        self.output.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = VrPolicySourceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
