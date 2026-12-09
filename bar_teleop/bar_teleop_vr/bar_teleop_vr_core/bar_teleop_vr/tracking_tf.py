"""Broadcast source-stamped VR tracking poses, independent of retargeted hands."""

from __future__ import annotations

import math
import re

from bar_teleop_vr.devices import fill_head_pose, PoseSample
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster


_FRAME = re.compile(r'[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*\Z')


class TrackingTFBroadcaster:
    """A cached/invalid pose never obtains a new TF timestamp.

    The parent is the same session/epoch frame as the headset PoseStamped.
    Children have stable names for tf2 consumers; a reference change requires
    the consumer to discard its old tracking calibration and buffered history.
    """

    def __init__(self, node, *, device: str, reference_frame: str) -> None:
        node.declare_parameter('publish_tf', True)
        node.declare_parameter('tf_frame_prefix', '')
        configured = str(node.get_parameter('tf_frame_prefix').value).strip('/')
        self.prefix = configured or '/'.join(filter(None, (
            node.get_namespace().strip('/'), device)))
        for label, frame in (('tf_frame_prefix', self.prefix),
                             ('head_frame_id', reference_frame)):
            if not _FRAME.fullmatch(frame):
                raise ValueError(f'{label} must contain nonempty TF frame components: {frame!r}')
        self.reference_frame = reference_frame
        timeout = float(node.get_parameter('source_timeout_s').value)
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('source_timeout_s must be finite and positive')
        self._timeout_ns = int(timeout * 1_000_000_000)
        self._broadcaster = (
            TransformBroadcaster(node) if bool(node.get_parameter('publish_tf').value) else None)
        self._seen: dict[str, tuple[int, int]] = {}
        self._sent: dict[str, tuple[int, int]] = {}

    def publish(self, samples: dict[str, PoseSample], now_ns: int) -> None:
        if self._broadcaster is None:
            return
        transforms = []
        for name in ('head', 'left_hand', 'right_hand'):
            sample = samples.get(name)
            if sample is None:
                continue
            identity = (sample.reference_epoch, sample.sequence)
            if self._seen.get(name) == identity:
                continue
            self._seen[name] = identity
            age_ns = now_ns - sample.acquired_ns
            if age_ns < 0 or age_ns > self._timeout_ns:
                continue
            previous = self._sent.get(name)
            if (previous is not None and previous[0] == sample.reference_epoch
                    and sample.acquired_ns <= previous[1]):
                continue
            pose = PoseStamped()
            if not fill_head_pose(pose, sample, self.reference_frame):
                continue
            transform = TransformStamped()
            transform.header = pose.header
            transform.child_frame_id = self.prefix + '/' + name
            if transform.child_frame_id == transform.header.frame_id:
                raise ValueError('TF parent and child must be different frames')
            transform.transform.translation.x = pose.pose.position.x
            transform.transform.translation.y = pose.pose.position.y
            transform.transform.translation.z = pose.pose.position.z
            transform.transform.rotation = pose.pose.orientation
            transforms.append(transform)
            self._sent[name] = (sample.reference_epoch, sample.acquired_ns)
        if transforms:
            self._broadcaster.sendTransform(transforms)
