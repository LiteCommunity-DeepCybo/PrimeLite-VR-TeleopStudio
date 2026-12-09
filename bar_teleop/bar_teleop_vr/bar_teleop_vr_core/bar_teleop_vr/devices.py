"""Pure device conversions shared by PICO and Quest ROS input nodes.

Buttons and device reference frames follow Lite-teleop pico4ultra-v3 (29a859e)
and quest3-quest3s-v1 (cb0fdf0). Their Demo MJCF uses forward/left/up axes,
whereas lite_urdf/world_root uses left/back/up axes. Poses retain their device
reference origin but use the canonical ROS model's axes. No ROS or SDK imports
are needed.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any
from uuid import uuid4

import numpy as np


OPENXR_TO_DEMO = np.array(
    [[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
    dtype=np.float64,
)
# In lite.urdf.xacro the left shoulder is at +X, the right shoulder at -X,
# and the head camera is in front of the base at -Y. The Demo MJCF has its
# shoulders at +/-Y and its forward direction at +X: a -90 degree Z rotation
# is therefore required in addition to the original OpenXR-to-Demo bridge.
DEMO_TO_ROBOT = np.array(
    [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
    dtype=np.float64,
)
OPENXR_TO_ROBOT = DEMO_TO_ROBOT @ OPENXR_TO_DEMO


def quaternion_matrix(quaternion: Any) -> np.ndarray:
    """Return a rotation matrix from a finite, nonzero xyzw quaternion."""
    q = np.asarray(quaternion, dtype=np.float64)
    if q.shape != (4,) or not np.all(np.isfinite(q)):
        raise ValueError('Quaternion must contain four finite values')
    norm = float(np.linalg.norm(q))
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError('Zero quaternion indicates unavailable tracking')
    x, y, z, w = q / norm
    return np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w)],
        [2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w)],
        [2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)],
    ])


def matrix_quaternion(rotation: Any) -> np.ndarray:
    """Return a normalized xyzw quaternion from a valid rotation matrix."""
    r = np.asarray(rotation, dtype=np.float64)
    if r.shape != (3, 3) or not np.all(np.isfinite(r)):
        raise ValueError('Rotation must be a finite 3 x 3 matrix')
    if not np.allclose(r.T @ r, np.eye(3), atol=1e-3) or np.linalg.det(r) < 0.99:
        raise ValueError('Rotation matrix is not orthonormal')
    trace = float(np.trace(r))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2
        q = [
            (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s,
            (r[1, 0] - r[0, 1]) / s, 0.25 * s,
        ]
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(max(0.0, 1 + r[i, i] - r[j, j] - r[k, k])) * 2
        q = [0.0] * 4
        q[i] = 0.25 * s
        q[j] = (r[j, i] + r[i, j]) / s
        q[k] = (r[k, i] + r[i, k]) / s
        q[3] = (r[k, j] - r[j, k]) / s
    q = np.asarray(q, dtype=np.float64)
    return q / np.linalg.norm(q)


def pose7_matrix(pose: Any) -> np.ndarray:
    """Convert SDK [x, y, z, qx, qy, qz, qw] to an SE(3) matrix."""
    p = np.asarray(pose, dtype=np.float64)
    if p.shape != (7,) or not np.all(np.isfinite(p)):
        raise ValueError('Pose must contain seven finite values')
    transform = np.eye(4)
    transform[:3, :3] = quaternion_matrix(p[3:])
    transform[:3, 3] = p[:3]
    return transform


def validate_transform(transform: Any) -> np.ndarray:
    """Reject malformed tracking instead of silently replacing it by identity."""
    t = np.asarray(transform, dtype=np.float64)
    if t.shape != (4, 4) or not np.all(np.isfinite(t)):
        raise ValueError('Pose matrix must be finite and 4 x 4')
    if not np.allclose(t[3], [0, 0, 0, 1], atol=1e-4):
        raise ValueError('Invalid homogeneous pose matrix')
    matrix_quaternion(t[:3, :3])
    return t.copy()


def robot_pose(transform: Any) -> tuple[list[float], list[float]]:
    """Express OpenXR poses in lite_urdf left/back/up axes; return xyzw.

    Translation and orientation use the same basis change, so relative wrist
    rotations are conjugated into the same axes as Cartesian hand motion.
    This does not change the origin or freshness identity of the device frame.
    """
    t = validate_transform(transform)
    position = OPENXR_TO_ROBOT @ t[:3, 3]
    rotation = OPENXR_TO_ROBOT @ t[:3, :3] @ OPENXR_TO_ROBOT.T
    return position.tolist(), matrix_quaternion(rotation).tolist()


class HeadFrameLatch:
    """Freeze each PICO arm's head frame at the clutch's rising edge.

    A missing head pose at that edge latches world coordinates for the whole
    hold. Head tracking recovery must never switch frames midway through it.
    """

    def __init__(self, yaw_only: bool = True) -> None:
        self.yaw_only = yaw_only
        self._holding = {'left': False, 'right': False}
        self._frames: dict[str, np.ndarray | None] = {'left': None, 'right': None}

    def reset(self) -> None:
        for side in self._holding:
            self._holding[side] = False
            self._frames[side] = None

    def resolve(self, side: str, head: np.ndarray | None, hold: bool) -> np.ndarray | None:
        if not hold:
            self._holding[side] = False
            self._frames[side] = None
            return head
        if not self._holding[side]:
            self._holding[side] = True
            frame = None if head is None else validate_transform(head)
            if frame is not None and self.yaw_only:
                yaw = math.atan2(frame[0, 2], frame[2, 2])
                c, s = math.cos(yaw), math.sin(yaw)
                frame[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
            self._frames[side] = frame
        frame = self._frames[side]
        return None if frame is None else frame.copy()


def analog(value: Any) -> float:
    """Normalize Oculus tuple values and SDK scalars to finite 0..1."""
    if isinstance(value, (tuple, list)):
        value = value[0] if value else 0.0
    try:
        value = float(value)
    except (TypeError, ValueError):
        return 0.0
    return min(1.0, max(0.0, value)) if math.isfinite(value) else 0.0


def quest_buttons(raw: dict[str, Any]) -> dict[str, Any]:
    result = {key: bool(raw.get(key, False)) for key in ('X', 'Y', 'A', 'B')}
    for side, prefix in (('left', 'L'), ('right', 'R')):
        result[side + '_trigger'] = analog(raw.get(side + 'Trig', raw.get(prefix + 'Tr')))
        result[side + '_grip'] = analog(raw.get(side + 'Grip', raw.get(prefix + 'G')))
    return result


@dataclass(frozen=True)
class PoseSample:
    """Tracking-origin pose with its own acquisition time and source identity."""

    acquired_ns: int
    sequence: int
    pose: tuple[list[float], list[float]] | None = None
    reference_epoch: int = 0


@dataclass(frozen=True)
class HeadSample(PoseSample):
    """Headset tracking-origin pose, separate from the hand control reference."""


@dataclass(frozen=True)
class DeviceSample:
    """An acquisition timestamp plus one atomic source sample (poses are xyzw)."""

    acquired_ns: int
    sequence: int
    poses: dict[str, tuple[list[float], list[float]]] = field(default_factory=dict)
    buttons: dict[str, Any] = field(default_factory=dict)
    reference_epoch: int = 0
    head: HeadSample | None = None
    tracking_poses: dict[str, PoseSample] = field(default_factory=dict)


def session_frame_id(configured: str) -> str:
    """Identify one input-node lifetime, including restarts at the same epoch."""
    return f'{configured.rstrip("/")}/session_{uuid4().hex}'


def _fill_head(header: Any, pose: Any, head: PoseSample | None, frame_id: str) -> bool:
    """Clear invalid data and fill a finite headset pose without changing hands."""
    header.stamp.sec = 0
    header.stamp.nanosec = 0
    header.frame_id = f'{frame_id}/epoch_{head.reference_epoch if head else 0}'
    pose.position.x = pose.position.y = pose.position.z = 0.0
    pose.orientation.x = pose.orientation.y = pose.orientation.z = 0.0
    pose.orientation.w = 1.0
    if head is None or head.pose is None:
        return False
    try:
        position, quaternion = head.pose
        position = np.asarray(position, dtype=float)
        quaternion = np.asarray(quaternion, dtype=float)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            return False
        # Validate and normalize the orientation, preserving the head's full 6DoF.
        quaternion = matrix_quaternion(quaternion_matrix(quaternion))
        if head.acquired_ns < 0:
            return False
    except (ValueError, TypeError, OverflowError):
        return False
    header.stamp.sec = head.acquired_ns // 1_000_000_000
    header.stamp.nanosec = head.acquired_ns % 1_000_000_000
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    (pose.orientation.x, pose.orientation.y,
     pose.orientation.z, pose.orientation.w) = map(float, quaternion)
    return True


def fill_head_pose(message: Any, head: PoseSample | None, frame_id: str) -> bool:
    """Fill PoseStamped; return False when the caller must not publish it."""
    return _fill_head(message.header, message.pose, head, frame_id)


def fill_vr_state(message: Any, sample: DeviceSample, frame_id: str,
                  head_frame_id: str | None = None) -> None:
    """Fill a generated VRState without importing ROS into pure helpers."""
    message.header.stamp.sec = sample.acquired_ns // 1_000_000_000
    message.header.stamp.nanosec = sample.acquired_ns % 1_000_000_000
    message.header.frame_id = f'{frame_id}/epoch_{sample.reference_epoch}'
    # A headset must never be described as relative to its own moving pose.
    if head_frame_id is None:
        session = frame_id.partition('/session_')[2]
        head_frame_id = 'vr_head_tracking' + ('/session_' + session if session else '')
    message.head_valid = _fill_head(
        message.head_header, message.head_pose, sample.head, head_frame_id)
    for side, follow, reset in (('left', 'X', 'Y'), ('right', 'A', 'B')):
        valid = side in sample.poses
        setattr(message, side + '_valid', valid)
        setattr(message, side + '_follow', valid and bool(sample.buttons.get(follow, False)))
        setattr(message, side + '_reset', valid and bool(sample.buttons.get(reset, False)))
        for control in ('trigger', 'grip'):
            setattr(message, side + '_' + control,
                    analog(sample.buttons.get(side + '_' + control)) if valid else 0.0)
        pose = getattr(message, side + '_pose')
        pose.orientation.w = 1.0
        if valid:
            position, quaternion = sample.poses[side]
            pose.position.x, pose.position.y, pose.position.z = position
            (pose.orientation.x, pose.orientation.y,
             pose.orientation.z, pose.orientation.w) = quaternion
