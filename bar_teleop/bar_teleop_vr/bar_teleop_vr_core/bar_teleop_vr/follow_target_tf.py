"""Expose the controller's robot-space hand goals in the isolated RViz tree."""

from copy import deepcopy
import math

from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage


def follow_target_transforms(telemetry, base_link, stamp):
    """Use this tick's mapped/filtered goals, never raw device tracking poses.

    Goals are computed at the control tick, so their stamp is that tick's
    completion time. The caller must first verify input/feedback freshness and
    enabled state. Released hands and return plans have no ``desired_pose``.
    """
    transforms = []
    for side in ('left', 'right'):
        sample = telemetry.get(side, {})
        pose = sample.get('desired_pose')
        if not isinstance(pose, dict):
            continue
        position, rotation = pose.get('position', []), pose.get('orientation_xyzw', [])
        if len(position) != 3 or len(rotation) != 4:
            continue
        if not all(math.isfinite(value) for value in (*position, *rotation)):
            continue
        if abs(sum(value * value for value in rotation) - 1.0) > 1e-3:
            continue
        transform = TransformStamped()
        transform.header.stamp = deepcopy(stamp)
        transform.header.frame_id = 'vr_preview/' + base_link.strip('/')
        transform.child_frame_id = f'vr_preview/follow/{side}_hand'
        translation = transform.transform.translation
        translation.x, translation.y, translation.z = map(float, position)
        quaternion = transform.transform.rotation
        quaternion.x, quaternion.y, quaternion.z, quaternion.w = map(float, rotation)
        transforms.append(transform)
    return TFMessage(transforms=transforms)
