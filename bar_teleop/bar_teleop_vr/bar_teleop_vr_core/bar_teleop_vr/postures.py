"""Joint conventions for the canonical Lite URDF and the original VR Demo.

The Demo MJCF zero posture hangs the arms down. ROS joint zero spreads them
sideways instead: its shoulder-roll origins differ by 80 degrees. Comparing
the 14 world joint axes at the mapped posture gives the same signed axes
except for the right elbow, whose ROS axis and limits have the opposite sign.
The two models have different link geometry and tool frames, so this joint
convention mapping does not assert equality of their Cartesian FK poses.
"""

import math

import numpy as np


# Per-arm order: shoulder_pitch, shoulder_roll, shoulder_yaw, elbow_pitch,
# wrist_yaw, wrist_roll, wrist_pitch. Angles are radians, not motor raw values.
DEMO_HOME = {
    'left': (0.0, -math.radians(80.0), 0.0, 0.0, 0.0, 0.0, 0.0),
    'right': (0.0, math.radians(80.0), 0.0, 0.0, 0.0, 0.0, 0.0),
}


def demo_to_ros(side, positions):
    """Map seven Demo joint angles into canonical ROS order and conventions.

    Positive shoulder yaw remains positive on both arms: the Demo's outward
    yaw is positive on the left and negative on the right. Its negative elbow
    tuck remains negative on the left and becomes positive on the right.
    No clipping is performed; a caller must enforce its actual URDF limits.
    """
    if side not in DEMO_HOME:
        raise ValueError('side must be left or right')
    q = np.asarray(positions, dtype=float)
    if q.shape != (7,) or not np.isfinite(q).all():
        raise ValueError('Demo positions must contain seven finite joint angles')
    mapped = q.copy()
    if side == 'right':
        mapped[3] *= -1.0
    mapped += np.asarray(DEMO_HOME[side])
    return mapped


def demo_tracking_posture(side, device, elbow_swivel_deg=0.):
    """Original Demo redundancy preference, not a measurement of the human elbow.

    PICO biases shoulder yaw; Quest biases all three shoulder axes. Neither
    constrains elbow flexion, so a straight reach remains available.
    """
    if device not in ('pico', 'quest'):
        raise ValueError('device must be pico or quest')
    if not math.isfinite(elbow_swivel_deg) or not -60. <= elbow_swivel_deg <= 60.:
        raise ValueError('elbow swivel must be finite and in [-60, 60] degrees')
    demo = [-.1 if device == 'quest' else 0., .02, math.radians(elbow_swivel_deg),
            -1.68, 0., 0., 0.]
    weights = np.array([1., 1., 1., 0., 0., 0., 0.] if device == 'quest'
                       else [0., 0., 1., 0., 0., 0., 0.])
    return demo_to_ros(side, demo), weights
