"""Validate coherent hardware snapshots from the joint state broadcaster.

The new Lite driver exports only ``position``/``velocity``/``effort`` state
interfaces, so the ``sensor_msgs/JointState`` broadcast by
``joint_state_broadcaster`` is the sole feedback source. Host receipt freshness
comes from the message header stamp (``source_age_s``), matching the reference
``lite_calibration``; the per-joint ``feedback_age_s``/``feedback_sequence``
metadata no longer exists.

Source regression (a restarted driver/broadcaster) and reset are detected by
the callers through the publisher identity and the monotonic header stamp, not
through a per-joint sequence number.
"""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class FeedbackSnapshot:
    names: tuple
    positions: tuple
    velocities: tuple
    efforts: tuple
    acquired_at: float


class HardwareFeedback:
    """Require finite complete JointState samples with a fresh host stamp."""

    def __init__(self, joint_names, timeout_s):
        self.names = tuple(joint_names)
        if (not self.names or len(set(self.names)) != len(self.names)
                or not math.isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError('invalid hardware feedback inventory or timeout')
        self.timeout_s = timeout_s

    def accept(self, message, *, now, source_age_s=0.0):
        if (not math.isfinite(now) or not math.isfinite(source_age_s)
                or source_age_s < 0):
            raise ValueError('invalid hardware feedback receipt time')
        names = list(message.name)
        positions = list(message.position)
        velocities = list(message.velocity) if getattr(message, 'velocity', None) else []
        efforts = list(message.effort) if getattr(message, 'effort', None) else []
        if (len(names) != len(positions) or len(set(names)) != len(names)
                or not set(self.names).issubset(names)):
            raise ValueError('incomplete or duplicate hardware feedback')
        if (velocities and len(velocities) != len(names)
                or efforts and len(efforts) != len(names)):
            raise ValueError('malformed hardware feedback')
        if not velocities:
            velocities = [0.0] * len(names)
        if not efforts:
            efforts = [0.0] * len(names)
        by_name = dict(zip(names, zip(positions, velocities, efforts)))
        acquired = now - source_age_s
        if now - acquired > self.timeout_s:
            raise ValueError('hardware CAN feedback timeout')
        samples = []
        for name in self.names:
            position, velocity, effort = by_name[name]
            try:
                position = float(position)
                velocity = float(velocity)
                effort = float(effort)
            except (TypeError, ValueError):
                raise ValueError(f'{name}: missing hardware feedback metadata') from None
            if not all(math.isfinite(value) for value in (position, velocity, effort)):
                raise ValueError(f'{name}: nonfinite hardware feedback')
            samples.append((position, velocity, effort))
        return FeedbackSnapshot(
            self.names, tuple(value[0] for value in samples),
            tuple(value[1] for value in samples), tuple(value[2] for value in samples),
            acquired)
