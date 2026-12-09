"""Validate coherent hardware snapshots with host CAN receipt metadata.

JointState publication stamps alone cannot distinguish cached motor values from
new CAN status. The driver exposes each sample's sequence and host receipt age
on DynamicJointState. This proves host receipt, not the device sampling time.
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
    """Require finite complete samples; repeated sequences never renew freshness."""

    FIELDS = ('position', 'velocity', 'effort', 'feedback_age_s', 'feedback_sequence')

    def __init__(self, joint_names, timeout_s):
        self.names = tuple(joint_names)
        if (not self.names or len(set(self.names)) != len(self.names)
                or not math.isfinite(timeout_s) or timeout_s <= 0):
            raise ValueError('invalid hardware feedback inventory or timeout')
        self.timeout_s = timeout_s
        self._samples = {}

    def accept(self, message, *, now, source_age_s=0.0):
        if (not math.isfinite(now) or not math.isfinite(source_age_s)
                or source_age_s < 0):
            raise ValueError('invalid hardware feedback receipt time')
        names, interfaces = message.joint_names, message.interface_values
        if (len(names) != len(interfaces) or len(set(names)) != len(names)
                or not set(self.names).issubset(names)):
            raise ValueError('incomplete or duplicate hardware feedback')
        by_name = dict(zip(names, interfaces))
        pending, samples = {}, []
        for name in self.names:
            item = by_name[name]
            if (len(item.interface_names) != len(item.values)
                    or len(set(item.interface_names)) != len(item.interface_names)):
                raise ValueError(f'{name}: malformed hardware interfaces')
            fields = dict(zip(item.interface_names, item.values))
            try:
                position, velocity, effort, age, sequence = (
                    float(fields[key]) for key in self.FIELDS)
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError(f'{name}: missing hardware feedback metadata') from exc
            if not all(math.isfinite(value) for value in
                       (position, velocity, effort, age, sequence)):
                raise ValueError(f'{name}: nonfinite hardware feedback')
            if age < 0 or sequence < 1 or sequence > 2**53 or not sequence.is_integer():
                raise ValueError(f'{name}: invalid hardware sample age or sequence')
            reported_acquired = now - source_age_s - age
            acquired = reported_acquired
            values = (position, velocity, effort)
            previous = self._samples.get(name)
            if previous is not None:
                old_sequence, old_acquired, old_values = previous
                if sequence < old_sequence:
                    # Preserve the accepted history across rejected callbacks.
                    # A restarted driver needs a new VR session and validator.
                    raise ValueError(
                        f'{name}: hardware feedback sequence regressed; restart VR session')
                if sequence == old_sequence:
                    if values != old_values:
                        raise ValueError(
                            f'{name}: cached hardware sample changed without sequence')
                    # Clock conversion jitter cannot change a sample's fixed
                    # receipt identity. Still check the newly reported age.
                    acquired = old_acquired
                else:
                    # A new receipt must not move the projected snapshot
                    # clock backward when host clock conversion jitters.
                    acquired = max(old_acquired, reported_acquired)
            if (now - reported_acquired > self.timeout_s
                    or now - acquired > self.timeout_s):
                raise ValueError(f'{name}: hardware CAN feedback timeout')
            pending[name] = (sequence, acquired, values)
            samples.append(values)
        self._samples.update(pending)
        return FeedbackSnapshot(
            self.names, tuple(value[0] for value in samples),
            tuple(value[1] for value in samples), tuple(value[2] for value in samples),
            min(value[1] for value in pending.values()))
