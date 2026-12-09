"""Quest control references, independent of the original packet and tracking TF.

The APK's l/r records are relative to the *moving, tilted* headset. The reader
also composes same-packet h @ l/r into tracking_poses. Control uses those world
poses in a separate, horizontal reference frozen for each clutch hold.
"""

from dataclasses import replace
import math

from bar_teleop_vr.devices import DeviceSample, matrix_quaternion, quaternion_matrix
import numpy as np


def _matrix(pose):
    if pose is None:
        raise ValueError('Missing pose')
    position, quaternion = pose
    position = np.asarray(position, dtype=float)
    if position.shape != (3,) or not np.isfinite(position).all():
        raise ValueError('Invalid position')
    result = np.eye(4)
    result[:3, 3] = position
    result[:3, :3] = quaternion_matrix(quaternion)
    return result


def _horizontal_reference(head):
    # Already in robot axes: +Z is up and -Y is forward. Do not use the
    # OpenXR Y-up HeadFrameLatch on these converted poses.
    backward = head[:2, 1]
    if np.linalg.norm(backward) < 1e-6:
        raise ValueError('Headset heading is undefined while looking vertically')
    yaw = math.atan2(-backward[0], backward[1])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    result = head.copy()
    result[:3, :3] = [[cosine, -sine, 0.], [sine, cosine, 0.], [0., 0., 1.]]
    return result


class QuestControlReference:
    """Keep each arm's control frame stable and require release after data loss."""

    def __init__(self, mode='latched', source_timeout_s=0.25):
        if mode not in ('latched', 'dynamic'):
            raise ValueError('head_reference_mode must be latched or dynamic')
        if not math.isfinite(source_timeout_s) or source_timeout_s <= 0:
            raise ValueError('source_timeout_s must be finite and positive')
        self.mode = mode
        self._timeout_ns = int(source_timeout_s * 1_000_000_000)
        self._last_source_ns = None
        self._last_sequence = None
        self._regressed = False
        self._source_epoch = None
        self._head_epoch = None
        self._expired = False
        self._epoch = 0
        self._frames = {'left': None, 'right': None}
        self._blocked = {'left': False, 'right': False}
        self._valid = {'left': False, 'right': False}

    def _invalidate(self):
        self._epoch += 1
        for side in self._frames:
            self._frames[side] = None
            self._blocked[side] = True
            self._valid[side] = False

    def expire(self, now_ns):
        """Observe silence even when polling the reader's same cached sample."""
        if (self._last_source_ns is not None and not self._expired
                and not 0 <= now_ns - self._last_source_ns <= self._timeout_ns):
            self._invalidate()
            self._expired = True

    def convert(self, sample: DeviceSample, now_ns: int):
        """Return fresh controls without mutating the head, packet, or TF poses."""
        self.expire(now_ns)
        if not 0 <= now_ns - sample.acquired_ns <= self._timeout_ns:
            return None
        if self._last_source_ns is not None:
            if (sample.acquired_ns < self._last_source_ns
                    or sample.sequence < self._last_sequence):
                if not self._regressed:
                    self._invalidate()
                    self._regressed = True
                return None
            if (sample.acquired_ns == self._last_source_ns
                    or sample.sequence == self._last_sequence):
                return None
        discontinuity = (
            self._last_source_ns is not None
            and sample.acquired_ns - self._last_source_ns > self._timeout_ns)
        source_changed = (self._source_epoch is not None
                          and sample.reference_epoch != self._source_epoch)
        head_epoch = sample.head.reference_epoch if sample.head is not None else None
        head_changed = (self.mode == 'latched' and head_epoch is not None
                        and self._head_epoch is not None and head_epoch != self._head_epoch)
        if (discontinuity and not self._expired) or source_changed or head_changed:
            self._invalidate()
        self._last_source_ns = sample.acquired_ns
        self._last_sequence = sample.sequence
        self._regressed = False
        self._source_epoch = sample.reference_epoch
        if head_epoch is not None:
            self._head_epoch = head_epoch
        self._expired = False

        head = None
        if self.mode == 'latched' and sample.head is not None:
            if (sample.head.acquired_ns == sample.acquired_ns
                    and sample.head.sequence == sample.sequence):
                try:
                    head = _matrix(sample.head.pose)
                except (TypeError, ValueError):
                    pass
        poses = {}
        lost = False
        for side, button in (('left', 'X'), ('right', 'A')):
            hold = bool(sample.buttons.get(button, False))
            try:
                hand = _matrix(sample.poses.get(side))
                if self.mode == 'latched':
                    tracked = sample.tracking_poses.get(side + '_hand')
                    if (head is None or tracked is None
                            or tracked.acquired_ns != sample.acquired_ns
                            or tracked.sequence != sample.sequence
                            or tracked.reference_epoch != head_epoch):
                        raise ValueError('Missing same-packet headset/hand tracking')
                    hand = _matrix(tracked.pose)
                # An absent controller also has no button record in the APK.
                # Only a valid tracking sample can prove the user released it.
                if not hold:
                    self._blocked[side] = False
                    self._frames[side] = None
                if self._blocked[side]:
                    raise ValueError('Release the clutch after tracking loss')
                if self.mode == 'latched':
                    reference = self._frames[side]
                    if reference is None:
                        reference = _horizontal_reference(head)
                    if hold and not self._blocked[side]:
                        self._frames[side] = reference
                    hand = np.linalg.inv(reference) @ hand
            except (TypeError, ValueError, np.linalg.LinAlgError):
                lost = lost or self._valid[side]
                self._valid[side] = False
                self._frames[side] = None
                self._blocked[side] = True
                continue
            self._valid[side] = True
            poses[side] = (hand[:3, 3].tolist(), matrix_quaternion(hand[:3, :3]).tolist())
        # Persist the loss identity: a DDS consumer may miss the invalid frame.
        if lost:
            self._epoch += 1
        return replace(sample, poses=poses, reference_epoch=self._epoch)
