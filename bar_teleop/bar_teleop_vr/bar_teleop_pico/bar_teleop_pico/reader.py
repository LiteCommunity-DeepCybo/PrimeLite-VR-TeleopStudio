"""PICO XRoboToolkit adapter with source-timestamp freshness and clutch frames.

Device conventions: Lite-teleop pico4ultra-v3, commit 29a859e6fe2746e0.
The SDK extension is loaded only by the executable, so unit tests need no SDK.
"""

from __future__ import annotations

import math
import time
from typing import Any

from bar_teleop_vr.devices import (
    analog, DeviceSample, HeadFrameLatch, HeadSample, PoseSample, pose7_matrix, robot_pose,
)
import numpy as np


class PicoReader:
    """Poll atomic native snapshots without making cached poses look fresh.

    The SDK timestamp is device-clock nanoseconds, not ROS epoch time. The ROS
    acquisition stamp is the local observation time minus the greatest native
    receipt age of the valid controllers in that snapshot. Observing a cached
    controller alongside a newer head/other hand must not extend its watchdog.
    """

    def __init__(
        self, sdk: Any, *, world_frame: bool = False, head_yaw_only: bool = True,
        source_timeout_s: float = 0.15,
    ) -> None:
        if (not callable(getattr(sdk, 'get_snapshot', None)) or
                getattr(sdk, 'SNAPSHOT_API_VERSION', 0) < 1):
            raise RuntimeError(
                'Legacy XRoboToolkit binding lacks atomic get_snapshot(); install '
                'bar_teleop_pico/vendor/xrobotoolkit_sdk with the ROS Python interpreter')
        if not math.isfinite(source_timeout_s) or source_timeout_s <= 0:
            raise ValueError('source_timeout_s must be finite and positive')
        self.sdk = sdk
        self.world_frame = world_frame
        self.source_timeout_s = source_timeout_s
        self._latch = HeadFrameLatch(yaw_only=head_yaw_only)
        self._last_timestamp: int | None = None
        self._last_sequence: int | None = None
        self._last_epoch: int | None = None
        self._last_arrival = float('-inf')
        self._reference_epoch = 0
        self._previous_valid = {'left': False, 'right': False}
        self._last_common_source: int | None = None
        self._last_controls: tuple[tuple[bool, bool], ...] | None = None
        self.head_sample: HeadSample | None = None
        self._head_sequence = 0
        self._head_reference_epoch = 0
        self._head_source_timestamp: int | None = None
        self._head_native_identity: tuple[int, int, int] | None = None
        self.tracking_samples: dict[str, PoseSample] = {}
        self._tracking_hand_sequences = {'left_hand': 0, 'right_hand': 0}
        self._tracking_hand_sources: dict[str, int | None] = {
            'left_hand': None, 'right_hand': None,
        }

    def _fresh_pose(self, state: Any, *, require_controls: bool = False) -> np.ndarray | None:
        if not isinstance(state, dict) or not bool(state.get('valid', False)):
            return None
        if require_controls and not state.get('controls_valid', True):
            return None
        try:
            age = float(state['age_s'])
            if not math.isfinite(age) or not 0 <= age <= self.source_timeout_s:
                return None
            if int(state['source_timestamp_ns']) <= 0:
                return None
            return pose7_matrix(state['pose'])
        except (ValueError, TypeError, KeyError):
            return None

    def _update_head(self, snapshot: dict[str, Any], acquired_ns: int) -> bool:
        """Observe head freshness independently of the controller watchdog.

        Native snapshots can advance for either hand alone. Only a new head
        source timestamp obtains a new valid head sample; polling the same
        source retains its original ROS stamp. Expiry is checked on every poll,
        including when the global snapshot sequence has not changed.
        """
        identity = (
            int(snapshot['epoch']), int(snapshot['sequence']),
            int(snapshot['source_timestamp_ns']),
        )
        previous = self._head_native_identity
        restarted = previous is not None and (
            identity[0] != previous[0] or identity[1] < previous[1] or
            identity[2] < previous[2]
        )
        self._head_native_identity = identity
        if restarted:
            self._head_reference_epoch += 1
            self._head_source_timestamp = None

        state = snapshot.get('head', {})
        head = self._fresh_pose(state)
        if head is not None:
            timestamp = int(state['source_timestamp_ns'])
            if self._head_source_timestamp is None or timestamp > self._head_source_timestamp:
                self._head_source_timestamp = timestamp
                self._head_sequence += 1
                stamp = acquired_ns - math.ceil(float(state['age_s']) * 1_000_000_000)
                self.head_sample = HeadSample(
                    acquired_ns=stamp, sequence=self._head_sequence,
                    pose=robot_pose(head), reference_epoch=self._head_reference_epoch,
                )
                return restarted
            if (timestamp == self._head_source_timestamp and self.head_sample is not None
                    and self.head_sample.pose is not None):
                return restarted

        # A lost, malformed, or regressing head does not affect either hand.
        # Publish no PoseStamped while invalid, and do not resurrect an expired
        # acquisition merely because a repeated snapshot reports a smaller age.
        if (self.head_sample is None or self.head_sample.pose is not None or restarted):
            self._head_sequence += 1
            self.head_sample = HeadSample(
                acquired_ns=acquired_ns, sequence=self._head_sequence,
                reference_epoch=self._head_reference_epoch,
            )
        return restarted

    def _update_tracking_hands(
        self, snapshot: dict[str, Any], acquired_ns: int, restarted: bool,
    ) -> None:
        """Keep raw tracking poses separate from per-arm clutch coordinates.

        Each hand has its own acquisition identity and age, even when the
        conservative combined control sample cannot advance. A hand needs no
        current head pose to report its native tracking-origin transform.
        """
        for side in ('left', 'right'):
            name = side + '_hand'
            if restarted:
                self._tracking_hand_sources[name] = None
            state = snapshot.get(side, {})
            transform = self._fresh_pose(state)
            previous_source = self._tracking_hand_sources[name]
            previous_sample = self.tracking_samples.get(name)
            if transform is not None:
                timestamp = int(state['source_timestamp_ns'])
                if previous_source is None or timestamp > previous_source:
                    self._tracking_hand_sources[name] = timestamp
                    self._tracking_hand_sequences[name] += 1
                    self.tracking_samples[name] = PoseSample(
                        acquired_ns=acquired_ns - math.ceil(float(state['age_s']) * 1_000_000_000),
                        sequence=self._tracking_hand_sequences[name],
                        pose=robot_pose(transform), reference_epoch=self._head_reference_epoch,
                    )
                    continue
                if (timestamp == previous_source and previous_sample is not None
                        and previous_sample.pose is not None):
                    continue
            if previous_sample is None or previous_sample.pose is not None or restarted:
                self._tracking_hand_sequences[name] += 1
                self.tracking_samples[name] = PoseSample(
                    acquired_ns=acquired_ns, sequence=self._tracking_hand_sequences[name],
                    reference_epoch=self._head_reference_epoch,
                )

    def read(self, acquired_ns: int, now_monotonic: float | None = None) -> DeviceSample | None:
        now = time.monotonic() if now_monotonic is None else now_monotonic
        source_gap = (
            self._last_sequence is not None and
            now - self._last_arrival > self.source_timeout_s
        )
        snapshot = self.sdk.get_snapshot()
        tracking_restarted = self._update_head(snapshot, acquired_ns)
        self.tracking_samples['head'] = self.head_sample
        self._update_tracking_hands(snapshot, acquired_ns, tracking_restarted)
        sequence = int(snapshot['sequence'])
        timestamp = int(snapshot['source_timestamp_ns'])
        epoch = int(snapshot['epoch'])
        if sequence <= 0 or sequence == self._last_sequence:
            return None
        restarted = (
            (self._last_timestamp is not None and timestamp < self._last_timestamp) or
            (self._last_sequence is not None and sequence < self._last_sequence) or
            (self._last_epoch is not None and epoch != self._last_epoch)
        )
        self._last_timestamp = timestamp
        self._last_sequence = sequence
        self._last_epoch = epoch
        self._last_arrival = now
        if restarted or source_gap:
            self._latch.reset()
            self._reference_epoch += 1
            self._previous_valid = {'left': False, 'right': False}
            self._last_common_source = None
            self._last_controls = None
            # An invalid transition must reach the core even if the native
            # disconnect and first new data were coalesced between polls.
            return DeviceSample(
                acquired_ns=acquired_ns, sequence=sequence,
                reference_epoch=self._reference_epoch, head=self.head_sample)
        head = self._fresh_pose(snapshot.get('head')) if not self.world_frame else None
        controllers = {
            side: self._fresh_pose(snapshot.get(side), require_controls=True)
            for side in ('left', 'right')
        }
        validity = {side: controller is not None for side, controller in controllers.items()}
        controls = tuple(
            (bool(snapshot[side].get('primary', False)),
             bool(snapshot[side].get('secondary', False))) if validity[side] else (False, False)
            for side in ('left', 'right')
        )
        controls_changed = self._last_controls is not None and controls != self._last_controls
        self._last_controls = controls
        tracking_lost = any(
            self._previous_valid[side] and not validity[side] for side in validity
        )
        self._previous_valid = validity
        if tracking_lost:
            self._latch.reset()
            self._reference_epoch += 1
            self._last_common_source = None
            return DeviceSample(
                acquired_ns=acquired_ns, sequence=sequence,
                reference_epoch=self._reference_epoch, head=self.head_sample)
        common_source = min(
            (int(snapshot[side]['source_timestamp_ns'])
             for side in validity if validity[side]), default=None,
        )
        if (common_source is not None and self._last_common_source is not None and
                common_source <= self._last_common_source):
            if controls_changed:
                # Do not lose a clutch/reset edge while an older valid side
                # prevents a complete new input sample. Persist a new reference
                # epoch so even a dropped invalid packet cannot preserve anchors.
                self._latch.reset()
                self._reference_epoch += 1
                self._last_common_source = None
                return DeviceSample(
                    acquired_ns=acquired_ns, sequence=sequence,
                    reference_epoch=self._reference_epoch, head=self.head_sample)
            return None
        poses = {}
        pose_ages = []
        buttons = {}
        for side, follow, reset in (('left', 'X', 'Y'), ('right', 'A', 'B')):
            side_state = snapshot.get(side, {})
            controller = controllers[side]
            valid = controller is not None
            buttons[follow] = valid and bool(side_state.get('primary', False))
            buttons[reset] = valid and bool(side_state.get('secondary', False))
            for control in ('trigger', 'grip'):
                buttons[side + '_' + control] = analog(side_state.get(control)) if valid else 0.0
            # Resolve even if the controller is missing, so release edges always
            # clear the previous frozen head frame.
            frame = (
                self._latch.resolve(side, head, buttons[follow]) if not self.world_frame else None
            )
            try:
                if controller is None:
                    continue
                if frame is not None:
                    controller = np.linalg.solve(frame, controller)
                poses[side] = robot_pose(controller)
                pose_ages.append(float(side_state['age_s']))
            except (ValueError, TypeError, np.linalg.LinAlgError):
                pass
        acquired_ns -= math.ceil(max(pose_ages, default=0.0) * 1_000_000_000)
        if poses:
            self._last_common_source = common_source
        return DeviceSample(
            acquired_ns=acquired_ns, sequence=sequence, poses=poses, buttons=buttons,
            reference_epoch=self._reference_epoch, head=self.head_sample)
