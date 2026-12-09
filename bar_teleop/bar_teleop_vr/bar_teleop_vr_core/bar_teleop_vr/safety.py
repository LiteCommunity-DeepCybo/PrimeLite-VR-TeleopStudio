"""Deterministic retargeting and watchdogs, independent of ROS and device SDKs."""

from collections import deque
from dataclasses import dataclass, field
import math
import time

from bar_teleop_ik.model import ARM_JOINTS, ARM_SUFFIXES, JOINTS, SIDES
from bar_teleop_ik.startup_recovery import START_MEASUREMENT_TOLERANCE
from bar_teleop_vr.original_return import OriginalReturnPlan
from bar_teleop_vr.postures import DEMO_HOME, demo_tracking_posture
from bar_teleop_vr.recovery import RECOVERABLE_STOPS, StopKind
import numpy as np
from scipy.spatial.transform import Rotation


__all__ = ['ARM_JOINTS', 'ARM_SUFFIXES', 'JOINTS', 'SIDES',
           'Settings', 'Hand', 'TeleopEngine', 'valid_transform']


@dataclass
class Settings:
    input_timeout_s: float = 0.15
    state_timeout_s: float = 0.15
    max_joint_speed: float = 0.8
    max_translation_speed: float = 0.5
    max_rotation_speed: float = 2.5
    # Guard against a mis-set duration only. The staged route is
    # time-parameterised, so a low value here would simply make the return
    # slower than the original program's.
    max_return_joint_speed: float = 3.0
    return_acceleration: float = 1.6
    return_planning_budget_s: float = 0.005
    max_gripper_speed: float = 0.03
    max_position_jump: float = 0.15
    max_rotation_jump: float = 0.8
    position_scale: float = 1.0
    filter_tau_s: float = 0.04
    return_duration_s: float = 5.0
    return_side_abduct_deg: float = 80.0
    # Staged return-to-zero (Y/B), ported from the original Lite-teleop
    # routine. A stage advances only when the measured position and velocity
    # stay inside a band for several consecutive control ticks; the last stage
    # needs a longer settle. A stage that times out or stops making progress
    # holds at the measured pose instead of pressing a target the arm cannot
    # reach. Defaults are the original program's values.
    return_arrival_tolerance_rad: float = math.radians(8.0)
    return_arrival_velocity_tolerance_rad_s: float = math.radians(5.0)
    return_final_tolerance_rad: float = math.radians(3.0)
    return_final_velocity_tolerance_rad_s: float = math.radians(1.5)
    return_stall_timeout_s: float = 1.0
    return_stall_grace_s: float = 0.8
    return_stall_velocity_tolerance_rad_s: float = math.radians(0.8)
    return_progress_epsilon_rad: float = math.radians(1.0)
    return_phase_timeout_s: float = 3.0
    return_final_timeout_s: float = 5.0
    ik_posture_weight: float = 0.1
    elbow_swivel_left: float = 0.0
    elbow_swivel_right: float = 0.0

    def __post_init__(self):
        for name, value in vars(self).items():
            if name in ('ik_posture_weight', 'elbow_swivel_left', 'elbow_swivel_right'):
                low, high = (0., 1.) if name == 'ik_posture_weight' else (-60., 60.)
                if not math.isfinite(value) or not low <= value <= high:
                    raise ValueError(f'{name} must be finite and in [{low}, {high}]')
                continue
            if name == 'return_side_abduct_deg':
                if not math.isfinite(value) or not 0.0 <= value <= 90.0:
                    raise ValueError(f'{name} must be finite and in [0, 90]')
                continue
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        if not 1.0 <= self.return_duration_s <= 30.0:
            raise ValueError('return_duration_s must be in [1, 30]')
        if self.return_planning_budget_s > .01:
            raise ValueError('return_planning_budget_s must be at most 0.01')


@dataclass
class Hand:
    pose: np.ndarray = field(default_factory=lambda: np.eye(4))
    valid: bool = False
    follow: bool = False
    reset: bool = False
    trigger: float = 0.0
    grip: float = 0.0


@dataclass
class _ReturnMotionSample:
    acquired_at: float
    first: np.ndarray
    latest: np.ndarray
    minimum: np.ndarray
    maximum: np.ndarray
    travel: np.ndarray


def valid_transform(pose):
    matrix = np.asarray(pose, dtype=float)
    return (
        matrix.shape == (4, 4) and np.isfinite(matrix).all()
        and np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6)
        and np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5)
        and abs(np.linalg.det(matrix[:3, :3]) - 1.0) < 1e-5
    )


class TeleopEngine:
    """Hold-to-follow relative pose mapping with explicit rearming after faults.

    Inputs carry local monotonic receipt times. The ROS wrapper separately rejects
    stale/out-of-order source timestamps, including delayed DDS samples.
    """

    def __init__(self, chains, joint_names, *, hardware=False, settings=None, home_positions=None,
                 collision_checker=None, posture_device=None):
        self.chains = chains
        self.names = list(joint_names)
        if (len(set(self.names)) != len(self.names)
                or set(self.names) not in (set(ARM_JOINTS), set(JOINTS))):
            raise ValueError('joint_names must contain exactly the 14 arm or 16 teleop joints')
        self.indices = {
            side: [self.names.index(f'{side}_{suffix}') for suffix in ARM_SUFFIXES]
            for side in SIDES
        }
        self.hardware = hardware
        # Full-body model guard for ordinary X/A follow and gripper steps.
        # The ported staged return is still a separate, uncertified path.
        self.collision_checker = collision_checker
        home_positions = DEMO_HOME if home_positions is None else home_positions
        self.home_positions = {side: np.asarray(q, dtype=float).copy()
                               for side, q in home_positions.items()}
        if (set(self.home_positions) != set(SIDES)
                or any(q.shape != (7,) or not np.isfinite(q).all()
                       for q in self.home_positions.values())):
            raise ValueError('home_positions must contain two finite seven-joint poses')
        self.cfg = settings or Settings()
        if posture_device not in (None, 'pico', 'quest'):
            raise ValueError('posture_device must be pico, quest or None')
        self.posture_device = posture_device
        self.posture_preferences = {}
        if posture_device is not None:
            for side in SIDES:
                reference, weights = demo_tracking_posture(
                    side, posture_device, getattr(self.cfg, 'elbow_swivel_' + side))
                chain = self.chains[side]
                self.posture_preferences[side] = {
                    'posture_reference': np.clip(reference, chain.lower, chain.upper),
                    'posture_joint_weights': weights,
                    'posture_weight': self.cfg.ik_posture_weight,
                }
        self.enabled = False
        self.stop_kind = StopKind.STARTUP
        self.stop_generation = 0
        self.status = 'disabled; release X/A, then call ~/enable'
        self.state = None
        self.raw_state = None
        self.state_velocity = None
        self.state_time = -math.inf
        self._return_motion_samples = deque()
        self.hands = None
        self.input_time = -math.inf
        self.command = None
        self.command_velocity = None
        self.last_tick = None
        self.holding = {side: False for side in SIDES}
        self.posture_engaged = {side: False for side in SIDES}
        self.need_release = {side: False for side in SIDES}
        self.ik_waiting = {side: False for side in SIDES}
        self.tracking_lag = {side: False for side in SIDES}
        self.collision_hold = {side: '' for side in SIDES}
        self.telemetry = {}
        self.anchors = {}
        self.filtered = {}
        self.return_plans = {}
        self.home_pending = {side: False for side in SIDES}
        self.home_released = {side: False for side in SIDES}
        self._return_hold_reason = ''

    def disable(self, reason, *, stop_kind=StopKind.FAULT):
        self._return_hold_reason = ''
        if not isinstance(stop_kind, StopKind):
            raise ValueError('stop_kind must be a StopKind')
        # An ordinary reconnect must never erase a pause or a nonrecoverable
        # fault. Only an explicit successful enable/reset clears that latch.
        locked = (not self.enabled and self.stop_kind in (StopKind.MANUAL, StopKind.FAULT)
                  and stop_kind in RECOVERABLE_STOPS)
        if not locked:
            self.stop_kind = stop_kind
            self.stop_generation += 1
            self.status = reason
        self.enabled = False
        self.holding = {side: False for side in SIDES}
        self.ik_waiting = {side: False for side in SIDES}
        self.tracking_lag = {side: False for side in SIDES}
        self.collision_hold = {side: '' for side in SIDES}
        self.anchors.clear()
        self.filtered.clear()
        self.return_plans.clear()
        self._return_motion_samples.clear()
        self.home_pending = {side: False for side in SIDES}
        self.home_released = {side: False for side in SIDES}

    def update_state(self, names, positions, now, velocities=None):
        if (self.enabled and self.hardware
                and now - self.state_time > self.cfg.state_timeout_s):
            self.disable('joint feedback gap; release and reenable')
        if (len(names) != len(positions) or len(set(names)) != len(names)
                or not set(self.names).issubset(names)):
            self.disable('incomplete or duplicate joint feedback')
            self.state = None
            self.state_time = -math.inf
            return False
        values = dict(zip(names, positions))
        q = np.array([values[name] for name in self.names], dtype=float)
        if not np.isfinite(q).all():
            self.disable('nonfinite joint feedback')
            self.state = None
            self.state_time = -math.inf
            return False
        raw_q = q.copy()
        for side in SIDES:
            idx = self.indices[side]
            chain = self.chains[side]
            outside = ((q[idx] < chain.lower - .01)
                       | (q[idx] > chain.upper + .01))
            if not self.hardware and np.any(outside):
                details = ', '.join(
                    f'{self.names[idx[index]]}={math.degrees(q[idx[index]]):.1f} deg '
                    f'[{math.degrees(chain.lower[index]):.1f}, '
                    f'{math.degrees(chain.upper[index]):.1f}]'
                    for index in np.flatnonzero(outside))
                self.disable(
                    f'{side} feedback outside URDF limits; check calibration: {details}')
                self.state = None
                self.state_time = -math.inf
                return False
            # The demos retain measured arm feedback and bound every command.
            # Do not turn small encoder overshoot at a straight elbow into a
            # runtime stop. IK uses the bounded state; geometry and velocity
            # checks retain the original measurements in raw_state.
            q[idx] = np.clip(q[idx], chain.lower, chain.upper)
            if f'{side}_gripper' in self.names:
                grip_idx = self.names.index(f'{side}_gripper')
                if q[grip_idx] < -0.001 or q[grip_idx] > 0.048:
                    self.disable(
                        'gripper feedback outside meter range [0, 0.047]: '
                        f'{side}_gripper={q[grip_idx]:.6f} m')
                    self.state = None
                    self.state_time = -math.inf
                    return False
                q[grip_idx] = np.clip(q[grip_idx], 0.0, 0.047)
        velocity = None
        if velocities is not None and len(velocities):
            if len(velocities) != len(names) or not np.isfinite(velocities).all():
                self.disable('invalid joint velocity feedback')
                self.state = None
                self.state_time = -math.inf
                return False
            values = dict(zip(names, velocities))
            velocity = np.array([values[name] for name in self.names], dtype=float)
        elif (self.state is not None and self.raw_state is not None
              and 0.0 < now - self.state_time <= self.cfg.state_timeout_s):
            # Arrival evidence must retain actual motion within the tolerated
            # limit overshoot band; clamping both samples can falsely imply rest.
            velocity = (raw_q - self.raw_state) / (now - self.state_time)
        self.raw_state = raw_q
        self.state_velocity = velocity
        self.state, self.state_time = q, now
        if self.hardware:
            samples = self._return_motion_samples
            if samples and now < samples[-1].acquired_at:
                samples.clear()
            if samples and now == samples[-1].acquired_at:
                # acquired_at is the oldest joint receipt. A slower gripper
                # can keep it unchanged while fresh arm measurements arrive.
                # Keep their full motion without inventing elapsed source time.
                sample = samples[-1]
                sample.travel += self._return_joint_travel(sample.latest, raw_q)
                sample.latest = raw_q.copy()
                sample.minimum = np.minimum(sample.minimum, raw_q)
                sample.maximum = np.maximum(sample.maximum, raw_q)
            else:
                samples.append(_ReturnMotionSample(
                    now, raw_q.copy(), raw_q.copy(), raw_q.copy(), raw_q.copy(),
                    np.zeros(len(self.names))))
            while (len(self._return_motion_samples) > 1
                   and self._return_motion_samples[1].acquired_at <= now - .2):
                self._return_motion_samples.popleft()
        return True

    def update_input(self, hands, now):
        if self.enabled and now - self.input_time > self.cfg.input_timeout_s:
            self.disable('VR source gap; release and reenable',
                         stop_kind=StopKind.SOURCE_TIMEOUT)
        if set(hands) != set(SIDES):
            self.disable('missing VR hand fields')
            self.hands = None
            self.input_time = -math.inf
            return False
        for side, hand in hands.items():
            if (not math.isfinite(hand.trigger) or not 0 <= hand.trigger <= 1
                    or not math.isfinite(hand.grip) or not 0 <= hand.grip <= 1
                    or (hand.valid and not valid_transform(hand.pose))):
                self.disable(f'invalid {side} VR sample')
                self.hands = None
                self.input_time = -math.inf
                return False
            # Process release/tracking events at source receipt, even if several
            # input callbacks run before the next output timer tick.
            if not hand.valid:
                self.holding[side] = False
                self.need_release[side] = True
                self.ik_waiting[side] = False
                self.tracking_lag[side] = False
                self.return_plans.pop(side, None)
                self.home_pending[side] = False
                self.home_released[side] = False
            elif not hand.follow:
                self.holding[side] = False
                self.need_release[side] = False
                self.ik_waiting[side] = False
                self.tracking_lag[side] = False
            # Y/B is an edge-triggered independent return, as in the demos.
            # Latch the edge here so a short tap between output ticks is kept.
            # X/A takes precedence, including press/release between ticks.
            if hand.valid:
                if not hand.reset:
                    self.home_released[side] = True
                elif self.enabled and self.home_released[side] and not hand.follow:
                    self.home_pending[side] = True
                if hand.reset:
                    self.home_released[side] = False
                if hand.follow:
                    self.return_plans.pop(side, None)
                    self.home_pending[side] = False
            if (self.hands is not None and self.holding[side] and hand.valid
                    and hand.follow):
                old = self.hands[side]
                if old.valid:
                    delta_p = np.linalg.norm(hand.pose[:3, 3] - old.pose[:3, 3])
                    delta_r = Rotation.from_matrix(
                        hand.pose[:3, :3] @ old.pose[:3, :3].T).magnitude()
                    if (delta_p > self.cfg.max_position_jump
                            or delta_r > self.cfg.max_rotation_jump):
                        self.disable(
                            f'{side} tracking jump; release and reenable',
                            stop_kind=(StopKind.TRACKING_LOST if not self.hardware
                                       else StopKind.FAULT))
                        self.hands, self.input_time = hands, now
                        return False
        # The original drops the plan of a side as soon as that side is asked
        # to follow again, and leaves the other arm alone. Deciding it at input
        # receipt keeps a press that was released before the next control tick
        # from being missed.
        cancelled = False
        for side, hand in hands.items():
            if not (hand.follow or not hand.valid):
                continue
            if self.return_plans.pop(side, None) is not None:
                cancelled = True
            self.home_pending[side] = False
        if cancelled:
            self.holding = {side: False for side in SIDES}
            self.anchors.clear()
            self.filtered.clear()
        self.hands, self.input_time = hands, now
        if self.enabled and not any(hand.valid for hand in hands.values()):
            self.disable('VR controllers not tracked; release and reenable',
                         stop_kind=StopKind.TRACKING_LOST)
        return True

    def enable(self, now):
        if self.state is None or (
                self.hardware and now - self.state_time > self.cfg.state_timeout_s):
            return False, 'waiting for fresh, complete joint feedback'
        if self.hardware:
            for side in SIDES:
                idx = self.indices[side]
                chain = self.chains[side]
                measured = self.raw_state[idx]
                outside = ((measured < chain.lower - START_MEASUREMENT_TOLERANCE)
                           | (measured > chain.upper + START_MEASUREMENT_TOLERANCE))
                if np.any(outside):
                    details = ', '.join(
                        f'{self.names[idx[index]]}={math.degrees(measured[index]):.1f} deg'
                        for index in np.flatnonzero(outside))
                    return False, ('arm feedback exceeds 10 deg startup tolerance; '
                                   f'check calibration: {details}')
        if self.hands is None or now - self.input_time > self.cfg.input_timeout_s:
            return False, 'waiting for fresh VR input'
        if not any(hand.valid for hand in self.hands.values()):
            return False, 'no tracked VR controllers'
        if any(hand.follow or hand.reset for hand in self.hands.values()):
            return False, 'release X/A/Y/B before enabling'
        if self.collision_checker is not None:
            try:
                result = self.collision_checker.check(self.state)
            except Exception as exc:
                return False, f'collision model check failed: {exc}'
            if not result.safe:
                return False, 'initial pose rejected by collision model: ' + result.reason
        self.command = self.state.copy()
        self.command_velocity = np.zeros(len(self.names))
        self.enabled = True
        self.stop_kind = None
        self.last_tick = now
        self.holding = {side: False for side in SIDES}
        self.need_release = {side: not self.hands[side].valid for side in SIDES}
        self.ik_waiting = {side: False for side in SIDES}
        self.tracking_lag = {side: False for side in SIDES}
        self.collision_hold = {side: '' for side in SIDES}
        self.return_plans.clear()
        self.home_pending = {side: False for side in SIDES}
        self.home_released = {side: self.hands[side].valid for side in SIDES}
        self._return_hold_reason = ''
        self._following_status()
        return True, self.status

    def _check_collision_path(self, start, end):
        try:
            return self.collision_checker.check_path(start, end)
        except Exception as exc:
            # A broken model or native checker must not release an unverified
            # command. The ROS wrapper will stop publishing on this fault.
            self.disable(f'collision model check failed: {exc}')
            return None

    def _following_status(self):
        reasons = []
        returns = []
        if any(self.holding.values()):
            self._return_hold_reason = ''
        elif self._return_hold_reason:
            reasons.append(self._return_hold_reason)
        for side, button in zip(SIDES, ('X', 'A')):
            if not self.hands[side].valid:
                reasons.append(f'{side} tracking lost')
            elif self.need_release[side]:
                reasons.append(f'{side} release {button} before following')
            elif self.collision_hold[side]:
                reasons.append(f'{side} collision hold: {self.collision_hold[side]}')
            elif self.ik_waiting[side]:
                reasons.append(f'{side} IK waiting (move hand back or release and reclutch)')
            elif self.tracking_lag[side]:
                reasons.append(f'{side} following with pose lag')
            if side in self.return_plans:
                plan = self.return_plans[side]
                returns.append(f'{side} {plan.status}')
            elif self.home_pending[side]:
                returns.append(f'{side} return queued; waiting for stationary arms')
        self.status = ('enabled; limited: ' + ' | '.join(reasons + returns) if reasons
                       else 'enabled; ' + ' | '.join(returns) if returns
                       else 'enabled; hold X/A to follow')

    @staticmethod
    def _incremental_target(current, target, dt=0.02, *,
                            max_translation_speed=0.5, max_rotation_speed=2.5):
        # Solve a nearby pose rather than a growing absolute backlog. Keep one
        # interpolation ratio for translation and rotation to retain direction.
        translation = target[:3, 3] - current[:3, 3]
        rotation = Rotation.from_matrix(target[:3, :3] @ current[:3, :3].T).as_rotvec()
        ratio = min(1.0, max_translation_speed * dt / max(np.linalg.norm(translation), 1e-12),
                    max_rotation_speed * dt / max(np.linalg.norm(rotation), 1e-12))
        result = current.copy()
        result[:3, 3] += ratio * translation
        result[:3, :3] = Rotation.from_rotvec(ratio * rotation).as_matrix() @ current[:3, :3]
        return result

    def _abort_return_hold(self, reason, command=None):
        # A stopped home route is not a lost input/feedback fault. The command
        # becomes the measured pose (SAFE_HOLD, as in the original) and MIT
        # gains stay applied instead of being dropped to zero.
        if command is not None:
            self.command = command.copy()
        self.command_velocity = np.zeros(len(self.names))
        self.return_plans.clear()
        self.home_pending = {side: False for side in SIDES}
        self.home_released = {side: False for side in SIDES}
        self.holding = {side: False for side in SIDES}
        self.need_release = {side: True for side in SIDES}
        self.ik_waiting = {side: False for side in SIDES}
        self.tracking_lag = {side: False for side in SIDES}
        self.anchors.clear()
        self.filtered.clear()
        self._return_hold_reason = str(reason) + '; holding position'
        self._following_status()

    def _return_tolerances(self):
        """Staged-return bounds, all of them configurable from ROS parameters."""
        return {
            'arrive_tolerance': self.cfg.return_arrival_tolerance_rad,
            'arrive_velocity_tolerance': self.cfg.return_arrival_velocity_tolerance_rad_s,
            'final_tolerance': self.cfg.return_final_tolerance_rad,
            'final_velocity_tolerance': self.cfg.return_final_velocity_tolerance_rad_s,
            'stall_timeout': self.cfg.return_stall_timeout_s,
            'stall_grace': self.cfg.return_stall_grace_s,
            'stall_velocity_tolerance': self.cfg.return_stall_velocity_tolerance_rad_s,
            'progress_epsilon': self.cfg.return_progress_epsilon_rad,
            'phase_timeout': self.cfg.return_phase_timeout_s,
            'final_timeout': self.cfg.return_final_timeout_s,
        }

    def _start_return(self, side, now):
        """Build the original staged route from the measured pose.

        The original routine plans from real feedback and commands a staged
        smoothstep trajectory. It contains no self-collision check, so neither
        does this path: the route itself is what keeps the arm to the side of
        the robot. Joint limits, the command speed bound and feedback freshness
        still apply, and a stage that cannot reach its measured band stops the
        return instead of pressing an unreachable target.
        """
        idx = self.indices[side]
        chain = self.chains[side]
        measured = self.raw_state if self.hardware else self.command
        # A measured pose can sit slightly outside the URDF limits, which is
        # normal at a straight elbow. The route starts from the bounded pose
        # the command will actually use, exactly as the original clipped its
        # waypoints while still reading the plan start from feedback.
        self.return_plans[side] = OriginalReturnPlan(
            side, np.clip(measured[idx], chain.lower, chain.upper),
            self.home_positions[side],
            chain.lower, chain.upper, now,
            elbow_tuck=None,
            side_abduct_deg=self.cfg.return_side_abduct_deg,
            duration=self.cfg.return_duration_s,
            **self._return_tolerances())
        # Arrival evidence must come from this return's own measurements.
        # Samples taken before the button press would otherwise let the first
        # stage advance before any real stillness could be observed.
        self._return_motion_samples.clear()
        self._return_hold_reason = ''
        self.holding[side] = False
        self.ik_waiting[side] = False
        self.tracking_lag[side] = False
        self.anchors.pop(side, None)
        self.filtered.pop(side, None)
        return True

    @staticmethod
    def _return_joint_travel(first, second):
        delta = np.abs(second - first)
        # One 16-bit motor-position count is about 0.00038 rad. Ignore only
        # one-count position jitter; preserve the full larger displacement.
        # Gripper motion uses the separate, unfiltered meter-range check.
        return np.where(delta <= .0004, 0., delta)

    def _return_observed_motion(self):
        samples = self._return_motion_samples
        if (len(samples) < 3
                or samples[-1].acquired_at - samples[0].acquired_at < .2 - 1e-9):
            return None
        times = np.array([sample.acquired_at for sample in samples])
        intervals = np.diff(times)
        if np.any(intervals > self.cfg.state_timeout_s):
            return None
        # Real MIT position feedback can settle with a static tracking error,
        # and motor velocity estimates can remain noisy at rest. Neither means
        # a return tap should wait forever for the old command to be reached.
        # Confirm actual stillness over fresh measurements, including grippers
        # and encoder motion outside a joint's nominal bounds.
        low = np.min([sample.minimum for sample in samples], axis=0)
        high = np.max([sample.maximum for sample in samples], axis=0)
        rates = np.zeros(len(self.names))
        previous = None
        for index, sample in enumerate(samples):
            travel = sample.travel.copy()
            if previous is not None:
                travel += self._return_joint_travel(previous.latest, sample.first)
            interval = intervals[max(0, index - 1)]
            rates = np.maximum(rates, travel / interval)
            previous = sample
        # The local checks above detect fast reversals. Also keep a lower
        # bound from total raw extent so many sub-count steps cannot hide a
        # sustained drift; this must never replace or dilute the local rates.
        rates = np.maximum(rates, (high - low) / (times[-1] - times[0]))
        return high - low, rates

    def _step_return(self, side, now, dt):
        """Advance the staged return and hold at the measured pose when it stops."""
        idx = self.indices[side]
        chain = self.chains[side]
        plan = self.return_plans[side]
        previous = self.command.copy()
        if self.hardware and self.raw_state is not None:
            measured = self.raw_state[idx]
            motion = self._return_observed_motion()
            velocity = None if motion is None else motion[1][idx]
        else:
            # Simulation has no separate measured state: the commanded pose is
            # the only evidence, and it is stationary relative to itself. The
            # gates therefore run on the trajectory alone.
            measured, velocity = previous[idx], np.zeros(len(idx))
        candidate = previous.copy()
        candidate[idx] = plan.step(
            previous[idx], measured, velocity, now, dt,
            min(self.cfg.max_joint_speed, self.cfg.max_return_joint_speed))
        if plan.blocked:
            # SAFE_HOLD, exactly as the original: overwrite the command with the
            # measured pose so no stale PD error keeps pressing a target the arm
            # cannot reach or is blocked from reaching.
            hold = previous.copy()
            if self.hardware and self.raw_state is not None:
                hold[idx] = np.clip(self.raw_state[idx], chain.lower, chain.upper)
            self._abort_return_hold(f'{side} home blocked: {plan.reason}', hold)
            return False
        self.command = candidate
        if plan.done:
            self.return_plans.pop(side, None)
        self._return_hold_reason = ''
        return True

    def _return_telemetry(self, side, plan, before):
        """Report what the staged return actually compares, stage by stage.

        A stopped return used to reach the operator as a bare sentence, which
        made a hardware failure impossible to size from its log. These fields
        expose the measured error, the band that was applied and how long the
        stage has been running.
        """
        idx = self.indices[side]
        chain = self.chains[side]
        measured = (self.raw_state if self.hardware and self.raw_state is not None
                    else self.command)
        margin = float(np.min(np.minimum(
            self.command[idx] - chain.lower, chain.upper - self.command[idx])))
        waypoints = getattr(plan, 'waypoints', None) or []
        phase = max(0, min(int(getattr(plan, 'phase', 0)), max(len(waypoints) - 2, 0)))
        final = phase >= len(getattr(plan, 'phase_names', ()) or ())
        report = {
            'attempted': True, 'accepted': not plan.blocked,
            'progress': bool(np.max(np.abs(self.command[idx] - before)) > 1e-10),
            'limited': bool(plan.blocked), 'solve_ms': 0.0,
            'position_error_m': 0.0, 'orientation_error_rad': 0.0,
            'joint_limit_margin_rad': margin,
            'measured_joint_error_rad': 0.0,
            'return_phase': phase + 1,
            'return_phases': len(getattr(plan, 'phase_names', ()) or ()) or 1,
            'return_elapsed_s': float(getattr(plan, '_phase_elapsed', 0.0)),
            'reason': str(getattr(plan, 'reason', '')
                          or getattr(plan, 'status', ''))[:160],
        }
        if not waypoints:
            return report
        target = np.asarray(waypoints[-1] if final else waypoints[phase + 1], dtype=float)
        error = float(np.max(np.abs(measured[idx] - target)))
        tolerance = (self.cfg.return_final_tolerance_rad if final
                     else self.cfg.return_arrival_tolerance_rad)
        command_pose = chain.forward(self.command[idx])
        target_pose = chain.forward(target)
        report.update(
            position_error_m=float(np.linalg.norm(
                command_pose[:3, 3] - target_pose[:3, 3])),
            orientation_error_rad=float(Rotation.from_matrix(
                command_pose[:3, :3] @ target_pose[:3, :3].T).magnitude()),
            measured_joint_error_rad=error,
            return_tolerance_rad=tolerance)
        # A measured pose may sit slightly outside the URDF limits; that is a
        # diagnostic value, never a reason to lose the joint-space evidence.
        try:
            measured_pose = chain.forward(measured[idx])
        except (ValueError, RuntimeError):
            return report
        report.update(
            measured_position_error_m=float(np.linalg.norm(
                measured_pose[:3, 3] - command_pose[:3, 3])),
            measured_orientation_error_rad=float(Rotation.from_matrix(
                measured_pose[:3, :3] @ command_pose[:3, :3].T).magnitude()))
        return report

    def _measured_tracking_error(self, idx, chain, command_pose):
        """Measured feedback against the commanded pose, for hardware only.

        Simulation has no measured hardware state, so these keys stay absent
        and its aggregate counters keep their previous meaning.
        """
        if not self.hardware or self.raw_state is None:
            return {}
        difference = np.abs(self.raw_state[idx] - self.command[idx])
        try:
            measured_pose = chain.forward(self.raw_state[idx])
        except (ValueError, RuntimeError):
            return {'measured_joint_error_rad': float(np.max(difference)),
                    'measured_worst_joint': self.names[idx[int(np.argmax(difference))]]}
        return {
            'measured_joint_error_rad': float(np.max(difference)),
            'measured_worst_joint': self.names[idx[int(np.argmax(difference))]],
            'measured_position_error_m': float(np.linalg.norm(
                measured_pose[:3, 3] - command_pose[:3, 3])),
            'measured_orientation_error_rad': float(Rotation.from_matrix(
                measured_pose[:3, :3] @ command_pose[:3, :3].T).magnitude()),
        }

    def step(self, now):
        # The ROS wrapper consumes only this tick's observations. In particular,
        # disabled ticks and released hands must never repeat an old IK sample.
        self.telemetry = {}
        if not self.enabled:
            return None
        if now - self.input_time > self.cfg.input_timeout_s:
            self.disable('VR source timeout; release and reenable',
                         stop_kind=StopKind.SOURCE_TIMEOUT)
            return None
        if self.hardware and now - self.state_time > self.cfg.state_timeout_s:
            self.disable('joint feedback timeout; release and reenable')
            return None
        elapsed = max(now - self.last_tick, 0.0)
        dt = min(elapsed, 0.04)
        self.last_tick = now
        previous_command = self.command.copy()
        # The original starts each requested side immediately, in the same
        # control cycle, so both arms may return at once. There is no waiting
        # for the arms to be declared stationary first.
        for side in SIDES:
            if self.home_pending[side]:
                started = self._start_return(side, now)
                if started is not True:
                    return self.command.copy()
                self.home_pending[side] = False
        return_active = bool(self.return_plans) or any(self.home_pending.values())
        return_dt = dt
        for side in SIDES:
            hand = self.hands[side]
            if not hand.valid:
                self.holding[side] = False
                self.need_release[side] = True
                self.collision_hold[side] = ''
                continue
            if dt <= 0:
                continue
            self.collision_hold[side] = ''
            # Trigger opens / Grip closes independently of arm follow, return
            # and IK success. The demos stop the gripper on release or both.
            grip_name = f'{side}_gripper'
            if grip_name in self.names and not return_active:
                gi = self.names.index(grip_name)
                direction = float(hand.trigger >= 0.5) - float(hand.grip >= 0.5)
                proposed_grip = np.clip(
                    self.command[gi] + direction * self.cfg.max_gripper_speed * dt,
                    0.0, 0.047)
                if proposed_grip != self.command[gi]:
                    candidate = self.command.copy()
                    candidate[gi] = proposed_grip
                    if self.collision_checker is None:
                        self.command[gi] = proposed_grip
                    else:
                        check = self._check_collision_path(self.command, candidate)
                        if check is None:
                            return None
                        if check.safe:
                            self.command[gi] = proposed_grip
                        else:
                            self.collision_hold[side] = check.reason
            if not hand.follow:
                self.need_release[side] = False
                self.holding[side] = False
                self.ik_waiting[side] = False
                self.tracking_lag[side] = False
            if side in self.return_plans:
                plan = self.return_plans[side]
                before = self.command[self.indices[side]].copy()
                advanced = self._step_return(side, now, return_dt)
                self.telemetry[side] = self._return_telemetry(side, plan, before)
                if not advanced:
                    return self.command.copy()
                continue
            if return_active:
                continue
            if not hand.follow or self.need_release[side]:
                continue
            idx = self.indices[side]
            chain = self.chains[side]
            if not self.holding[side]:
                robot_pose = chain.forward(self.command[idx])
                self.anchors[side] = (hand.pose.copy(), robot_pose)
                self.filtered[side] = robot_pose.copy()
                self.holding[side] = True
                self.posture_engaged[side] = False
            controller_origin, robot_origin = self.anchors[side]
            # Reclutching or recovering tracking must hold the existing joint
            # configuration until the operator actually moves. TCP retargeting
            # is always active; only the secondary posture preference waits.
            if not self.posture_engaged[side]:
                translation = np.linalg.norm(hand.pose[:3, 3] - controller_origin[:3, 3])
                rotation = Rotation.from_matrix(
                    hand.pose[:3, :3] @ controller_origin[:3, :3].T).magnitude()
                self.posture_engaged[side] = translation > .001 or rotation > .01
            target = np.eye(4)
            target[:3, 3] = (robot_origin[:3, 3] + self.cfg.position_scale
                             * (hand.pose[:3, 3] - controller_origin[:3, 3]))
            target[:3, :3] = (
                hand.pose[:3, :3] @ controller_origin[:3, :3].T @ robot_origin[:3, :3])
            filtered = self.filtered[side]
            alpha = 1.0 - math.exp(-dt / self.cfg.filter_tau_s)
            filtered[:3, 3] += alpha * (target[:3, 3] - filtered[:3, 3])
            rot_delta = Rotation.from_matrix(target[:3, :3] @ filtered[:3, :3].T).as_rotvec()
            filtered[:3, :3] = (
                Rotation.from_rotvec(alpha * rot_delta).as_matrix() @ filtered[:3, :3])
            current = chain.forward(self.command[idx])
            attempted = self._incremental_target(
                current, filtered, dt,
                max_translation_speed=self.cfg.max_translation_speed,
                max_rotation_speed=self.cfg.max_rotation_speed)
            limit = min(self.cfg.max_joint_speed * dt, 0.35)
            started = time.perf_counter()
            result = chain.track(attempted, self.command[idx], max_joint_step=limit,
                                 consistency_limit=0.35, goal=filtered,
                                 **(self.posture_preferences.get(side, {})
                                    if self.posture_engaged[side] else {}))
            solve_ms = (time.perf_counter() - started) * 1000.0
            accepted = bool(result.accepted)
            status = result.status
            before = self.command[idx].copy()
            if accepted:
                # Native tracking verifies the actual, speed-limited step using
                # MoveIt FK. Retain this independent output speed/bounds guard.
                delta = result.q - before
                largest_step = float(np.max(np.abs(delta)))
                if largest_step > limit:
                    delta *= limit / largest_step
                candidate = self.command.copy()
                candidate[idx] = np.clip(before + delta, chain.lower, chain.upper)
                if self.collision_checker is not None:
                    check = self._check_collision_path(self.command, candidate)
                    if check is None:
                        return None
                    if not check.safe:
                        accepted = False
                        status = 'collision_hold: ' + check.reason
                        self.collision_hold[side] = check.reason
                if accepted:
                    self.command[idx] = candidate[idx]
            self.ik_waiting[side] = not accepted
            actual = chain.forward(self.command[idx])
            pe = float(np.linalg.norm(filtered[:3, 3] - actual[:3, 3]))
            oe = float(Rotation.from_matrix(filtered[:3, :3] @ actual[:3, :3].T).magnitude())
            # A useful partial step is not proof that the hand pose was reached.
            # Surface substantial lag, including ordinary speed limiting, without
            # changing the clutch or discarding the operator's absolute target.
            self.tracking_lag[side] = pe > 0.03 or oe > 0.25

            def pose_fields(matrix):
                return {'position': matrix[:3, 3].tolist(),
                        'orientation_xyzw': Rotation.from_matrix(matrix[:3, :3]).as_quat()
                        .tolist()}

            # ``position_error_m`` above is the filtered target against the
            # commanded joints' FK: it measures how far the command still is
            # from the operator's intent, not how well the robot tracks it.
            # Real tracking error is measured separately so a hardware lag or
            # a gravity-loaded offset is visible instead of being inferred.
            measured_error = self._measured_tracking_error(idx, chain, actual)
            self.telemetry[side] = {
                'attempted': True,
                'accepted': accepted,
                'progress': bool(np.max(np.abs(self.command[idx] - before)) > 1e-10),
                'limited': (self.ik_waiting[side] or self.tracking_lag[side]
                            or bool(self.collision_hold[side])),
                'solve_ms': solve_ms,
                'position_error_m': pe, 'orientation_error_rad': oe,
                'attempt_position_error_m': float(
                    np.linalg.norm(attempted[:3, 3] - actual[:3, 3])),
                'attempt_orientation_error_rad': float(Rotation.from_matrix(
                    attempted[:3, :3] @ actual[:3, :3].T).magnitude()),
                'joint_limit_margin_rad': float(np.min(np.minimum(
                    self.command[idx] - chain.lower, chain.upper - self.command[idx]))),
                'reason': status,
                'command_q': self.command[idx].tolist(),
                'command_pose': pose_fields(actual), 'desired_pose': pose_fields(filtered),
                'attempted_pose': pose_fields(attempted),
                # Preserve the actual clutch and input reference in diagnostics.
                # A solved TCP pose can still look wrong to the operator; such
                # frames need the same evidence as a numerically limited step.
                'controller_pose': pose_fields(hand.pose),
                'controller_origin_pose': pose_fields(controller_origin),
                'robot_origin_pose': pose_fields(robot_origin),
                **({'measured_q': self.raw_state[idx].tolist()}
                   if self.hardware and self.raw_state is not None else {}),
                **measured_error,
            }
        if not np.isfinite(self.command).all():
            self.disable('nonfinite IK output')
            return None
        self._following_status()
        command_dt = return_dt if return_active else dt
        if command_dt > 0:
            self.command_velocity = (self.command - previous_command) / command_dt
        return self.command.copy()
