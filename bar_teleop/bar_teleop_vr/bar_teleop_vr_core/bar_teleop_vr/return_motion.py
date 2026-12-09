"""Staged return-to-zero route construction, without ROS.

`ReturnPlan` builds the original outward route and owns the joint-limit
helpers the runtime returns use. It does not certify the swept volume.
"""

import math

import numpy as np


class ReturnPlan:
    """Legacy trajectory helper; this class alone does not certify a safe return.

    Hardware callers supply fresh measured positions and velocities and stop
    publishing when ``blocked`` becomes true. With no measured positions, the
    commanded pose supplies simulation arrival evidence. No effort threshold or
    collision guarantee is inferred from position/velocity feedback.
    """

    def __init__(self, side, start_q, home_q, lower, upper, now, duration=5.0,
                 side_abduct_deg=80.0, *, elbow_tuck=None,
                 arrival_tolerance=math.radians(3.0), final_tolerance=math.radians(1.0),
                 velocity_tolerance=math.radians(1.5), final_samples=12,
                 stall_timeout=1.0, stall_grace=0.8,
                 phase_timeout=3.0, final_timeout=5.0,
                 corridor_tolerance=0.1):
        if side not in ('left', 'right'):
            raise ValueError('side must be left or right')
        self.side = side
        self.lower = self._vector(lower, 'lower')
        self.upper = self._vector(upper, 'upper')
        if np.any(self.lower > self.upper):
            raise ValueError('lower bounds exceed upper bounds')
        start = self._bounded(start_q, 'start_q')
        self.home = self._bounded(home_q, 'home_q')
        self.duration = self._positive(duration, 'duration')
        self.arrival_tolerance = self._positive(arrival_tolerance, 'arrival_tolerance')
        self.final_tolerance = self._positive(final_tolerance, 'final_tolerance')
        self.velocity_tolerance = self._positive(velocity_tolerance, 'velocity_tolerance')
        self.stall_timeout = self._positive(stall_timeout, 'stall_timeout')
        self.stall_grace = self._positive(stall_grace, 'stall_grace', allow_zero=True)
        self.phase_timeout = self._positive(phase_timeout, 'phase_timeout')
        self.final_timeout = self._positive(final_timeout, 'final_timeout')
        self.corridor_tolerance = self._positive(corridor_tolerance, 'corridor_tolerance')
        if (isinstance(final_samples, bool) or not isinstance(final_samples, int)
                or final_samples < 1):
            raise ValueError('final_samples must be a positive integer')
        self.final_samples = final_samples
        now = self._finite(now, 'now')
        outward = math.radians(self._positive(
            side_abduct_deg, 'side_abduct_deg', allow_zero=True))
        yaw_out_sign = 1.0 if side == 'left' else -1.0
        if elbow_tuck is None:
            lower_room = self.home[3] - self.lower[3]
            upper_room = self.upper[3] - self.home[3]
            bend_sign = (-1 if lower_room > upper_room else 1 if upper_room > lower_room
                         else -1 if side == 'left' else 1)
            elbow_tuck = self.home[3] + bend_sign * math.radians(120.0)
        elbow_tuck = float(np.clip(self._finite(elbow_tuck, 'elbow_tuck'),
                                   self.lower[3], self.upper[3]))
        # Already more deeply tucked arms must not first extend toward a shallower tuck.
        if abs(start[3] - self.home[3]) > abs(elbow_tuck - self.home[3]):
            elbow_tuck = start[3]

        # Only the final yaw stage may be shortened: the shoulder, extended
        # elbow and wrist must already be exactly at the hanging home posture.
        # A generic near-home shortcut could lower a bent forearm in front of
        # the robot, bypassing the purpose of the original outward route.
        if np.max(np.abs((start - self.home)[[0, 1, 3, 4, 5, 6]])) <= 1e-9:
            self.waypoints = [start, self.home.copy()]
            self.phase_names = ('home yaw',)
            self._fractions = (0.4,)
        elif outward > 0:
            tucked = self.home.copy()
            tucked[2], tucked[3] = start[2], elbow_tuck
            outside = tucked.copy()
            outside[2] = np.clip(self.home[2] + yaw_out_sign * outward,
                                 self.lower[2], self.upper[2])
            lowered = outside.copy()
            lowered[3] = self.home[3]
            self.waypoints = [start, tucked, outside, lowered, self.home.copy()]
            self.phase_names = ('tuck and home shoulder', 'yaw outward', 'lower elbow', 'home yaw')
            self._fractions = (0.22, 0.22, 0.34, 0.22)
        else:
            tucked = start.copy()
            tucked[3], tucked[4:] = elbow_tuck, self.home[4:]
            upright = self.home.copy()
            upright[3] = elbow_tuck
            self.waypoints = [start, tucked, upright, self.home.copy()]
            self.phase_names = ('tuck elbow', 'home shoulder', 'lower elbow')
            self._fractions = (0.3, 0.4, 0.3)
        self.phase = 0
        self.done = False
        self.blocked = False
        self.reason = ''
        self.status = f'returning home phase 1/{len(self.phase_names)}'
        self._phase_start = now
        self._phase_from = start.copy()
        self._phase_duration = None
        self._last_time = now
        self._last_measured = None
        self._last_feedback_time = None
        self._feedback_velocity = None
        self._best_error = math.inf
        self._last_progress = now + self.stall_grace
        self._final_count = 0
        self._arrival_count = 0
        self._hold = None

    @property
    def fractions(self):
        """Share of the nominal duration each stage receives, in route order."""
        return tuple(self._fractions)

    @staticmethod
    def _vector(value, name):
        array = np.asarray(value, dtype=float)
        if array.shape != (7,) or not np.isfinite(array).all():
            raise ValueError(f'{name} must contain seven finite values')
        return array.copy()

    @staticmethod
    def _finite(value, name):
        if isinstance(value, (bool, np.bool_)):
            raise ValueError(f'{name} must be finite')
        try:
            value = float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f'{name} must be finite') from exc
        if not math.isfinite(value):
            raise ValueError(f'{name} must be finite')
        return value

    @classmethod
    def _positive(cls, value, name, allow_zero=False):
        value = cls._finite(value, name)
        if value < 0 or (value == 0 and not allow_zero):
            raise ValueError(f'{name} must be positive')
        return value

    def _bounded(self, value, name):
        array = self._vector(value, name)
        if np.any(array < self.lower) or np.any(array > self.upper):
            raise ValueError(f'{name} exceeds joint bounds')
        return array

    def _limited(self, current, target, dt, speed):
        delta = target - current
        distance = float(np.max(np.abs(delta)))
        limit = speed * min(dt, 0.04)
        if distance > limit:
            delta *= limit / distance
        return np.clip(current + delta, self.lower, self.upper)

    def _block(self, reason, command, measured):
        self.blocked = True
        self.reason = reason
        self.status = f'home held: {reason}'
        self._hold = (command if measured is None else measured).copy()

    def step(self, command_q, measured_q, measured_velocity, now, dt, max_speed,
             *, feedback_time=None):
        """Advance with bounded commands; elapsed time alone never proves arrival.

        Hardware callers pass the source/receipt ``feedback_time`` so one cached
        sample cannot repeatedly confirm arrival. Omitting it means the caller
        supplies a new sample on each call. Missing velocity needs two samples.
        """
        command = self._bounded(command_q, 'command_q')
        measured = None if measured_q is None else self._bounded(measured_q, 'measured_q')
        velocity = (None if measured_velocity is None
                    else self._vector(measured_velocity, 'measured_velocity'))
        now = self._finite(now, 'now')
        dt = self._positive(dt, 'dt', allow_zero=True)
        speed = self._positive(max_speed, 'max_speed')
        if now < self._last_time:
            raise ValueError('return clock moved backward')
        if dt == 0 or now == self._last_time:
            return command
        observed = command if measured is None else measured
        sample_time = now if feedback_time is None or measured is None else self._finite(
            feedback_time, 'feedback_time')
        if self._last_feedback_time is not None and sample_time < self._last_feedback_time:
            raise ValueError('feedback clock moved backward')
        fresh = self._last_feedback_time is None or sample_time > self._last_feedback_time
        if fresh:
            if velocity is None and self._last_measured is not None:
                velocity = (observed - self._last_measured) / (
                    sample_time - self._last_feedback_time)
            self._feedback_velocity = velocity
            self._last_measured = observed.copy()
            self._last_feedback_time = sample_time
        velocity = self._feedback_velocity
        self._last_time = now
        if self.blocked:
            return self._limited(command, self._hold, dt, speed)
        if self.done:
            return self._limited(command, self.home, dt, speed)

        while True:
            target = self.waypoints[self.phase + 1]
            if self._phase_duration is None:
                distance = float(np.max(np.abs(target - self._phase_from)))
                self._phase_duration = max(self.duration * self._fractions[self.phase],
                                           1.5 * distance / speed)
            elapsed = now - self._phase_start
            final = self.phase == len(self.phase_names) - 1
            tolerance = self.final_tolerance if final else self.arrival_tolerance
            position_error = float(np.max(np.abs(observed - target)))
            arrived = (position_error <= tolerance
                       and np.max(np.abs(command - target)) <= tolerance
                       and velocity is not None
                       and np.max(np.abs(velocity)) <= self.velocity_tolerance)
            if final:
                # Core removes a completed plan. Finish the command trajectory
                # exactly before allowing measured tolerance to certify home.
                arrived = arrived and np.max(np.abs(command - self.home)) <= 1e-9
                if fresh:
                    self._final_count = self._final_count + 1 if arrived else 0
                if self._final_count >= self.final_samples:
                    self.done = True
                    self.status = 'home complete'
                    return self._limited(command, self.home, dt, speed)
            elif fresh:
                self._arrival_count = self._arrival_count + 1 if arrived else 0
            if not final and self._arrival_count >= 3:
                self.phase += 1
                self._phase_start = now
                self._phase_from = command.copy()
                self._phase_duration = None
                self._best_error = math.inf
                self._last_progress = now + self.stall_grace
                self._arrival_count = 0
                self.status = f'returning home phase {self.phase + 1}/{len(self.phase_names)}'
                fresh = False
                continue

            timeout = self.final_timeout if final else self.phase_timeout
            if elapsed > self._phase_duration + timeout:
                self._block('final timeout' if final else 'phase timeout', command, measured)
                return self._limited(command, self._hold, dt, speed)
            if fresh and position_error < self._best_error - 0.001:
                self._best_error = position_error
                self._last_progress = max(now, self._phase_start + self.stall_grace)
            if (measured is not None and position_error > tolerance
                    and elapsed >= self.stall_grace
                    and now - self._last_progress >= self.stall_timeout):
                self._block('stalled feedback', command, measured)
                return self._limited(command, self._hold, dt, speed)
            alpha = min(1.0, elapsed / self._phase_duration)
            smooth = alpha * alpha * (3.0 - 2.0 * alpha)
            desired = self._phase_from + smooth * (target - self._phase_from)
            return self._limited(command, desired, dt, speed)
