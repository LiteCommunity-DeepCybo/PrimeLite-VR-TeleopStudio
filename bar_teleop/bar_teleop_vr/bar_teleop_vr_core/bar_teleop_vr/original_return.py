"""Faithful port of the original Lite-teleop staged return-to-zero.

Source: Lite-teleop ``pico4ultra-v3``, ``src/teleop.py``
(``_build_return_waypoints``, ``_start_arm_return``, ``_return_targets_for_side``,
``_return_traj_at``). Constants below are the original defaults.

How the original returns an arm:

* A staged joint-space route is built from the *measured* pose: tuck the elbow
  and home the shoulder pitch/roll and the wrist, yaw outward, lower the elbow
  at the side, then close the yaw.
* Each stage is one smoothstep interpolation over a fraction of the nominal
  return time. The command is a pure function of elapsed time; nothing monitors
  the swept volume between the waypoints.
* Advancing a stage needs the measured position and velocity inside a band for
  several consecutive control ticks. The last stage needs a longer settle.
* A stage that times out, stops making progress, or loses feedback enters
  SAFE_HOLD: the target is overwritten with the measured pose so no stale PD
  error keeps pressing an unreachable target, and the operator must press the
  button again to rebuild the plan from where the arm actually is.

There is no self-collision check, no environment model and no contact
detection in that routine. This port deliberately keeps that behaviour: the
route itself is what avoids the table in front of the robot, and nothing here
certifies the swept volume or the space around the arm.
"""

import math

import numpy as np

from .return_motion import ReturnPlan


__all__ = ['OriginalReturnPlan']


# Original `src/teleop.py` defaults, converted to radians.
ARRIVE_TOLERANCE = math.radians(8.0)
ARRIVE_VELOCITY_TOLERANCE = math.radians(5.0)
ARRIVE_NEED = 3
FINAL_TOLERANCE = math.radians(3.0)
FINAL_VELOCITY_TOLERANCE = math.radians(1.5)
FINAL_NEED = 12
PHASE_TIMEOUT = 3.0
FINAL_TIMEOUT = 5.0
PROGRESS_EPSILON = math.radians(1.0)
STALL_GRACE = 0.8
STALL_TIMEOUT = 1.0
STALL_VELOCITY_TOLERANCE = math.radians(0.8)
SKIP_TUCK_THRESHOLD = math.radians(15.0)
#: The original only gates velocity on joints that still carry visible error;
#: a settled wrist must not hold the whole arm back with quantisation noise.
FINAL_MOVING_THRESHOLD = math.radians(0.5)


class OriginalReturnPlan:
    """Stage a joint-space return with measured feedback and no swept-volume check."""

    def __init__(self, side, start_q, home_q, lower, upper, now, *,
                 elbow_tuck=None, side_abduct_deg=80.0, duration=5.0,
                 arrive_tolerance=ARRIVE_TOLERANCE,
                 arrive_velocity_tolerance=ARRIVE_VELOCITY_TOLERANCE,
                 arrive_need=ARRIVE_NEED,
                 final_tolerance=FINAL_TOLERANCE,
                 final_velocity_tolerance=FINAL_VELOCITY_TOLERANCE,
                 final_need=FINAL_NEED,
                 phase_timeout=PHASE_TIMEOUT, final_timeout=FINAL_TIMEOUT,
                 progress_epsilon=PROGRESS_EPSILON,
                 stall_grace=STALL_GRACE, stall_timeout=STALL_TIMEOUT,
                 stall_velocity_tolerance=STALL_VELOCITY_TOLERANCE):
        if side not in ('left', 'right'):
            raise ValueError('side must be left or right')
        # The route itself is the original one, which `ReturnPlan` already
        # derives for the canonical Lite joint order.
        helper = ReturnPlan(side, start_q, home_q, lower, upper, now,
                            duration=duration, side_abduct_deg=side_abduct_deg,
                            elbow_tuck=elbow_tuck)
        self._helper = helper
        self.side = side
        self.lower, self.upper = helper.lower, helper.upper
        self.home = helper.home.copy()
        # The route starts at the measured pose the caller passed as ``start_q``
        # (bounded, because it becomes a command), exactly as the original
        # builds its waypoints from feedback.
        self.waypoints = [np.asarray(point, dtype=float).copy()
                          for point in helper.waypoints]
        self.phase_names = tuple(helper.phase_names)
        self._duration = helper._positive(duration, 'duration')
        self.fractions = tuple(helper.fractions)
        if len(self.waypoints) - 1 != len(self.fractions):
            raise ValueError('return route and stage shares must have equal length')
        self.durations = [max(1e-3, fraction * self._duration)
                          for fraction in self.fractions]
        self.arrive_tolerance = helper._positive(arrive_tolerance, 'arrive_tolerance')
        self.arrive_velocity_tolerance = helper._positive(
            arrive_velocity_tolerance, 'arrive_velocity_tolerance')
        self.final_tolerance = helper._positive(final_tolerance, 'final_tolerance')
        self.final_velocity_tolerance = helper._positive(
            final_velocity_tolerance, 'final_velocity_tolerance')
        self.phase_timeout = helper._positive(phase_timeout, 'phase_timeout')
        self.final_timeout = helper._positive(final_timeout, 'final_timeout')
        self.progress_epsilon = helper._positive(progress_epsilon, 'progress_epsilon')
        self.stall_grace = helper._positive(stall_grace, 'stall_grace', allow_zero=True)
        self.stall_timeout = helper._positive(stall_timeout, 'stall_timeout')
        self.stall_velocity_tolerance = helper._positive(
            stall_velocity_tolerance, 'stall_velocity_tolerance')
        for name, value in (('arrive_need', arrive_need), ('final_need', final_need)):
            if isinstance(value, bool) or not isinstance(value, int) or value < 1:
                raise ValueError(f'{name} must be a positive integer')
        self.arrive_need, self.final_need = arrive_need, final_need
        self.phase = 0
        self.done = False
        self.blocked = False
        self.reason = ''
        self._phase_start = float(now)
        self._phase_elapsed = 0.0
        self._arrive_count = 0
        self._final_count = 0
        self._best_error = math.inf
        self._last_progress = float(now)
        self._measured = None
        self._last_command = self.waypoints[0].copy()
        self.status = f'returning home phase 1/{len(self.phase_names)}'

    @property
    def phases(self):
        return len(self.phase_names)

    def _block(self, reason):
        self.blocked, self.reason = True, str(reason)[:240]
        self.status = 'home held: ' + self.reason

    def _trajectory(self, command_q, dt, max_speed):
        """Advance the current stage's smoothstep trajectory by ``dt`` seconds."""
        previous = self._helper._bounded(command_q, 'command_q')
        self._phase_elapsed += dt
        target = self._command_at(self.phase, self._phase_elapsed)
        step = np.clip(target - previous, -max_speed * dt, max_speed * dt)
        candidate = np.clip(previous + step, self.lower, self.upper)
        self._last_command = candidate.copy()
        return candidate

    def _command_at(self, phase, elapsed):
        """Per-stage smoothstep value, exactly as the original interpolates."""
        if phase >= len(self.phase_names):
            return self.waypoints[-1].copy()
        seconds = self.durations[phase]
        alpha = min(1.0, elapsed / seconds) if seconds > 0 else 1.0
        smooth = alpha * alpha * (3.0 - 2.0 * alpha)
        start, end = self.waypoints[phase], self.waypoints[phase + 1]
        return start + smooth * (end - start)

    def step(self, command_q, measured_q, measured_velocity, now, dt, max_speed):
        """Return the next command; ``blocked``/``done`` describe the outcome."""
        if self.blocked or self.done:
            return self._helper._bounded(command_q, 'command_q')
        now = self._helper._finite(now, 'now')
        dt = self._helper._positive(dt, 'dt', allow_zero=True)
        speed = self._helper._positive(max_speed, 'max_speed')
        if dt <= 0.0 or now < self._phase_start:
            return self._helper._bounded(command_q, 'command_q')
        if measured_q is None:
            # The original never advances a stage without measured feedback; it
            # fails safe instead of trusting the commanded pose.
            if (self.phase < len(self.phase_names)
                    and self._phase_elapsed >= self.durations[self.phase]):
                self._block('missing measured feedback')
            return self._trajectory(command_q, dt, speed)
        # The measured pose is evidence, never a command. It may sit slightly
        # outside the model limits (a straight elbow does), and the original
        # reads it as-is instead of rejecting the whole return.
        measured = self._helper._vector(measured_q, 'measured_q')
        velocity = (None if measured_velocity is None
                    else self._helper._vector(measured_velocity, 'measured_velocity'))
        self._measured = measured.copy()
        final = self.phase >= len(self.phase_names)

        if final:
            candidate = self._trajectory(command_q, dt, speed)
            self._settle(measured, velocity, now, final=True)
            return candidate

        candidate = self._trajectory(command_q, dt, speed)
        self._advance(measured, velocity, now)
        return candidate

    def _advance(self, measured, velocity, now):
        """Original stage gate: measured position and velocity for N ticks."""
        from_index, to_index = self.phase, self.phase + 1
        start, target = self.waypoints[from_index], self.waypoints[to_index]
        active = np.flatnonzero(np.abs(target - start) > math.radians(0.5))
        if not active.size:
            active = np.arange(len(target))
        error = float(np.max(np.abs(measured - target)))
        # Missing velocity evidence is not evidence of rest. The original
        # always had a motor velocity; treating an unknown one as zero would
        # let the arrival gate pass on position alone.
        speed = None if velocity is None else float(np.max(np.abs(velocity[active])))
        if error + self.progress_epsilon < self._best_error:
            self._best_error, self._last_progress = error, now
        self._arrive_count = self._arrive_count + 1 if (
            error <= self.arrive_tolerance
            and speed is not None and speed <= self.arrive_velocity_tolerance) else 0
        elapsed = now - self._phase_start
        if self._arrive_count >= self.arrive_need:
            self.phase += 1
            self._restart_phase(now)
            if self.phase >= len(self.phase_names):
                self.status = 'holding home'
            else:
                self.status = f'returning home phase {self.phase + 1}/{len(self.phase_names)}'
            self._last_progress = now
            return
        if elapsed >= self.durations[from_index] + self.phase_timeout:
            self._block(
                f'phase {from_index + 1} timeout after {elapsed:.1f} s; measured error '
                f'{math.degrees(error):.1f} deg, tolerance '
                f'{math.degrees(self.arrive_tolerance):.1f} deg')
            return
        if (elapsed >= self.stall_grace and error > self.arrive_tolerance
                and speed is not None and speed <= self.stall_velocity_tolerance
                and now - self._last_progress >= self.stall_timeout):
            self._block(
                f'no progress in phase {from_index + 1} for {self.stall_timeout:.1f} s; '
                f'measured error {math.degrees(error):.1f} deg over tolerance '
                f'{math.degrees(self.arrive_tolerance):.1f} deg')

    def _settle(self, measured, velocity, now, *, final):
        """Last stage: the original demands a longer measured settle."""
        tolerance = self.final_tolerance if final else self.arrive_tolerance
        error_vector = np.abs(measured - self.waypoints[-1])
        error = float(np.max(error_vector))
        moving = np.flatnonzero(error_vector > FINAL_MOVING_THRESHOLD)
        if velocity is None:
            speed = None
        elif moving.size:
            speed = float(np.max(np.abs(velocity[moving])))
        else:
            # Nothing still carries a visible error, so no joint can hold the
            # arm back with quantisation noise; this is what the original does.
            speed = 0.0
        limit = self.final_velocity_tolerance if final else self.arrive_velocity_tolerance
        count = self._final_count + 1 if (
            error <= tolerance and speed is not None and speed <= limit) else 0
        self._final_count = count
        needed = self.final_need if final else self.arrive_need
        if count >= needed:
            self.done, self.status = True, 'home complete'
            return
        if now - self._phase_start > self.final_timeout:
            self._block(
                f'final home timeout; measured error {math.degrees(error):.1f} deg over '
                f'tolerance {math.degrees(tolerance):.1f} deg')

    def _restart_phase(self, now):
        self._phase_start = now
        self._phase_elapsed = 0.0
        self._arrive_count = 0
        self._final_count = 0
        self._best_error = math.inf
        self._last_progress = now
        if self.phase >= len(self.phase_names):
            self.status = 'holding home'
