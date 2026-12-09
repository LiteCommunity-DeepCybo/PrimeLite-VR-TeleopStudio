"""Bounded, ROS-independent aggregation of per-step IK evidence."""

from collections import deque
import json
import math
from numbers import Real
import re


SIDES = ('left', 'right')
METRICS = ('position_error_m', 'orientation_error_rad', 'joint_limit_margin_rad')
# Measured feedback against the commanded pose. Simulation has no measured
# hardware state, so these are aggregated only when a step supplies them and
# their absence never counts as an invalid field.
MEASURED_METRICS = (
    'measured_joint_error_rad', 'measured_position_error_m',
    'measured_orientation_error_rad', 'return_tolerance_rad')
_MEASURED_ANGLE = re.compile(
    r'([a-zA-Z_][a-zA-Z_0-9]*)=[+-]?(?:\d+(?:\.\d*)?|\.\d+)'
    r'(?:[eE][+-]?\d+)?(?= deg \[)')
_JOINT_NAME = re.compile(r'[a-zA-Z_][a-zA-Z_0-9]{0,79}')


def _status_key(status):
    if status.startswith(tuple(
            side + ' feedback outside URDF limits; check calibration: ' for side in SIDES)):
        # Keep side, joint inventory and limits: only the changing measured
        # angle is incidental to the same fault. The original status is intact.
        return _MEASURED_ANGLE.sub(r'\1=<reading>', status)
    return status


def _number(value):
    if isinstance(value, Real) and not isinstance(value, bool):
        try:
            result = float(value)
        except (OverflowError, ValueError):
            return None
        if math.isfinite(result):
            return result
    return None


def _vector(value, length):
    if not isinstance(value, (list, tuple)) or len(value) != length:
        return None
    result = [_number(item) for item in value]
    return result if all(item is not None for item in result) else None


def _pose(value):
    if not isinstance(value, dict):
        return None
    position = _vector(value.get('position'), 3)
    orientation = _vector(value.get('orientation_xyzw'), 4)
    if position is None or orientation is None:
        return None
    return {'position': position, 'orientation_xyzw': orientation}


def _snapshot(sample):
    """Copy one attempt using a fixed field inventory and finite numeric values."""
    snapshot = {name: value for name in (
        *METRICS, *MEASURED_METRICS,
        'attempt_position_error_m', 'attempt_orientation_error_rad')
        if (value := _number(sample.get(name))) is not None}
    snapshot['reason'] = str(sample.get('reason', ''))[:160]
    for name in ('accepted', 'progress', 'limited'):
        snapshot[name] = sample.get(name) is True
    elapsed = _number(sample.get('solve_ms'))
    if elapsed is not None and elapsed >= 0:
        snapshot['solve_ms'] = elapsed
    for name in ('command_q', 'measured_q'):
        q = _vector(sample.get(name), 7)
        if q is not None:
            snapshot[name] = q
    for name in ('command_pose', 'desired_pose', 'attempted_pose', 'controller_pose',
                 'controller_origin_pose', 'robot_origin_pose'):
        pose = _pose(sample.get(name))
        if pose is not None:
            snapshot[name] = pose
    joint = sample.get('measured_worst_joint')
    if isinstance(joint, str) and _JOINT_NAME.fullmatch(joint):
        snapshot['measured_worst_joint'] = joint
    return snapshot


class StatusLogLimiter:
    """Rate-limit enabled-state chatter while logging every distinct fault immediately."""

    def __init__(self):
        self.last_logged = None
        self.last_key = None
        self.last_enabled_log = -math.inf

    def should_log(self, status, now):
        key = _status_key(status)
        if key == self.last_key:
            return False
        if status.startswith('enabled;'):
            if now - self.last_enabled_log < 1.0:
                return False
            self.last_enabled_log = now
        self.last_logged = status
        self.last_key = key
        return True


class IKDiagnostics:
    """One compact JSON summary per second; no file, DDS or solver operations.

    The engine replaces ``telemetry`` each step. Only attempted sides enter
    counters. Timing samples are bounded even when the output rate changes;
    p95 uses the latest 256 samples, while maxima cover the entire window.
    pose/q snapshots keep the latest attempt and latest limited attempt in the
    window, including accepted motion that never triggered an IK limit.
    """

    def __init__(self, now):
        self.window_start = now
        self.sequence = 0
        self._reset()

    def _reset(self):
        self.sides = {
            side: {'attempts': 0, 'accepted': 0, 'progress': 0, 'limited': 0,
                   'invalid_fields': 0, 'timings': deque(maxlen=256),
                   'max_solve_ms': None,
                   'metrics': {}, 'extremes': {}, 'latest_sample': None,
                   'last_limited': None}
            for side in SIDES}
        self.tick_ms = deque(maxlen=256)
        self.max_tick_ms = None

    def record(self, telemetry, tick_ms=None):
        elapsed = _number(tick_ms)
        if elapsed is not None and elapsed >= 0:
            self.tick_ms.append(elapsed)
            self.max_tick_ms = max(elapsed, self.max_tick_ms or 0.0)
        if not isinstance(telemetry, dict):
            return
        for side in SIDES:
            sample = telemetry.get(side)
            if not isinstance(sample, dict) or sample.get('attempted') is not True:
                continue
            bucket = self.sides[side]
            bucket['attempts'] += 1
            for key in ('accepted', 'progress', 'limited'):
                bucket[key] += int(sample.get(key) is True)
            elapsed = _number(sample.get('solve_ms'))
            if elapsed is not None and elapsed >= 0:
                bucket['timings'].append(elapsed)
                bucket['max_solve_ms'] = max(elapsed, bucket['max_solve_ms'] or 0.0)
            else:
                bucket['invalid_fields'] += 1
            for name in METRICS:
                value = _number(sample.get(name))
                if value is None:
                    bucket['invalid_fields'] += 1
                    continue
                bucket['metrics'][name] = value
                previous = bucket['extremes'].get(name, value)
                bucket['extremes'][name] = (
                    min(previous, value) if name == 'joint_limit_margin_rad'
                    else max(previous, value))
            for name in MEASURED_METRICS:
                if name not in sample:
                    continue
                value = _number(sample.get(name))
                if value is None:
                    bucket['invalid_fields'] += 1
                    continue
                bucket['metrics'][name] = value
                bucket['extremes'][name] = max(
                    bucket['extremes'].get(name, value), value)
            bucket['latest_sample'] = _snapshot(sample)
            if sample.get('limited') is True:
                bucket['last_limited'] = _snapshot(sample)

    @staticmethod
    def _timing(values, maximum=None):
        if not values:
            return None
        ordered = sorted(values)
        return {'p95': ordered[math.ceil(.95 * len(ordered)) - 1],
                'max': ordered[-1] if maximum is None else maximum}

    def summary(self, now, *, mode, status):
        if now - self.window_start < 1.0:
            return None
        window = now - self.window_start
        self.window_start = now
        if not any(bucket['attempts'] for bucket in self.sides.values()):
            self._reset()
            return None
        output = {'sequence': self.sequence + 1, 'window_s': window,
                  'mode': str(mode), 'status': str(status)[:384],
                  'tick_ms': self._timing(self.tick_ms, self.max_tick_ms), 'sides': {}}
        for side, bucket in self.sides.items():
            if not bucket['attempts']:
                continue
            output['sides'][side] = {
                key: bucket[key] for key in (
                    'attempts', 'accepted', 'progress', 'limited', 'invalid_fields')}
            output['sides'][side].update(
                solve_ms=self._timing(bucket['timings'], bucket['max_solve_ms']),
                latest=bucket['metrics'], extremes=bucket['extremes'],
                latest_sample=bucket['latest_sample'],
                last_limited=bucket['last_limited'])
        self.sequence += 1
        self._reset()
        return 'VR_DIAGNOSTICS ' + json.dumps(output, ensure_ascii=False, allow_nan=False,
                                              separators=(',', ':'))
