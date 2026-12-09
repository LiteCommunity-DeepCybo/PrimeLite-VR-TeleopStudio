"""Explicit stop classification and a release gate for simulation recovery."""

from enum import Enum
import math


class StopKind(Enum):
    STARTUP = 'startup'
    MANUAL = 'manual'
    SOURCE_TIMEOUT = 'source_timeout'
    TRACKING_LOST = 'tracking_lost'
    REFERENCE_CHANGED = 'reference_changed'
    FAULT = 'fault'


RECOVERABLE_STOPS = frozenset((
    StopKind.SOURCE_TIMEOUT, StopKind.TRACKING_LOST, StopKind.REFERENCE_CHANGED,
))


class SimulationRecovery:
    """Require fresh observations and neutral controls for 0.3 continuous seconds.

    The caller decides whether automatic recovery is enabled. Each stop
    generation starts a new interval; cached, invalid and interrupted streams
    never contribute time. No ROS imports or wall-clock sleeps are involved.
    """

    def __init__(self, input_timeout_s, release_s=0.3):
        self.timeout = float(input_timeout_s)
        self.release_s = float(release_s)
        if not all(math.isfinite(value) and value > 0
                   for value in (self.timeout, self.release_s)):
            raise ValueError('recovery timing must be finite and positive')
        self.reset()

    def reset(self):
        self._token = None
        self._since = self._last_seen = self._last_source = None

    def observe(self, *, now, source_time, stop_kind, stop_generation, tracked, released):
        if (stop_kind not in RECOVERABLE_STOPS or not tracked or not released
                or not math.isfinite(now) or not math.isfinite(source_time)
                or not 0 <= now - source_time <= self.timeout):
            self.reset()
            return False
        token = (stop_kind, stop_generation)
        interrupted = (
            token != self._token or self._last_seen is None
            or not 0 < now - self._last_seen <= self.timeout
            or not 0 < source_time - self._last_source <= self.timeout
        )
        if interrupted:
            self._since = now
        self._token = token
        self._last_seen, self._last_source = now, source_time
        return now - self._since >= self.release_s - 1e-12
