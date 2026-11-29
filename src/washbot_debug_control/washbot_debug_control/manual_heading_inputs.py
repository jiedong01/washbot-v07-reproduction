"""Transport-independent, fail-closed manual absolute-heading input logic.

The caller owns session/lease checks and must pass a stop epoch only after fresh
feedback from the current robot identity confirms the requested stop.
"""
from dataclasses import dataclass
import math


STOP = 'stop'
HEADING = 'heading'
_DIRECTIONS = frozenset('wasd')


def _angle(value):
    return math.atan2(math.sin(value), math.cos(value))


@dataclass(frozen=True)
class ManualSettings:
    forward_mps: float = 0.05
    reverse_mps: float = 0.05
    turn_degrees_per_second: float = 5.0
    lead_degrees: float = 10.0
    stop_timeout: float = 2.0

    def __post_init__(self):
        values = (
            self.forward_mps, self.reverse_mps, self.turn_degrees_per_second,
            self.lead_degrees, self.stop_timeout,
        )
        if not all(type(v) in (int, float) and math.isfinite(v) for v in values):
            raise ValueError('manual settings must be finite')
        if not (0 < self.forward_mps <= 0.2 and 0 < self.reverse_mps <= 0.2):
            raise ValueError('manual linear speed exceeds the driver contract')
        if not (0 < self.turn_degrees_per_second <= 180 and 0 < self.lead_degrees < 180):
            raise ValueError('invalid heading advance or lead')
        if not (0 < self.stop_timeout <= 60):
            raise ValueError('invalid stop confirmation timeout')


@dataclass(frozen=True)
class ManualDecision:
    mode: str
    vx: float
    heading: float | None
    phase: str
    stop_epoch: int
    reason: str = ''


class ManualHeadingController:
    """Converts held inputs into heading goals; never confirms physical motion."""

    def __init__(self, settings):
        self.settings = settings
        self._last_time = None
        self._phase = 'idle'
        self._target = None
        self._turn = 0
        self._last_input = None
        self._stop_epoch = 0
        self._stop_started = None
        self._stop_confirmed = False
        self._stopping = True
        self._requires_neutral = False
        self._waiting_stop = False
        self._failure = ''

    def _check_time(self, now):
        if not math.isfinite(now) or (self._last_time is not None and now < self._last_time):
            self._failure = 'invalid_monotonic_time'
            return False
        return True

    def _stop(self, now, phase, reason=''):
        if not self._stopping:
            self._stop_epoch += 1
            self._stop_started = now
            self._stop_confirmed = False
        self._stopping = True
        self._target = None
        self._turn = 0
        self._phase = phase
        return ManualDecision(STOP, 0.0, None, phase, self._stop_epoch, reason)

    def abort(self, now, reason):
        self._failure = reason or 'session_aborted'
        self._waiting_stop = False
        return self._stop(now, 'failed', self._failure)

    def request_stop_confirmation(self, now, reason=''):
        """Issue a new STOP epoch even if a previous STOP was confirmed."""
        if not self._check_time(now):
            return self.abort(now, self._failure)
        self._last_time = now
        self._waiting_stop = False
        if self._stopping:
            self._stop_epoch += 1
            self._stop_started = now
            self._stop_confirmed = False
        return self._stop(now, 'stopping', reason)

    def focus_lost(self, now):
        if not self._check_time(now):
            return self.abort(now, self._failure)
        self._last_time = now
        self._waiting_stop = False
        self._requires_neutral = True
        return self._stop(now, 'neutral_required', 'focus_lost')

    def update(self, *, now, keyboard, mouse, measured_heading, heading_valid,
               stopped_epoch=None):
        if not self._check_time(now):
            return self.abort(now, self._failure)
        dt = 0.0 if self._last_time is None else now - self._last_time
        self._last_time = now
        if self._failure:
            return self._stop(now, 'failed', self._failure)
        if (not heading_valid or not isinstance(measured_heading, (int, float))
                or not math.isfinite(measured_heading)
                or abs(measured_heading) > math.pi + 0.001):
            return self.abort(now, 'heading_unavailable')
        if not isinstance(keyboard, frozenset) or not isinstance(mouse, frozenset):
            return self.abort(now, 'invalid_inputs')
        held = keyboard | mouse
        if not held <= _DIRECTIONS:
            return self.abort(now, 'invalid_inputs')
        if (self._stopping and self._stop_started is not None
                and stopped_epoch == self._stop_epoch):
            self._stop_confirmed = True
        if (self._stopping and self._stop_started is not None
                and not self._stop_confirmed
                and now - self._stop_started >= self.settings.stop_timeout):
            return self.abort(now, 'stop_not_confirmed')

        if len(held) > 1:
            self._requires_neutral = True
            self._waiting_stop = False
            return self._stop(now, 'conflict', 'direction_conflict')
        if self._requires_neutral:
            if held:
                return self._stop(now, self._phase, 'release_all_inputs')
            self._requires_neutral = False
            return self._stop(now, 'idle')

        direction = 1 if 'w' in held else -1 if 's' in held else 0
        turn = 1 if 'a' in held else -1 if 'd' in held else 0
        if self._waiting_stop:
            if not held:
                self._waiting_stop = False
                return self._stop(now, 'idle')
            if not self._stop_confirmed:
                return self._stop(now, 'waiting_stop', 'waiting_for_fresh_stop')
            self._waiting_stop = False
        if not held:
            return self._stop(now, 'idle')
        current_input = next(iter(held))
        if self._last_input is not None and current_input != self._last_input and not self._stop_confirmed:
            self._waiting_stop = True
            return self._stop(now, 'waiting_stop', 'direction_change_requires_stop')

        actual = _angle(measured_heading)
        if self._target is None:
            self._target = actual
            dt = 0.0
        elif turn and self._turn and turn != self._turn:
            self._target = actual
            dt = 0.0
        if turn:
            lead = math.radians(self.settings.lead_degrees)
            error = _angle(self._target - actual)
            error = max(-lead, min(lead, error + turn *
                        math.radians(self.settings.turn_degrees_per_second) * dt))
            self._target = _angle(actual + error)
            self._turn = turn

        vx = (self.settings.forward_mps if direction > 0 else
              -self.settings.reverse_mps if direction < 0 else 0.0)
        self._last_input = current_input
        self._stopping = False
        self._stop_started = None
        self._stop_confirmed = False
        self._phase = 'active'
        return ManualDecision(HEADING, vx, self._target, self._phase, self._stop_epoch)
