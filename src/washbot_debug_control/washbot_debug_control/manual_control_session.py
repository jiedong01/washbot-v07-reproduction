"""Coordinate browser authority, input decisions and fresh robot feedback.

Feedback and stop epochs must come from the ROS adapter after checking driver
identity and StopConfirmation. The sink must be bounded and non-blocking; it
must publish in call order. This module alone cannot authorize robot motion.
"""
from dataclasses import dataclass
import math
import threading

from .manual_heading_inputs import ManualDecision, ManualHeadingController, ManualSettings, STOP


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _identity(value):
    return (isinstance(value, tuple) and len(value) == 3
            and all(type(part) is int and part > 0 for part in value)
            and value[0] <= 0xFFFF and value[1] <= 0xFFFF)


@dataclass(frozen=True)
class ManualFeedback:
    identity: tuple
    # Oldest receipt time among the required, identity-checked observations.
    observed_at: float
    ready: bool
    heading_rad: float
    actual_vx_mps: float
    actual_wz_rad_s: float
    # None means no fresh STOP confirmation; otherwise the confirmed STOP epoch.
    stopped_epoch: int | None


class ManualControlSession:
    def __init__(self, authority, config, *, feedback_timeout_s, clock):
        if not _number(feedback_timeout_s) or feedback_timeout_s <= 0 or not callable(clock):
            raise ValueError('invalid manual feedback timing')
        self.authority = authority
        self.config = config
        self._clock = clock
        self._feedback_timeout = feedback_timeout_s
        self._lock = threading.RLock()
        self._identity = None
        self._feedback = None
        self._has_been_ready = False
        self._focus_epoch = 0
        self._release_epoch = 0
        self._conflict_epoch = 0
        self._closed = False
        self._end_stop_requested = False
        self._controller = ManualHeadingController(self._settings())
        self._decision = ManualDecision(STOP, 0.0, None, 'initializing', 0)
        self._reason = ''

    def _settings(self):
        v = self.config.applied
        return ManualSettings(v.forward_mps, v.reverse_mps, v.turn_degrees_per_second,
                              v.lead_degrees, v.stop_timeout_s)

    def _feedback_valid(self, feedback, now):
        return (isinstance(feedback, ManualFeedback) and _identity(feedback.identity)
                and _number(now) and _number(feedback.observed_at)
                and 0 <= feedback.observed_at <= now
                and now - feedback.observed_at < self._feedback_timeout
                and feedback.ready is True and _number(feedback.heading_rad)
                and abs(feedback.heading_rad) <= math.pi + .001
                and _number(feedback.actual_vx_mps) and _number(feedback.actual_wz_rad_s)
                and (feedback.stopped_epoch is None
                     or (type(feedback.stopped_epoch) is int and feedback.stopped_epoch >= 0)))

    def _stopped(self, now):
        return (self._decision.mode == STOP and self._feedback_valid(self._feedback, now)
                and self._feedback.identity == self._identity
                and self._feedback.stopped_epoch == self._decision.stop_epoch)

    def step(self, feedback, publish):
        if not callable(publish):
            raise ValueError('manual command sink is required')
        def run(snapshot, now):
            with self._lock:
                if self._closed:
                    raise RuntimeError('manual session is closed')
                valid = self._feedback_valid(feedback, now)
                failure = ''
                if valid and self._identity is not None and feedback.identity != self._identity:
                    failure = 'identity_changed'
                elif not valid and self._has_been_ready:
                    failure = 'feedback_unavailable'
                if failure:
                    self.authority.abort(failure)
                    self._reason = failure
                    self._decision = self._controller.abort(now, failure)
                    self._end_stop_requested = True
                elif not valid:
                    self._reason = '等待底盘与航向反馈'
                    self._decision = ManualDecision(STOP, 0.0, None, 'initializing',
                                                    self._decision.stop_epoch)
                else:
                    if self._identity is None:
                        self._identity = feedback.identity
                    self._has_been_ready = True
                    self._feedback = feedback
                    if snapshot.status != 'open' and not self._end_stop_requested:
                        self._end_stop_requested = True
                        self._decision = self._controller.request_stop_confirmation(
                            now, snapshot.reason)
                    else:
                        if snapshot.focus_epoch != self._focus_epoch:
                            self._focus_epoch = snapshot.focus_epoch
                            self._controller.focus_lost(now)
                        keys = snapshot.keyboard if snapshot.status == 'open' else frozenset()
                        mouse = snapshot.mouse if snapshot.status == 'open' else frozenset()
                        # Preserve edges even when several web messages arrive
                        # between control ticks. Conflict always precedes any
                        # release that followed it; older releases cannot clear it.
                        if snapshot.status == 'open':
                            if snapshot.conflict_epoch != self._conflict_epoch:
                                self._conflict_epoch = snapshot.conflict_epoch
                                self._release_epoch = max(self._release_epoch,
                                                          snapshot.conflict_started_release_epoch)
                                keys, mouse = frozenset('ws'), frozenset()
                            elif snapshot.conflict_open:
                                keys, mouse = frozenset('ws'), frozenset()
                            elif snapshot.release_epoch != self._release_epoch:
                                self._release_epoch = snapshot.release_epoch
                                keys, mouse = frozenset(), frozenset()
                        self._decision = self._controller.update(
                            now=now, keyboard=keys, mouse=mouse,
                            measured_heading=feedback.heading_rad, heading_valid=True,
                            stopped_epoch=feedback.stopped_epoch)
                    self._reason = self._decision.reason
                    if self._decision.phase == 'failed':
                        self.authority.abort('stop_not_confirmed' if
                                             self._decision.reason == 'stop_not_confirmed'
                                             else 'internal_error')
                try:
                    publish(self._decision)
                except Exception as error:
                    reason = getattr(error, 'reason', 'component_failed')
                    if reason not in ('ownership_conflict', 'identity_changed', 'stop_not_confirmed'):
                        reason = 'component_failed'
                    self.authority.abort(reason)
                    self._controller.abort(now, reason)
                    self._reason = reason
                    raise
                return self._decision
        return self.authority.with_snapshot(self._clock, run)

    def status(self):
        with self._lock:
            now = self._clock()
            fresh = (self._feedback_valid(self._feedback, now)
                     and self._feedback.identity == self._identity)
            current = self._feedback if fresh else None
            feedback_age = (now - self._feedback.observed_at
                            if isinstance(self._feedback, ManualFeedback) and _number(now)
                            and _number(self._feedback.observed_at)
                            and 0 <= self._feedback.observed_at <= now else None)
            target = self._decision.heading if self._decision.mode != STOP else None
            error = (math.atan2(math.sin(target - current.heading_rad),
                                math.cos(target - current.heading_rad))
                     if current is not None and target is not None else None)
            config = self.config.applied
            return {
                'ready': fresh and self._has_been_ready and not self._closed,
                'feedback_fresh': bool(fresh),
                'feedback_age_s': feedback_age,
                'stopped_confirmed': bool(fresh and self._stopped(now)),
                'phase': self._decision.phase,
                'reason': self._reason,
                'actual_heading_rad': current.heading_rad if current else None,
                'target_heading_rad': target,
                'heading_error_rad': error,
                'actual_vx_mps': current.actual_vx_mps if current else None,
                'actual_wz_rad_s': current.actual_wz_rad_s if current else None,
                'parameters': {name: getattr(config, name) for name in (
                    'forward_mps', 'reverse_mps', 'turn_degrees_per_second', 'lead_degrees')},
            }

    def finish(self):
        def close(snapshot, now):
            with self._lock:
                if self._closed:
                    raise RuntimeError('manual session is closed')
                normal = snapshot.reason in ('operator_requested_exit', 'terminal_requested_exit')
                stopped = self._stopped(now) and self._decision.phase != 'failed'
                self._closed = True
                saved = self.config.close(normal_exit=normal, stop_confirmed=stopped)
                if not normal or not stopped:
                    return 'discarded'
                return 'saved' if saved else 'unchanged'
        return self.authority.with_snapshot(self._clock, close)
