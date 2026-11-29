"""Ordered P6 manual inputs and correlated stop decisions.

All input calls happen at the web authority boundary, in the order received.
This module never treats a ROS publish or an old stop snapshot as stopping.
"""
from dataclasses import dataclass
import math
import threading



MAX_SEQUENCE = (1 << 64) - 1
DIRECTIONS = {'w': 1, 's': 2, 'a': 3, 'd': 4}
STOP_CONFIRMED = 3
STOP_UNCONFIRMED = 4
PHASE_FAULT = 5
RECOVERY_REASONS = ('active', 'active_motion_locked',
                    'awaiting_stop_confirmation_or_health',
                    'awaiting_release', 'awaiting_release_stopped')
PRESS_TRIGGERS = frozenset(('keydown', 'pointerdown'))


@dataclass(frozen=True)
class P6View:
    identity: tuple | None
    active: bool
    healthy: bool
    reason: str
    stop_id: int
    stop_state: int
    goal_id: int
    goal_direction: int
    stopped_link: bool
    motion_phase: int = 1
    action_id: int = 0
    revision: int = 0
    target: int | None = None
    progress: int | None = None
    unit: int = 0
    actual_vx_mps: float | None = None
    actual_wz_rad_s: float | None = None
    actual_heading_rad: float | None = None
    motion_reason: str = ''
    feedback_valid: bool | None = None
    blocked: bool = False
    fault: bool = False
    observed_ns: int = 0


class ManualP6Control:
    """Serialize page inputs with identity-checked owner state snapshots."""

    def __init__(self, publish, *, timeout_ms, stop_timeout_s, clock_ns, timeout_stop_request=None):
        if (not callable(publish) or not callable(clock_ns)
                or type(timeout_ms) is not int or timeout_ms <= 0
                or type(stop_timeout_s) not in (int, float)
                or not math.isfinite(stop_timeout_s) or stop_timeout_s <= 0):
            raise ValueError('invalid P6 manual controller settings')
        self._publish, self._clock = publish, clock_ns
        self._valid_ms = timeout_ms
        self._valid_ns = self._valid_ms * 1_000_000
        self._stop_timeout_ns = round(stop_timeout_s * 1_000_000_000)
        self._lock = threading.RLock()
        self._sequence = 0
        self._view = None
        self._identity = None
        self._held = frozenset()
        self._last_issued = 0
        self._last_published_serial = 0
        self._input_serial = 0
        self._direction = 0
        self._dirty = False
        self._pending = False
        self._stop_baseline = 0
        self._pending_stop_id = 0
        self._stop_started = 0
        self._exit_stop_started_ns = None
        self._stop_confirmed = False
        self._known_stop_id = 0
        self._neutral_required = False
        self._owner_latched = False
        self._normal_wait = False
        self._local_stop_wait = False
        self._failure = ''
        self._failure_source = None
        self._failure_at_ns = None
        self._ending = False
        self._phase = 'initializing'
        self._reason = ''
        self._goal_baseline = 0
        self._goal_direction = 0
        self._timeout_stop_request = timeout_stop_request
        self._motion_stop_baseline = 0
        self._recovery = ''
        self._recovery_epoch = 0
        self._new_press_required = False
        self._timeout_stop_sequence = 0
        self._expiry_ns = None
        self._expiry_age_ms = None
        self._expiry_source = None
        self._recovery_since_ns = 0

    def _send(self, direction, issued, valid):
        if self._sequence >= MAX_SEQUENCE:
            self._failure = 'sequence_exhausted'
            self._phase = 'failed'
            self._reason = self._failure
            return False
        self._sequence += 1
        self._publish(self._sequence, direction, issued, valid)
        return True

    def _request_stop(self, issued=0, *, fresh=False):
        now = self._clock()
        if self._ending and self._exit_stop_started_ns is None:
            # Keep the final STOP's start after the live wait timer is cleared.
            self._exit_stop_started_ns = self._stop_started if self._pending else now
        valid = self._valid_ms if fresh and 0 < issued <= now and now - issued < self._valid_ns else 0
        issued = issued if valid else 0
        if not self._send(0, issued, valid):
            return
        if not self._failure and not self._owner_latched:
            self._local_stop_wait = True
        if self._pending:
            return
        current = self._view
        # Deduplication is safe only when this handle has issued no motion since
        # the already matched confirmation. A previous snapshot after motion
        # cannot confirm this STOP.
        idle_match = (not self._dirty and self._known_stop_id and current
                      and current.identity == self._identity
                      and current.stop_id == self._known_stop_id
                      and current.stop_state == STOP_CONFIRMED)
        if idle_match:
            self._stop_confirmed = True
            return
        self._stop_baseline = current.stop_id if current else 0
        self._pending_stop_id = 0
        self._stop_started = now
        self._stop_confirmed = False
        self._pending = True

    def _fail(self, reason, *, source=None, at_ns=None, stop=True):
        if self._failure:
            return
        self._failure = reason
        self._recovery = ''
        self._new_press_required = False
        self._failure_source = source
        self._failure_at_ns = at_ns or self._clock()
        self._ending = True
        self._normal_wait = False
        self._local_stop_wait = False
        self._reason, self._phase = reason, 'failed'
        self._held = frozenset()
        if stop:
            self._request_stop()
        if reason in ('identity_changed', 'feedback_unavailable', 'stop_not_confirmed'):
            self._stop_confirmed = False

    def _owner_healthy(self):
        v = self._view
        return bool(v and v.identity == self._identity and v.active and v.healthy
                    and (v.motion_phase in (1, 2, 3, 4)
                         or v.motion_phase == 0 and v.motion_reason == 'goal_queued_awaiting_mcu_acceptance')
                    and v.stop_state != STOP_UNCONFIRMED)

    def _can_start(self):
        return self._owner_healthy() and self._view.reason == 'active'

    def observe(self, view):
        if not isinstance(view, P6View):
            raise ValueError('invalid P6 owner view')
        with self._lock:
            if self._view is not None and view.observed_ns < self._view.observed_ns:
                return
            if self._identity is None:
                if (view.identity and view.active and view.healthy
                        and view.reason == 'active'
                        and view.motion_phase in (1, 2, 3, 4)
                        and view.stop_state != STOP_UNCONFIRMED):
                    self._identity = view.identity
                    if view.stop_state == STOP_CONFIRMED and view.stop_id:
                        self._known_stop_id = view.stop_id
                    self._phase = 'idle'
                self._view = view
                return
            if view.identity != self._identity:
                self._fail('identity_changed', source='owner_identity_changed')
                return
            self._view = view
            if self._failure:
                return
            now = self._clock()
            if self._recovery or self._expire_held_input(now):
                if self._recovery:
                    self._advance_timeout_recovery(now)
                return
            recovery = view.reason in ('awaiting_stop_confirmation_or_health',
                                       'awaiting_release', 'awaiting_release_stopped')
            feedback_valid = (view.healthy if view.feedback_valid is None else view.feedback_valid)
            expected_wait = bool(self._local_stop_wait and not self._owner_latched
                                 and (self._pending or self._stop_confirmed)
                                 and view.reason in ('active', 'active_motion_locked'))
            if (not view.active or not feedback_valid or view.fault
                    or view.motion_phase == PHASE_FAULT or view.stop_state == STOP_UNCONFIRMED
                    or view.blocked and not expected_wait):
                self._fail('feedback_unavailable', source=(
                    'session_inactive' if not view.active else
                    'invalid_feedback_view' if not feedback_valid else
                    'owner_fault' if view.fault else
                    'motion_fault' if view.motion_phase == PHASE_FAULT else
                    'owner_stop_unconfirmed' if view.stop_state == STOP_UNCONFIRMED else
                    'unexpected_link_block'))
                return
            if recovery and not self._owner_latched:
                # A fault/gap invalidates the old held input. A release sent
                # before matching STOPPED and healthy awaiting_release is not
                # the new authorization required by the owner.
                self._owner_latched = True
                self._normal_wait = False
                self._local_stop_wait = False
                self._neutral_required = True
                self._held = frozenset()
                self._request_stop()
                if (self._pending and view.stop_state == 2 and view.stop_id
                        and view.stop_id != self._known_stop_id):
                    self._stop_baseline = self._known_stop_id
                self._phase, self._reason = 'neutral_required', 'release_all_inputs'
            if (self._pending and view.stop_id and view.stop_id != self._stop_baseline
                    and view.stop_state in (2, STOP_CONFIRMED)):
                if self._pending_stop_id and self._pending_stop_id != view.stop_id:
                    self._fail('feedback_unavailable', source='pending_stop_id_changed')
                    return
                self._pending_stop_id = view.stop_id
            # The two ROS snapshots may arrive a few milliseconds apart. While
            # our own STOP is pending, retain input but never publish motion.
            # Once a new stop ID appears, every later confirmation must match it.
            expected_stop = bool(expected_wait and
                                 (self._pending or self._stop_confirmed and
                                  view.stop_id == self._known_stop_id))
            if (view.reason == 'active_motion_locked' and not expected_stop and not self._ending):
                self._fail('feedback_unavailable', source='unexpected_motion_lock')
                return
            if (view.reason not in ('active', 'active_motion_locked',
                                    'awaiting_release', 'awaiting_release_stopped',
                                    'awaiting_stop_confirmation_or_health')
                    and not self._ending):
                self._fail('feedback_unavailable', source='unexpected_owner_state')
                return
            if (self._pending and view.stop_state == STOP_CONFIRMED
                    and self._pending_stop_id and view.stop_id == self._pending_stop_id):
                self._pending = False
                self._stop_confirmed = True
                self._known_stop_id = view.stop_id
                self._dirty = False
                self._direction = 0
                if not self._held and not self._owner_latched:
                    self._phase, self._reason = 'idle', ''
            if self._owner_latched and view.reason == 'active' and not self._neutral_required:
                self._owner_latched = False
            self._advance()

    def _recovery_feedback_valid(self):
        view = self._view
        return bool(view and view.identity == self._identity and view.active and view.healthy
                    and (view.feedback_valid is not False) and not view.blocked and not view.fault
                    and view.motion_phase != PHASE_FAULT and view.reason in RECOVERY_REASONS)

    def _expire_held_input(self, now):
        if self._failure or self._ending or not self._held or self._neutral_required:
            return False
        age = now - self._last_issued
        # The owner rounds both its control clock and remaining validity down
        # to ms. It may already be braking just before the exact host deadline.
        owner_first = (self._timeout_stop_request is not None and self._dirty and self._view
                       and self._view.reason in ('awaiting_stop_confirmation_or_health', 'awaiting_release')
                       and self._valid_ns - 2_000_000 <= age < self._valid_ns)
        if 0 <= age < self._valid_ns and not owner_first:
            return False
        if age < 0 or self._timeout_stop_request is None:
            self._fail('input_timeout', source=('held_input_clock_regressed' if age < 0
                                                else 'held_input_deadline'), at_ns=now)
            return True
        if not self._recovery_feedback_valid():
            self._fail('feedback_unavailable', source='input_timeout_feedback_invalid', at_ns=now)
            return True

        self._held = frozenset()
        self._pending = True
        self._stop_confirmed = False
        self._pending_stop_id = 0
        self._stop_baseline = self._motion_stop_baseline if self._dirty else self._known_stop_id
        self._stop_started = self._recovery_since_ns = now
        self._expiry_ns = now
        self._expiry_age_ms = age / 1_000_000
        self._expiry_source = 'owner_already_stopping' if owner_first else 'held_input_deadline'
        self._normal_wait = self._local_stop_wait = False
        self._new_press_required = False
        self._recovery = self._phase = 'stopping'
        self._reason = 'input_timeout_recoverable'
        if self._send(0, 0, 0):
            self._timeout_stop_sequence = self._sequence
        return True

    def _advance_timeout_recovery(self, now):
        view = self._view
        if not self._recovery_feedback_valid():
            self._fail('feedback_unavailable', source='input_recovery_feedback_lost')
            return
        if view.stop_state == STOP_UNCONFIRMED:
            self._fail('stop_not_confirmed', source='input_recovery_stop_unconfirmed', stop=False)
            return
        if (self._recovery in ('stopping', 'rearming')
                and now - self._recovery_since_ns >= self._stop_timeout_ns):
            source = ('stop_confirmation_deadline' if self._recovery == 'stopping'
                      else 'input_recovery_release_deadline')
            self._fail('stop_not_confirmed', source=source, at_ns=now, stop=False)
            return
        if self._recovery == 'stopping' and not self._pending_stop_id:
            request = self._timeout_stop_request(
                self._timeout_stop_sequence, self._identity, self._stop_started)
            if request and request > self._stop_baseline:
                self._pending_stop_id = request
        matched = (self._pending_stop_id and view.stop_id == self._pending_stop_id
                   and view.stop_state == STOP_CONFIRMED and view.stopped_link
                   and view.reason in ('active', 'awaiting_release'))
        if self._recovery == 'stopping':
            if not matched:
                return
            self._pending = self._dirty = False
            self._stop_confirmed = True
            self._known_stop_id = self._pending_stop_id
            self._direction = self._goal_direction = 0
            self._recovery_epoch += 1
            self._recovery = self._phase = 'stopped_wait_release'
            self._reason = 'input_timeout_release_all'
        elif not matched:
            self._fail('feedback_unavailable', source='input_recovery_stop_identity_lost')
        elif self._recovery == 'rearming' and view.reason == 'active' and view.motion_phase == 1:
            self._recovery = ''
            self._recovery_epoch += 1
            self._new_press_required = True
            self._neutral_required = self._owner_latched = False
            self._phase, self._reason = 'idle', 'input_timeout_press_again'

    def _advance(self):
        now = self._clock()
        if self._recovery:
            self._advance_timeout_recovery(now)
            return
        if ((self._pending or self._local_stop_wait and not self._can_start())
                and self._stop_started and now - self._stop_started >= self._stop_timeout_ns):
            self._fail('stop_not_confirmed' if self._pending else 'feedback_unavailable',
                       source='stop_confirmation_deadline' if self._pending else 'stop_health_deadline',
                       at_ns=now, stop=False)
            return
        if self._local_stop_wait and not self._pending and self._can_start() and not self._held:
            self._normal_wait = False
            self._local_stop_wait = False
            self._stop_started = 0
            self._phase, self._reason = 'idle', ''
        if self._failure or self._ending or not self._held or self._neutral_required:
            return
        if self._expire_held_input(now):
            return
        if self._pending or self._owner_latched or not self._can_start():
            self._phase, self._reason = 'waiting_stop', 'waiting_for_fresh_stop'
            return
        wanted = DIRECTIONS[next(iter(self._held))]
        if self._direction and self._direction != wanted:
            self._normal_wait = True
            self._request_stop(self._last_issued, fresh=True)
            self._phase, self._reason = 'waiting_stop', 'direction_change_requires_stop'
            return
        if self._last_published_serial == self._input_serial:
            return
        # Reserve the last sequence value for a STOP; never wrap.
        if self._sequence >= MAX_SEQUENCE - 1:
            self._request_stop()
            self._fail('sequence_exhausted', stop=False)
            return
        if not self._direction:
            self._motion_stop_baseline = self._view.stop_id
            self._goal_baseline = self._view.goal_id
            self._goal_direction = wanted
        if self._send(wanted, self._last_issued, self._valid_ms):
            self._direction = wanted
            self._normal_wait = False
            self._local_stop_wait = False
            self._last_published_serial = self._input_serial
            self._dirty = True
            self._new_press_required = False
            self._stop_confirmed = False
            self._phase, self._reason = 'active', ''

    def input(self, held, issued, *, recovery_epoch=0, trigger=''):
        if (not isinstance(held, frozenset) or not held <= DIRECTIONS.keys()
                or type(issued) is not int or issued <= 0):
            raise ValueError('invalid P6 manual input')
        with self._lock:
            if self._failure or self._ending or self._expire_held_input(self._clock()):
                return False
            if type(recovery_epoch) is not int or recovery_epoch != self._recovery_epoch:
                return False
            if self._recovery:
                if self._recovery != 'stopped_wait_release' or held:
                    return False
                now = self._clock()
                if not self._recovery_feedback_valid() or not 0 <= now - issued < self._valid_ns:
                    return False
                if not self._send(0, issued, self._valid_ms):
                    return False
                self._recovery_since_ns = self._clock()
                self._recovery = self._phase = 'rearming'
                self._reason = 'input_timeout_rearming'
                return True
            if self._new_press_required:
                if not held:
                    return True
                if (len(held) != 1 or trigger not in PRESS_TRIGGERS or not self._can_start()
                        or not self._recovery_feedback_valid() or not self._view.stopped_link
                        or self._view.motion_phase != 1 or self._view.stop_state != STOP_CONFIRMED
                        or self._view.stop_id != self._known_stop_id
                        or not 0 <= self._clock() - issued < self._valid_ns):
                    return False
            previous = self._held
            self._held = held
            self._input_serial += 1
            self._last_issued = issued
            if len(held) > 1:
                if not self._neutral_required:
                    self._neutral_required = True
                    self._normal_wait = False
                    self._request_stop(issued, fresh=True)
                self._phase, self._reason = 'conflict', 'direction_conflict'
                return
            if not held:
                if self._owner_latched and self._view.reason != 'active':
                    if (self._view.reason == 'awaiting_release' and
                            self._view.stop_state == STOP_CONFIRMED and not self._pending):
                        self._request_stop(issued, fresh=True)
                        self._neutral_required = False
                    else:
                        self._neutral_required = True
                    self._phase, self._reason = 'neutral_required', 'release_all_inputs'
                    return
                if previous or self._neutral_required:
                    self._normal_wait = bool(previous and not self._neutral_required
                                             and not self._owner_latched)
                    self._request_stop(issued, fresh=True)
                self._neutral_required = False
                self._phase = 'waiting_stop' if self._pending else 'idle'
                self._reason = 'waiting_for_fresh_stop' if self._pending else ''
                return
            if self._owner_latched:
                self._neutral_required = True
                self._phase, self._reason = 'neutral_required', 'release_all_inputs'
                return
            if self._neutral_required:
                self._phase, self._reason = 'neutral_required', 'release_all_inputs'
                return
            self._advance()
            return not bool(self._failure)

    def focus_lost(self, issued):
        with self._lock:
            if self._failure or self._ending:
                return
            if self._recovery or self._new_press_required:
                self._fail('recovery_focus_lost', source='input_recovery_focus_lost')
                return
            self._held = frozenset()
            self._neutral_required = True
            self._normal_wait = False
            self._request_stop(issued, fresh=True)
            self._phase, self._reason = 'neutral_required', 'focus_lost'

    def end(self, reason):
        with self._lock:
            if self._ending:
                return
            self._ending = True
            self._recovery = ''
            self._new_press_required = False
            self._normal_wait = False
            self._held = frozenset()
            self._request_stop()
            self._phase, self._reason = 'stopping', reason

    def tick(self):
        with self._lock:
            self._advance()

    def diagnosis(self):
        with self._lock:
            return {
                'failure_source': self._failure_source,
                'failure_monotonic_ns': self._failure_at_ns,
                'input_age_ms': (((self._failure_at_ns or self._clock()) - self._last_issued) / 1_000_000
                                 if self._last_issued else None),
                'input_valid_ms': self._valid_ms,
                'last_input_issued_ns': self._last_issued or None,
                'input_serial': self._input_serial,
                'last_published_input_serial': self._last_published_serial,
                'ros_input_sequence': self._sequence,
                'recovery_stage': self._recovery,
                'recovery_epoch': self._recovery_epoch,
                'new_press_required': self._new_press_required,
                'expiry_ns': self._expiry_ns,
                'expiry_age_ms': self._expiry_age_ms,
                'expiry_source': self._expiry_source,
                'timeout_stop_input_seq': self._timeout_stop_sequence or None,
                'stop_pending': self._pending,
                'stop_confirmed': bool(self._stop_confirmed and not self._failure),
                'stop_started_monotonic_ns': self._exit_stop_started_ns or self._stop_started or None,
                'stop_timeout_ms': self._stop_timeout_ns / 1_000_000,
                'pending_stop_request_id': self._pending_stop_id or None,
                'stop_baseline_request_id': self._stop_baseline or None,
                'expected_identity': self._identity,
            }

    def status(self):
        with self._lock:
            v = self._view
            feedback_valid = bool(v and (v.healthy if v.feedback_valid is None else v.feedback_valid))
            expected_wait = bool(self._local_stop_wait and not self._owner_latched and v
                                 and v.reason in ('active', 'active_motion_locked')
                                 and (self._pending or self._stop_confirmed))
            session_alive = bool(self._identity and v and v.identity == self._identity
                                 and v.active and feedback_valid and not v.fault
                                 and v.motion_phase != PHASE_FAULT and v.stop_state != STOP_UNCONFIRMED
                                 and (not v.blocked or expected_wait)
                                 and not self._failure and not self._ending)
            accepting = bool(session_alive and not self._recovery and
                             (self._owner_healthy() and v.reason == 'active'
                              or expected_wait
                              or self._owner_latched and v.reason == 'awaiting_release'
                              and v.stop_state == STOP_CONFIRMED and not self._pending))
            ready = bool(accepting and self._can_start() and not self._pending
                         and not self._neutral_required and not self._owner_latched)
            accepted = bool(v and self._dirty and self._goal_direction
                            and v.goal_id and v.goal_id != self._goal_baseline
                            and v.goal_direction == self._goal_direction
                            and v.motion_phase in (2, 4))
            return {
                'ready': ready, 'accepting_input': accepting, 'session_alive': session_alive,
                'recovery_stage': self._recovery, 'recovery_epoch': self._recovery_epoch,
                'new_press_required': self._new_press_required,
                'feedback_fresh': feedback_valid,
                'phase': self._phase, 'reason': self._reason,
                'stopped_confirmed': bool(self._stop_confirmed and not self._failure),
                'goal_accepted': accepted,
                'request_id': v.goal_id if accepted else None,
                'action_id': v.action_id if accepted else None,
                'revision': v.revision if accepted else None,
                'target': v.target if accepted else None,
                'progress': v.progress if accepted else None,
                'unit': v.unit if accepted else None,
                'actual_heading_rad': v.actual_heading_rad if v else None,
                'actual_vx_mps': v.actual_vx_mps if v else None,
                'actual_wz_rad_s': v.actual_wz_rad_s if v else None,
                'stop_request_id': v.stop_id if self._stop_confirmed and v else None,
            }

