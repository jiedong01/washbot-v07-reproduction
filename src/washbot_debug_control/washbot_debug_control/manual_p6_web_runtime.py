"""Page authority and ordered P6 control, including asynchronous release."""
import os
import time

from .manual_p6_diagnostics import diagnostic_event
from .manual_web_authority import ManualWebAuthority


_PASSTHROUGH = frozenset(('identity_changed', 'feedback_unavailable', 'stop_not_confirmed',
                          'ownership_conflict', 'input_timeout', 'sequence_exhausted', 'recovery_focus_lost'))


def _map_failure(reason):
    return reason if reason in _PASSTHROUGH else 'component_failed'


class ManualP6WebRuntime:
    def __init__(self, bridge, config, machine, *, clock=time.monotonic, diagnostics=None):
        self.bridge, self.config, self.session, self._clock = bridge, config, machine, clock
        settings = config.applied
        self.authority = ManualWebAuthority(renewal_ms=settings.renewal_interval_ms,
                                            timeout_ms=settings.disconnect_timeout_ms, enforce_held_timeout=False)
        self.authority.set_listener(self._input_event)
        self._stop_timeout = settings.stop_timeout_s
        self._ending_at = self._release_at = None
        self._outcome = 'running'
        self._release_result = ''
        self._finished = False
        self._diagnostics = diagnostics
        self._last_failure = None
        self._authority_failure = None
        self._feedback_checks = ()
        self._reported_outcome = False
        self._recovery_log_key = None

    def web_status(self):
        status = self.session.status()
        if status['phase'] == 'failed':
            status['_p6_failure_code'] = _map_failure(status['reason'])
        return status

    def _record(self, event, component, stage, code, reason, *, feedback=None, stop=None):
        if self._diagnostics is None:
            return
        controller = self.session.diagnosis()
        identity = controller['expected_identity']
        owner_pending = bool(feedback and feedback.get('motion_identity_matches') and feedback.get('owner_stop_pending'))
        detail = {'controller': controller, 'feedback': feedback, 'stop': stop}
        if code == 'input_timeout' or event == 'input_recovery':
            recent = getattr(self.bridge, 'recent_motion_publishes', None)
            if recent is not None:
                detail['ros_motion_publishes'] = recent()
        self._diagnostics(diagnostic_event(
            event, component, stage, code, reason, pid=os.getpid(),
            failure_detail=detail,
            boot_id=identity[1] if identity else None, p6_session_id=identity[2] if identity else None,
            request_id=((stop or {}).get('request_id') or controller['pending_stop_request_id']
                        or (feedback['owner_stop_request_id'] if owner_pending else None)),
            feedback_age_ms=(feedback or {}).get('feedback_age_ms'),
            input_age_ms=controller['input_age_ms'], link_healthy=(feedback or {}).get('link_healthy'),
            stop_pending=controller['stop_pending'] or owner_pending, stop_confirmed=controller['stop_confirmed']))

    def _observe_diagnostics(self, snapshot, status, bridge_failure):
        if self._diagnostics is None:
            return
        controller = self.session.diagnosis()
        feedback = self.bridge.feedback_evidence(controller['expected_identity'])
        checks = tuple(feedback.get('failed_checks', ()))
        if checks != self._feedback_checks and (snapshot.status == 'open' or self._feedback_checks):
            self._record('feedback_failure' if checks else 'feedback_recovered', 'p6_ros_bridge', 'running',
                         'feedback_unavailable' if checks else None,
                         checks[0] if checks else self._feedback_checks[0], feedback=feedback)
            self._feedback_checks = checks
        recovery = (status['recovery_stage'], status['recovery_epoch'], status['new_press_required'])
        if recovery != self._recovery_log_key:
            self._recovery_log_key = recovery
            if recovery[0] or recovery[2]:
                self._record('input_recovery', 'manual_p6_control', status['phase'], None,
                             status['reason'] or 'fresh_press_accepted', feedback=feedback)
        reason = bridge_failure or (status['reason'] if status['phase'] == 'failed' else None)
        authority_reason = snapshot.reason
        if (authority_reason in ('lease_timeout', 'input_timeout', 'controller_disconnected',
                                 'invalid_monotonic_time', 'terminal_closed')
                and authority_reason != reason and authority_reason != self._authority_failure):
            self._authority_failure = authority_reason
            self._record('failure', 'manual_web_authority', 'running', authority_reason,
                         authority_reason, feedback=feedback)
        if reason and reason != self._last_failure:
            self._last_failure = reason
            code = _map_failure(reason)
            if bridge_failure and reason != 'ownership_conflict':
                code = 'component_failed'
            self._record('failure', 'p6_ros_bridge' if bridge_failure else 'manual_p6_control',
                         'stopping' if reason == 'stop_not_confirmed' else 'running',
                         code, reason, feedback=feedback)

    def record_outcome(self, outcome, reason):
        if self._diagnostics is None or self._reported_outcome:
            return
        self._reported_outcome = True
        controller = self.session.diagnosis()
        ending_ns = round((self._ending_at if self._ending_at is not None else self._clock()) * 1_000_000_000)
        feedback = self.bridge.feedback_evidence(controller['expected_identity'])
        stop = self.bridge.stop_evidence(controller, ending_ns)
        stop.update(outcome=outcome, release_result=self._release_result or 'UNKNOWN')
        if outcome == 'stop_unconfirmed' and controller['stop_confirmed']:
            stop['unconfirmed_reason'] = 'owner_release_not_confirmed'
        self._record('stop_result', 'manual_p6_control', 'stopping',
                     'stop_unconfirmed' if outcome != 'stopped' else None, reason,
                     feedback=feedback, stop=stop)

    def _input_event(self, kind, snapshot, issued_ns):
        if kind == 'input':
            status = self.session.status()
            if status['recovery_stage'] or status['new_press_required']:
                if self.bridge.check():
                    return False
                self.session.observe(self.bridge.view())
            held = snapshot.keyboard | snapshot.mouse
            accepted = self.session.input(held, issued_ns,
                                          recovery_epoch=snapshot.recovery_epoch, trigger=snapshot.trigger)
            if accepted and held and status['new_press_required']:
                self._record('input_recovery', 'manual_p6_control', 'active', None, 'fresh_press_accepted')
            return accepted
        elif kind == 'focus':
            self.session.focus_lost(issued_ns)
        elif kind == 'end':
            self.session.end(snapshot.reason)

    def terminal_quit(self):
        return self.authority.terminal_quit()

    def terminal_closed(self):
        return self.authority.abort('terminal_closed')

    def tick(self):
        if self._finished:
            raise RuntimeError('manual web runtime already closed')
        snapshot = self.authority.poll(self._clock)
        if self._release_at is None:
            failure = self.bridge.check()
            if failure and snapshot.status == 'open':
                self.authority.abort(failure if failure == 'ownership_conflict' else 'component_failed')
            self.session.observe(self.bridge.view())
            self.session.tick()
            status = self.session.status()
            if snapshot.status == 'open' and status['phase'] == 'failed':
                reason = status['reason']
                self.authority.abort(_map_failure(reason))
            self._observe_diagnostics(snapshot, status, failure)
        snapshot = self.authority.snapshot()
        if snapshot.status == 'open':
            return 'running'
        now = self._clock()
        if self._ending_at is None:
            self._ending_at = now
        status = self.session.status()
        if self._release_at is None:
            if status['stopped_confirmed'] or now - self._ending_at >= self._stop_timeout:
                self.bridge.begin_release()
                self._release_at = now
            else:
                return 'stopping'
        self._release_result = self.bridge.release_step()
        if self._release_result in ('released', 'not_acquired', 'unknown'):
            self._outcome = ('stopped' if status['stopped_confirmed']
                             and self._release_result == 'released' else 'stop_unconfirmed')
        elif now - self._release_at >= self._stop_timeout:
            self._release_result = 'unknown'
            self._outcome = 'stop_unconfirmed'
        else:
            self._outcome = 'stopping'
        if self._outcome in ('stopped', 'stop_unconfirmed'):
            self.record_outcome(self._outcome, snapshot.reason)
        return self._outcome

    def finish_if_ready(self):
        if self._outcome not in ('stopped', 'stop_unconfirmed'):
            return None
        if self._finished:
            raise RuntimeError('manual web runtime already closed')
        snapshot = self.authority.snapshot()
        normal = snapshot.reason in ('operator_requested_exit', 'terminal_requested_exit')
        self.config.close(normal_exit=normal, stop_confirmed=self._outcome == 'stopped')
        self._finished = True
        return 'unchanged' if normal and self._outcome == 'stopped' else 'discarded'

    @property
    def release_result(self):
        return self._release_result

