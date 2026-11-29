"""Coordinate browser authority, manual decisions, and stop completion.

The caller owns the ROS executor, terminal and web-server lifecycle. This layer
only performs bounded in-memory session steps and ordered command publication.
"""
import time

from .manual_control_session import ManualControlSession
from .manual_web_authority import ManualWebAuthority


class ManualWebRuntime:
    def __init__(self, bridge, config, *, feedback_timeout_s, clock=time.monotonic):
        self.bridge, self.config, self._clock = bridge, config, clock
        settings = config.applied
        self.authority = ManualWebAuthority(renewal_ms=settings.renewal_interval_ms,
                                            timeout_ms=settings.disconnect_timeout_ms)
        self.session = ManualControlSession(self.authority, config,
                                            feedback_timeout_s=feedback_timeout_s, clock=clock)
        self._stop_timeout = settings.stop_timeout_s
        self._ending_at = None
        self._outcome = 'running'
        self._finished = False

    def terminal_quit(self):
        return self.authority.terminal_quit()

    def terminal_closed(self):
        return self.authority.abort('terminal_closed')

    def tick(self):
        if self._finished:
            raise RuntimeError('manual web runtime already closed')
        failure = getattr(self.bridge, 'failure', '')
        if failure and self.authority.snapshot().status == 'open':
            reason = failure if failure in ('identity_changed', 'ownership_conflict',
                                             'stop_not_confirmed', 'heading_input_latched_stop') else 'component_failed'
            self.authority.abort(reason)
        self.session.step(self.bridge.feedback(), self.bridge.send_decision)
        snapshot = self.authority.snapshot()
        if snapshot.status == 'open':
            return 'running'
        now = self._clock()
        if self._ending_at is None:
            self._ending_at = now
        if self.session.status()['stopped_confirmed']:
            self._outcome = 'stopped'
        elif now - self._ending_at >= self._stop_timeout:
            self._outcome = 'stop_unconfirmed'
        else:
            self._outcome = 'stopping'
        return self._outcome

    def finish_if_ready(self):
        if self._outcome not in ('stopped', 'stop_unconfirmed'):
            return None
        result = self.session.finish()
        self._finished = True
        return result
