"""Bounded, credential-free timing evidence for the isolated web simulator.

This helper is used only by the human-operated simulation harness. It never
changes heartbeat deadlines or sends commands to a driver.
"""
from collections import deque
import math
import threading
import time


_EVENTS = frozenset({
    'claim', 'input', 'ping_sent', 'pong_received', 'ping_result',
    'transport_failure', 'session_end', 'state_sent',
})
_STRINGS = {
    'role': frozenset({'controller', 'observer', 'unknown'}),
    'result': frozenset({'sent', 'accepted', 'ignored', 'error', 'cancelled',
                         'action', 'ping_loop', 'unknown'}),
    'session_status': frozenset({'open', 'ended', 'unknown'}),
    'reason': frozenset({
        'lease_timeout', 'input_timeout', 'operator_requested_exit',
        'terminal_requested_exit', 'controller_disconnected',
        'feedback_unavailable', 'identity_changed', 'ownership_conflict',
        'heading_input_latched_stop', 'component_failed', 'terminal_closed',
        'stop_not_confirmed', 'mapping_unhealthy', 'internal_error',
        'invalid_monotonic_time', 'unknown',
    }),
}


class WebLivenessDiagnostics:
    """Keep a bounded in-memory trace without payloads, addresses or tokens."""

    def __init__(self, capacity=4096):
        self._events = deque(maxlen=capacity)
        self._dropped = 0
        self._lock = threading.Lock()

    def record(self, event, **fields):
        if event not in _EVENTS:
            return
        entry = {'event': event, 'monotonic_ms': time.monotonic_ns() // 1_000_000}
        for name, allowed in _STRINGS.items():
            if name in fields:
                value = fields[name]
                entry[name] = value if isinstance(value, str) and value in allowed else 'unknown'
        count = fields.get('input_count')
        if type(count) is int and 0 <= count <= 8:
            entry['input_count'] = count
        rtt = fields.get('ping_rtt_ms')
        if type(rtt) in (int, float) and math.isfinite(rtt) and rtt >= 0:
            entry['ping_rtt_ms'] = round(rtt, 3)
        simulated = fields.get('simulated')
        if type(simulated) is bool:
            entry['simulated'] = simulated
        with self._lock:
            if len(self._events) == self._events.maxlen:
                self._dropped += 1
            self._events.append(entry)

    def snapshot(self):
        with self._lock:
            return {'schema_version': 1, 'dropped_events': self._dropped,
                    'events': list(self._events)}


class PingTracingWebSocket:
    """Observe ping/pong timing while retaining the server's existing policy."""

    def __init__(self, websocket, diagnostics, role):
        self._websocket = websocket
        self._diagnostics = diagnostics
        self._role = role

    async def ping(self, *args, **kwargs):
        start_ns = time.monotonic_ns()
        try:
            waiter = await self._websocket.ping(*args, **kwargs)
        except Exception:
            self._diagnostics.record('ping_sent', role=self._role, result='error')
            raise
        self._diagnostics.record('ping_sent', role=self._role, result='sent')

        def completed(future):
            if future.cancelled():
                self._diagnostics.record('ping_result', role=self._role, result='cancelled')
            elif future.exception() is not None:
                self._diagnostics.record('ping_result', role=self._role, result='error')
            else:
                self._diagnostics.record(
                    'pong_received', role=self._role,
                    ping_rtt_ms=(time.monotonic_ns() - start_ns) / 1_000_000.0)

        waiter.add_done_callback(completed)
        return waiter


def observe_transport_failures(authority, diagnostics):
    """Observe, but do not change, the authority's transport-failure result."""
    original = authority.transport_failed

    def observed(token, reason):
        accepted = original(token, reason)
        diagnostics.record('transport_failure', reason=reason,
                           result='accepted' if accepted else 'ignored')
        return accepted

    authority.transport_failed = observed
