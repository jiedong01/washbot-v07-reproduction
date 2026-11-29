"""Single-owner browser authority, independent of HTTP and robot transport."""
from dataclasses import dataclass, field
import hmac
import math
import secrets
import threading
import time


@dataclass(frozen=True)
class PageGrant:
    role: str
    token: str = field(repr=False)


@dataclass(frozen=True)
class AuthoritySnapshot:
    status: str
    reason: str
    keyboard: frozenset
    mouse: frozenset
    focus_epoch: int
    release_epoch: int
    conflict_epoch: int
    conflict_started_release_epoch: int
    conflict_open: bool
    recovery_epoch: int = 0
    trigger: str = ''


class ManualWebAuthority:
    """Authorizes pages and expires the owner; it does not prove robot stopping."""

    def __init__(self, *, renewal_ms, timeout_ms, enforce_held_timeout=True):
        if (type(renewal_ms) is not int or type(timeout_ms) is not int
                or renewal_ms <= 0 or timeout_ms <= renewal_ms
                or timeout_ms > 60_000):
            raise ValueError('invalid control renewal timing')
        self.renewal_ms = renewal_ms
        self.timeout_ms = timeout_ms
        self._enforce_held_timeout = enforce_held_timeout
        self._recovery_epoch = 0
        self._trigger = ''
        self._timeout_ns = timeout_ms * 1_000_000
        self._lock = threading.RLock()
        self._access_token = secrets.token_urlsafe(32)
        self._pages = {}
        self._owner = None
        self._status = 'open'
        self._reason = ''
        self._last_time_ns = None
        self._last_renewal_ns = None
        self._last_input_ns = None
        self._last_input_rejection = None
        self._last_pong_ns = None
        self._last_renewal_source = ''
        self._lease_timeout_origin = ''
        self._lease_timeout_at_ns = None
        self._last_sequence = 0
        self._keyboard = frozenset()
        self._mouse = frozenset()
        self._focus_epoch = 0
        self._release_epoch = 0
        self._conflict_epoch = 0
        self._conflict_started_release_epoch = 0
        self._conflict_open = False
        self._neutral_required = False
        self._listener = None

    def set_listener(self, listener):
        if not callable(listener):
            raise ValueError('listener must be callable')
        with self._lock:
            if self._listener is not None:
                raise RuntimeError('authority listener already set')
            self._listener = listener

    def _notify(self, kind):
        # Called under the authority lock so no accepted release is swallowed
        # by a subsequent press. The listener only performs bounded publication.
        if self._listener is not None:
            return self._listener(kind, self.snapshot(), self._last_time_ns or 0)

    @property
    def access_token(self):
        return self._access_token

    def _end(self, reason):
        self._status = 'ended'
        self._reason = reason
        self._keyboard = frozenset()
        self._mouse = frozenset()
        # Existing pages may read the final reason but cannot issue actions or
        # claim ownership again after the session has ended.
        self._owner = None
        self._notify('end')

    def _tick(self, now):
        if self._status != 'open':
            return False
        # A server may provide a clock callable so concurrent requests read
        # monotonic time after acquiring this lock, rather than before queuing.
        if callable(now):
            now = now()
        if (not isinstance(now, (int, float)) or isinstance(now, bool)
                or not math.isfinite(now) or now < 0):
            self._end('invalid_monotonic_time')
            return False
        now_ns = round(now * 1_000_000_000)
        if self._last_time_ns is not None and now_ns < self._last_time_ns:
            self._end('invalid_monotonic_time')
            return False
        self._last_time_ns = now_ns
        if (self._owner is not None
                and now_ns - self._last_renewal_ns >= self._timeout_ns):
            self._lease_timeout_origin = 'authority_renewal'
            self._lease_timeout_at_ns = now_ns
            self._end('lease_timeout')
            return False
        if (self._enforce_held_timeout and (self._keyboard or self._mouse) and self._last_input_ns is not None
                and now_ns - self._last_input_ns >= self._timeout_ns):
            self._end('input_timeout')
            return False
        return True

    def connect(self, access_token, now):
        with self._lock:
            if (not isinstance(access_token, str) or not access_token.isascii()
                    or len(access_token) > 128
                    or not hmac.compare_digest(access_token, self._access_token)
                    or not self._tick(now)):
                return None
            if len(self._pages) >= 64:
                return None
            token = secrets.token_urlsafe(32)
            role = 'controller' if self._owner is None else 'observer'
            self._pages[token] = role
            if role == 'controller':
                self._owner = token
                self._last_renewal_ns = self._last_time_ns
                self._last_renewal_source = 'claim'
            return PageGrant(role, token)

    def _controller_request(self, token, now):
        return (self._tick(now) and isinstance(token, str)
                and token == self._owner and token in self._pages)

    def submit(self, token, sequence, keyboard, mouse, now, *, recovery_epoch=0, trigger=''):
        with self._lock:
            self._last_input_rejection = None
            if not self._controller_request(token, now):
                self._last_input_rejection = 'controller_unavailable'
                return False
            if type(sequence) is not int or sequence <= self._last_sequence:
                self._last_input_rejection = 'old_or_invalid_sequence'
                return False
            if (not isinstance(keyboard, frozenset) or not isinstance(mouse, frozenset)
                    or not (keyboard | mouse) <= frozenset('wasd')):
                self._last_input_rejection = 'invalid_keys'
                return False
            self._last_sequence = sequence
            self._last_renewal_ns = self._last_time_ns
            self._last_renewal_source = 'input'
            if self._neutral_required:
                if keyboard or mouse:
                    self._last_input_rejection = 'authority_waiting_for_neutral'
                    return False
                self._neutral_required = False
            before = (self._keyboard, self._mouse, self._release_epoch, self._conflict_epoch,
                      self._conflict_started_release_epoch, self._conflict_open)
            previous = self._keyboard | self._mouse
            current = keyboard | mouse
            if not current and previous:
                self._release_epoch += 1
                self._conflict_open = False
            elif len(current) > 1 and not self._conflict_open:
                self._conflict_epoch += 1
                self._conflict_started_release_epoch = self._release_epoch
                self._conflict_open = True
            self._keyboard = keyboard
            self._mouse = mouse
            self._recovery_epoch, self._trigger = recovery_epoch, trigger
            if self._notify('input') is False:
                (self._keyboard, self._mouse, self._release_epoch, self._conflict_epoch,
                 self._conflict_started_release_epoch, self._conflict_open) = before
                self._last_input_rejection = 'controller_admission'
                return False
            self._last_input_ns = self._last_time_ns
            return True

    def renew_liveness(self, token, now):
        """Called only after a matching transport ping has received a pong."""
        with self._lock:
            if not self._controller_request(token, now):
                return False
            self._last_renewal_ns = self._last_time_ns
            self._last_pong_ns = self._last_time_ns
            self._last_renewal_source = 'pong'
            return True

    def focus_lost(self, token, sequence, now):
        with self._lock:
            if not self._controller_request(token, now):
                return False
            if type(sequence) is not int or sequence <= self._last_sequence:
                return False
            self._last_sequence = sequence
            self._last_renewal_ns = self._last_time_ns
            self._last_renewal_source = 'focus'
            if self._keyboard or self._mouse:
                self._release_epoch += 1
            self._keyboard = frozenset()
            self._mouse = frozenset()
            self._conflict_open = False
            self._focus_epoch += 1
            self._neutral_required = True
            self._notify('focus')
            return True

    def stop(self, token, now):
        with self._lock:
            if not self._controller_request(token, now):
                return False
            self._end('operator_requested_exit')
            return True

    def abort(self, reason):
        allowed = {
            'feedback_unavailable', 'identity_changed', 'ownership_conflict',
            'heading_input_latched_stop',
            'component_failed', 'terminal_closed', 'stop_not_confirmed', 'input_timeout',
            'mapping_unhealthy', 'internal_error', 'sequence_exhausted', 'recovery_focus_lost',
        }
        if reason not in allowed:
            raise ValueError('invalid termination reason')
        with self._lock:
            if self._status != 'open':
                return False
            self._end(reason)
            return True

    def terminal_quit(self):
        with self._lock:
            if self._status != 'open':
                return False
            self._end('terminal_requested_exit')
            return True

    def transport_failed(self, token, reason):
        if reason not in {'lease_timeout', 'controller_disconnected'}:
            raise ValueError('invalid transport failure')
        with self._lock:
            if self._status != 'open' or not isinstance(token, str) or token not in self._pages:
                return False
            if token == self._owner:
                if reason == 'lease_timeout':
                    self._lease_timeout_origin = 'websocket_ping'
                    self._lease_timeout_at_ns = time.monotonic_ns()
                self._end(reason)
            else:
                del self._pages[token]
            return True

    def disconnect(self, token, now):
        with self._lock:
            if not self._tick(now) or not isinstance(token, str) or token not in self._pages:
                return False
            if token == self._owner:
                self._end('controller_disconnected')
            else:
                del self._pages[token]
            return True

    def observe(self, token, now):
        with self._lock:
            if self._status == 'open':
                self._tick(now)
            if not isinstance(token, str) or token not in self._pages:
                return None
            return self._pages[token], self.snapshot()

    def with_snapshot(self, now, callback):
        """Serialize a bounded command publication with page authority changes.

        The callback must not wait for ROS feedback or perform network/disk IO
        other than its bounded publication. Keeping this order ensures an
        observed STOP cannot be followed by an older in-flight input decision.
        """
        with self._lock:
            current = now() if callable(now) else now
            self._tick(current)
            return callback(self.snapshot(), current)

    def poll(self, now):
        with self._lock:
            self._tick(now)
            return self.snapshot()

    def liveness_diagnostics(self):
        """Return timing metadata only; page tokens and key payloads are excluded."""
        with self._lock:
            return {
                'status': self._status, 'reason': self._reason,
                'timeout_ms': self.timeout_ms,
                'timeout_origin': self._lease_timeout_origin,
                'timeout_at_ns': self._lease_timeout_at_ns,
                'last_renewal_ns': self._last_renewal_ns,
                'last_renewal_source': self._last_renewal_source,
                'last_input_ns': self._last_input_ns,
                'last_input_rejection': self._last_input_rejection,
                'last_pong_ns': self._last_pong_ns,
            }

    def snapshot(self):
        with self._lock:
            return AuthoritySnapshot(
                self._status, self._reason, self._keyboard, self._mouse,
                self._focus_epoch, self._release_epoch, self._conflict_epoch,
                self._conflict_started_release_epoch, self._conflict_open, self._recovery_epoch, self._trigger,
            )
