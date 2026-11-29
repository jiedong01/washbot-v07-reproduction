"""Serialize typed manual commands and their STOP evidence.

The caller has already applied browser authority and input rules. The driver
still owns the final movement gate; this relay does not grant motion permission.
"""
from dataclasses import dataclass
import math

from .manual_heading_inputs import HEADING, STOP, ManualDecision
from .manual_stop_receipt import StopReceiptGuard


@dataclass(frozen=True)
class OutgoingManualCommand:
    identity: tuple
    sequence: int
    mode: str
    vx: float
    heading: float
    valid_ms: int


class ManualCommandRelay:
    def __init__(self, *, identity, publisher_gid, valid_ms, stop_timeout_s,
                 feedback_timeout_s, required_frames, linear_threshold_mm_s,
                 angular_threshold_mrad_s):
        if (not isinstance(identity, tuple) or len(identity) != 3
                or any(type(value) is not int or value <= 0 for value in identity)
                or identity[0] > 0xFFFF or identity[1] > 0xFFFF):
            raise ValueError('invalid command identity')
        if (not isinstance(publisher_gid, bytes) or len(publisher_gid) != 24
                or not any(publisher_gid)):
            raise ValueError('invalid command publisher GID')
        if type(valid_ms) is not int or not 50 <= valid_ms <= 300:
            raise ValueError('invalid Protocol 5 command validity')
        self.identity = identity
        self._gid = publisher_gid
        self._valid_ms = valid_ms
        self._guard_options = dict(timeout_s=stop_timeout_s, feedback_timeout_s=feedback_timeout_s,
            required_frames=required_frames, linear_threshold_mm_s=linear_threshold_mm_s,
            angular_threshold_mrad_s=angular_threshold_mrad_s)
        self._sequence = 0
        self._last_now = None
        self._last_epoch = 0
        self._guard = None
        self._guard_epoch = None
        self._failure = ''
        self.stopped_epoch = None

    def _check_time(self, now):
        if (type(now) not in (int, float) or not math.isfinite(now) or now < 0
                or (self._last_now is not None and now < self._last_now)):
            self._failure = 'invalid_time'
            raise ValueError('invalid command clock')
        self._last_now = now

    def publish(self, decision, *, baseline_wire_sequence, now, sink):
        if self._failure:
            raise RuntimeError(self._failure)
        self._check_time(now)
        if (not isinstance(decision, ManualDecision) or not callable(sink)
                or type(decision.stop_epoch) is not int or decision.stop_epoch < self._last_epoch
                or type(baseline_wire_sequence) is not int
                or not 0 <= baseline_wire_sequence <= 0xFFFF):
            self._failure = 'invalid_command'
            raise ValueError('invalid manual command context')
        if decision.mode == STOP:
            if decision.vx != 0. or decision.heading is not None:
                self._failure = 'invalid_command'
                raise ValueError('STOP must not carry motion')
            if self._guard is None or self._guard_epoch != decision.stop_epoch:
                self._guard = StopReceiptGuard(identity=self.identity, publisher_gid=self._gid,
                    baseline_command_sequence=baseline_wire_sequence, started_at=now,
                    **self._guard_options)
                self._guard_epoch = decision.stop_epoch
                self.stopped_epoch = None
            vx, heading = 0., 0.
        elif decision.mode == HEADING:
            if (type(decision.vx) not in (int, float) or not math.isfinite(decision.vx)
                    or abs(decision.vx) > .2 or type(decision.heading) not in (int, float)
                    or not math.isfinite(decision.heading) or abs(decision.heading) > math.pi):
                self._failure = 'invalid_command'
                raise ValueError('invalid heading command')
            self._guard = None
            self._guard_epoch = None
            self.stopped_epoch = None
            vx, heading = float(decision.vx), float(decision.heading)
        else:
            self._failure = 'invalid_command'
            raise ValueError('unknown manual command mode')
        self._last_epoch = decision.stop_epoch
        self._sequence += 1
        if self._sequence > 0xFFFFFFFFFFFFFFFF:
            self._failure = 'sequence_exhausted'
            raise RuntimeError(self._failure)
        if decision.mode == STOP and self.stopped_epoch is None:
            if not self._guard.register(self._sequence, now):
                self._failure = 'stop_request_unavailable'
                raise RuntimeError(self._failure)
        outgoing = OutgoingManualCommand(self.identity, self._sequence, decision.mode,
                                         vx, heading, self._valid_ms)
        try:
            sink(outgoing)
        except Exception:
            self._failure = 'command_publish_failed'
            raise
        return outgoing

    @property
    def next_stop_epoch(self):
        return self._last_epoch + 1

    def publish_emergency_stop(self, *, now, sink):
        """Attempt STOP after a latched failure without reporting confirmation."""
        if not callable(sink):
            raise ValueError('manual command sink is required')
        self._check_time(now)
        if self._sequence >= 0xFFFFFFFFFFFFFFFF:
            raise RuntimeError('sequence_exhausted')
        self._sequence += 1
        self.stopped_epoch = None
        outgoing = OutgoingManualCommand(self.identity, self._sequence, STOP,
                                         0., 0., self._valid_ms)
        sink(outgoing)
        return outgoing

    def accept(self, receipt, now):
        if self._failure or self._guard is None or self.stopped_epoch is not None:
            return False
        self._check_time(now)
        return self._guard.accept(receipt, now)

    def observe(self, now, sample):
        if self._failure:
            return self._failure
        self._check_time(now)
        if self._guard is None:
            return 'waiting'
        result = self._guard.observe(now, sample)
        if result == 'confirmed':
            self.stopped_epoch = self._guard_epoch
        elif result != 'waiting':
            self._failure = result
            self.stopped_epoch = None
        return result
