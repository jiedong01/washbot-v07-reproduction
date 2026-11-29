"""Correlate STOP requests and driver receipts before checking feedback.

A driver receipt only establishes that one particular STOP was sent on the
wire. Fresh matching BASE_STATE samples must still prove stopped motion. The
caller serializes this guard with its single ROS command publisher and never
publishes an active command while a confirmation is pending.
"""
from dataclasses import dataclass
import math

from .manual_stop_confirmation import StopConfirmation


@dataclass(frozen=True)
class StopReceipt:
    identity: tuple
    command_sequence: int
    wire_sequence: int
    publisher_gid: bytes


class StopReceiptGuard:
    def __init__(self, *, identity, publisher_gid, baseline_command_sequence,
                 started_at, timeout_s, feedback_timeout_s, required_frames,
                 linear_threshold_mm_s, angular_threshold_mrad_s):
        if (not isinstance(publisher_gid, bytes) or len(publisher_gid) != 24
                or not any(publisher_gid)):
            raise ValueError('invalid STOP publisher GID')
        self._confirmation = StopConfirmation(
            identity=identity, baseline_command_sequence=baseline_command_sequence,
            started_at=started_at, timeout_s=timeout_s,
            feedback_timeout_s=feedback_timeout_s, required_frames=required_frames,
            linear_threshold_mm_s=linear_threshold_mm_s,
            angular_threshold_mrad_s=angular_threshold_mrad_s)
        self._identity = identity
        self._gid = publisher_gid
        self._started = started_at
        self._timeout = timeout_s
        self._last_now = started_at
        self._last_registered = 0
        self._last_bound_request = 0
        self._requests = {}
        self._failure = ''
        self._confirmed = False

    def _time_ok(self, now):
        if (type(now) not in (int, float) or not math.isfinite(now)
                or now < self._last_now):
            self._failure = 'invalid_time'
            return False
        self._last_now = now
        if not self._confirmed and now - self._started >= self._timeout:
            self._failure = 'timeout'
            return False
        return True

    def register(self, command_sequence, now):
        """Register a STOP before publishing; publishing failure still fails closed."""
        if self._failure or self._confirmed or not self._time_ok(now):
            return False
        if (type(command_sequence) is not int or command_sequence <= self._last_registered
                or command_sequence > 0xFFFFFFFFFFFFFFFF or len(self._requests) >= 4096):
            return False
        self._requests[command_sequence] = None
        self._last_registered = command_sequence
        return True

    def accept(self, receipt, now):
        if self._failure or not self._time_ok(now):
            return False
        if (not isinstance(receipt, StopReceipt) or receipt.identity != self._identity
                or receipt.publisher_gid != self._gid
                or type(receipt.command_sequence) is not int
                or receipt.command_sequence not in self._requests
                or type(receipt.wire_sequence) is not int
                or not 0 <= receipt.wire_sequence <= 0xFFFF):
            return False
        previous = self._requests[receipt.command_sequence]
        if previous is not None:
            if previous != receipt.wire_sequence:
                self._failure = 'invalid_stop_receipt'
                return False
            return True
        # Delayed receipts from older sends cannot move the binding backwards.
        if receipt.command_sequence < self._last_bound_request:
            return False
        if not self._confirmation.bind_sent_stop(
                identity=self._identity, wire_sequence=receipt.wire_sequence,
                bound_at=now):
            self._failure = 'invalid_stop_receipt'
            return False
        self._requests[receipt.command_sequence] = receipt.wire_sequence
        self._last_bound_request = receipt.command_sequence
        return True

    def observe(self, now, sample):
        if self._failure:
            return self._failure
        if not self._time_ok(now):
            return self._failure
        result = self._confirmation.observe(now, sample)
        if result == 'confirmed':
            self._confirmed = True
        elif result != 'waiting':
            self._failure = result
        return result
