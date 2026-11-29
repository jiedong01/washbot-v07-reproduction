"""Confirm a requested STOP from fresh feedback in the same control context.

The caller supplies only driver-accepted BASE_STATE observations and the
identity from its current link. After binding the STOP, the caller must prevent
active commands until this confirmation attempt ends, so later echoes cannot
represent a new active command. A STOP send or an old zero-velocity sample is
not proof of stopping. This class does not claim physical stopping accuracy.
"""
from dataclasses import dataclass
import math


def _sequence(value):
    return type(value) is int and 0 <= value <= 0xFFFF


def _newer(candidate, baseline):
    delta = (candidate - baseline) & 0xFFFF
    return 0 < delta < 0x8000


def _time(value):
    return type(value) in (int, float) and math.isfinite(value) and value >= 0


def _identity(value):
    return (isinstance(value, tuple) and len(value) == 3
            and all(type(part) is int and part > 0 for part in value)
            and value[0] <= 0xFFFF and value[1] <= 0xFFFF)


@dataclass(frozen=True)
class BaseStopSample:
    identity: tuple
    frame_sequence: int
    command_sequence_echo: int
    control_mode: int
    actual_linear_mm_s: int
    actual_angular_mrad_s: int
    received_at: float


class StopConfirmation:
    def __init__(self, *, identity, baseline_command_sequence, started_at,
                 timeout_s, feedback_timeout_s, required_frames,
                 linear_threshold_mm_s, angular_threshold_mrad_s):
        if (not _identity(identity) or not _sequence(baseline_command_sequence)
                or not _time(started_at) or not _time(timeout_s) or timeout_s <= 0
                or not _time(feedback_timeout_s) or feedback_timeout_s <= 0
                or type(required_frames) is not int or required_frames <= 0
                or type(linear_threshold_mm_s) is not int or linear_threshold_mm_s < 0
                or type(angular_threshold_mrad_s) is not int or angular_threshold_mrad_s < 0):
            raise ValueError('invalid STOP confirmation contract')
        self.identity = identity
        self._baseline_echo = baseline_command_sequence
        # Several independently correlated STOP sends may be needed before a
        # periodic BASE_STATE happens to echo one. The original deadline remains
        # unchanged; retaining their bounded set does not authorize new motion.
        self._stop_receipts = {}
        self._latest_stop_wire_sequence = None
        self._stop_bound_at = None
        self._stop_echo_seen = False
        self._started = started_at
        self._timeout = timeout_s
        self._feedback_timeout = feedback_timeout_s
        self._required = required_frames
        self._linear_threshold = linear_threshold_mm_s
        self._angular_threshold = angular_threshold_mrad_s
        self._last_now = started_at
        self._last_sample_at = None
        self._last_frame = None
        self._last_echo = None
        self._count = 0
        self._confirmed_once = False
        self._failure = ''

    def bind_sent_stop(self, *, identity, wire_sequence, bound_at):
        """Bind a driver receipt for this STOP after its wire send succeeded.

        The caller must correlate the receipt to the current request and
        producer; a generic last-transmitted sequence is not a receipt.
        """
        if self._failure:
            return False
        if (identity != self.identity or not _sequence(wire_sequence)
                or not _time(bound_at) or bound_at < self._last_now
                or not _newer(wire_sequence, self._baseline_echo)):
            self._failed('invalid_stop_receipt')
            return False
        if bound_at - self._started >= self._timeout and not self._confirmed_once:
            self._failed('timeout')
            return False
        latest = self._latest_stop_wire_sequence
        if latest is not None and wire_sequence != latest and not _newer(wire_sequence, latest):
            self._failed('invalid_stop_receipt')
            return False
        if wire_sequence not in self._stop_receipts:
            if len(self._stop_receipts) >= 4096:
                self._failed('too_many_stop_receipts')
                return False
            self._stop_receipts[wire_sequence] = bound_at
            self._latest_stop_wire_sequence = wire_sequence
            if self._stop_bound_at is None:
                self._stop_bound_at = bound_at
        self._last_now = bound_at
        return True

    def _failed(self, reason):
        self._count = 0
        self._failure = reason
        return reason

    def observe(self, now, sample):
        if self._failure:
            return self._failure
        if not _time(now) or now < self._last_now:
            return self._failed('invalid_time')
        self._last_now = now
        if not self._confirmed_once and now - self._started >= self._timeout:
            return self._failed('timeout')
        if (self._last_sample_at is not None
                and now - self._last_sample_at >= self._feedback_timeout):
            if self._confirmed_once:
                return self._failed('feedback_stale')
            self._count = 0
        if sample is None:
            return 'confirmed' if self._count >= self._required else 'waiting'
        if (not isinstance(sample, BaseStopSample) or not _identity(sample.identity)
                or not _sequence(sample.frame_sequence)
                or not _sequence(sample.command_sequence_echo)
                or type(sample.control_mode) is not int
                or type(sample.actual_linear_mm_s) is not int
                or type(sample.actual_angular_mrad_s) is not int
                or not _time(sample.received_at) or sample.received_at > now):
            return self._failed('invalid_sample')
        if sample.identity != self.identity:
            return self._failed('identity_changed')
        if (sample.received_at < self._started
                or (self._stop_bound_at is not None and sample.received_at < self._stop_bound_at)
                or now - sample.received_at >= self._feedback_timeout):
            self._count = 0
            return 'waiting'
        if self._last_sample_at is not None and sample.received_at < self._last_sample_at:
            # A newer wire sequence with an older receive time is not a new
            # chronological observation of stopping.
            return 'confirmed' if self._count >= self._required else 'waiting'
        if self._last_frame is not None and not _newer(sample.frame_sequence, self._last_frame):
            # Neither a duplicate nor an old packet may count or refresh age.
            return 'confirmed' if self._count >= self._required else 'waiting'
        if (self._last_frame is not None
                and ((sample.frame_sequence - self._last_frame) & 0xFFFF) != 1):
            self._count = 0
        self._last_frame = sample.frame_sequence
        self._last_sample_at = sample.received_at
        echo = sample.command_sequence_echo
        if not self._stop_receipts:
            self._count = 0
            return 'waiting'
        if not self._stop_echo_seen:
            # An arbitrary later echo alone is not evidence. Match one of the
            # correlated sends, and only count samples after its receipt.
            bound_at = self._stop_receipts.get(echo)
            if bound_at is None or sample.received_at < bound_at:
                self._count = 0
                return 'waiting'
            self._stop_echo_seen = True
        elif (self._last_echo is not None and echo != self._last_echo
              and not _newer(echo, self._last_echo)):
            self._count = 0
            return 'waiting'
        self._last_echo = echo
        stopped = (sample.control_mode == 0
                   and abs(sample.actual_linear_mm_s) <= self._linear_threshold
                   and abs(sample.actual_angular_mrad_s) <= self._angular_threshold)
        if self._confirmed_once and not stopped:
            return self._failed('motion_after_confirmation')
        self._count = self._count + 1 if stopped else 0
        if self._count >= self._required:
            self._confirmed_once = True
            return 'confirmed'
        return 'waiting'
