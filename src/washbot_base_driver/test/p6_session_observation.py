"""Test-only monotonic observation window for the existing RC1 simulator."""
import os
import struct
import subprocess
import threading
import time

from tools.washbot_sim.p6_rc1 import protocol6_rc1_sim_transport as transport

_RECORD = struct.Struct('=QQQ')
_CLOCK_TOLERANCE_NS = 1_000_000
# Test-only limit: well above observed microsecond samples, yet at most one
# quarter of the 200 ms lease used in these peer tests.
_MAX_SAMPLE_SPAN_NS = 50_000_000
# Test-model validity limit, not an MCU safety or protocol parameter: one
# simulator step (20 ms) and one tenth of the test's 200 ms lease.
_MAX_MODEL_LAG_NS = 20_000_000
# _advance_to currently steps by at most 20 ms; advance past the marker so
# an expiry just before it cannot hide in the next simulated step.
_CATCHUP_MS = 25


def decode_marker(raw, launched_ns, received_ns):
    if len(raw) != _RECORD.size:
        raise ValueError('missing, partial or duplicate observation marker')
    before, steady, after = _RECORD.unpack(raw)
    if not launched_ns <= before <= after <= received_ns:
        raise ValueError('observation marker is outside the host lifetime or out of order')
    if after - before > _MAX_SAMPLE_SPAN_NS:
        raise ValueError('host clock sampling span exceeds the test limit')
    if not before - _CLOCK_TOLERANCE_NS <= steady <= after + _CLOCK_TOLERANCE_NS:
        raise ValueError('steady_clock and CLOCK_MONOTONIC do not agree')
    return before, steady, after


def decode_origin(before, sample, after):
    if before > after or after - before > _MAX_SAMPLE_SPAN_NS:
        raise ValueError('simulator origin sampling span exceeds the test limit or is out of order')
    origin = round(sample * 1_000_000_000)
    if not before - _CLOCK_TOLERANCE_NS <= origin <= after + _CLOCK_TOLERANCE_NS:
        raise ValueError('Python monotonic and CLOCK_MONOTONIC do not agree')
    uncertainty = max(abs(origin - before), abs(after - origin)) + 1000
    return origin, uncertainty


class ObservationWindow:
    """Capture the simulator's real start and wait for historical catch-up."""
    def __init__(self, peer):
        self.initial_ms = peer.now_ms
        self.origin_ns = None
        self.origin_uncertainty_ns = None
        self.origin_sampling_width_ns = None
        self.started = threading.Event()
        self.condition = threading.Condition()
        self.progress_ms = peer.now_ms
        self.marker = None
        self.read_fd = None
        self.clock_error = None
        self.last_receive_bounds = None
        self.last_advance_bounds = None
        self.max_model_lag_ns = 0
        self.max_processing_duration_ns = 0
        self.previous_transport_time = transport.time
        owner = self

        class SimulatorClock:
            def monotonic(self):
                if owner.origin_ns is not None:
                    return time.monotonic()
                before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
                sample = time.monotonic()
                after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
                origin, uncertainty = decode_origin(before, sample, after)
                owner.origin_ns = origin
                owner.origin_uncertainty_ns = uncertainty
                owner.origin_sampling_width_ns = after - before
                owner.started.set()
                return sample

        # Only the transport module's reference is replaced; its existing run()
        # and peer implementation are unchanged.
        transport.time = SimulatorClock()
        original_advance = peer.advance
        original_receive = getattr(peer, 'receive', None)

        def expiry_before_call():
            action = getattr(peer, 'action', None)
            if (getattr(peer, 'active', False) and getattr(peer, 'motion_authorized', False)
                    and action is not None and action.phase == 'running'
                    and peer.motion_valid_ms > 0):
                return peer.motion_ms + peer.motion_valid_ms
            return None

        def checked_call(kind, now, callback):
            expiry = expiry_before_call()
            before = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            result = callback()
            after = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
            try:
                self.validate_processing(kind, now, before, after, expiry)
            except RuntimeError as exc:
                with self.condition:
                    self.clock_error = str(exc)
                    self.condition.notify_all()
                raise
            return result, (before, after)

        if original_receive is not None:
            def receive_with_clock(raw, source, now):
                result, self.last_receive_bounds = checked_call(
                    'receive', now, lambda: original_receive(raw, source, now))
                return result
            peer.receive = receive_with_clock

        def advance_with_progress(now):
            packets, self.last_advance_bounds = checked_call(
                'advance', now, lambda: original_advance(now))
            with self.condition:
                self.progress_ms = max(self.progress_ms, now)
                self.condition.notify_all()
            return packets

        peer.advance = advance_with_progress

    def spawn(self, command):
        if not self.started.wait(timeout=2):
            raise RuntimeError('simulated server did not start')
        read_fd, write_fd = os.pipe()
        os.set_blocking(read_fd, False)
        env = os.environ.copy()
        env['P6_TEST_OBSERVATION_FD'] = str(write_fd)
        self.launch_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        try:
            child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                                     text=True, env=env, pass_fds=(write_fd,))
        except BaseException:
            os.close(read_fd)
            os.close(write_fd)
            raise
        os.close(write_fd)
        self.read_fd = read_fd
        return child

    def finish(self):
        if self.read_fd is None:
            raise RuntimeError('no observation pipe')
        try:
            try:
                raw = os.read(self.read_fd, _RECORD.size + 1)
                extra = os.read(self.read_fd, 1) if len(raw) == _RECORD.size else b''
            except BlockingIOError as exc:
                raise RuntimeError('observation pipe did not close') from exc
            received_ns = time.clock_gettime_ns(time.CLOCK_MONOTONIC)
        finally:
            os.close(self.read_fd)
            self.read_fd = None
        if extra:
            raise ValueError('duplicate observation marker')
        self.marker = decode_marker(raw, self.launch_ns, received_ns)
        target_ns = self.marker[2] + self.origin_uncertainty_ns + _CLOCK_TOLERANCE_NS
        target_ms = self.initial_ms + max(0, (target_ns - self.origin_ns + 999_999) // 1_000_000)
        target_ms += _CATCHUP_MS
        deadline = time.monotonic() + 2.0
        with self.condition:
            while self.progress_ms < target_ms:
                if self.clock_error is not None:
                    raise RuntimeError(self.clock_error)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError('simulated peer did not catch up to the observation end')
                self.condition.wait(timeout=remaining)
            if self.clock_error is not None:
                raise RuntimeError(self.clock_error)
        print('PEER_WINDOW timebase=CLOCK_MONOTONIC unit=ns model_unit=ms origin_ns={} '
              'end_clock_before_ns={} end_steady_ns={} end_clock_after_ns={} '
              'origin_uncertainty_ns={} origin_sampling_width_ns={} host_sampling_width_ns={} '
              'sampling_cap_ns={} receive_lag_cap_ns={} max_possible_model_lag_ns={} '
              'max_processing_duration_ns={} covered_model_ms={}'.format(
                  self.origin_ns, *self.marker, self.origin_uncertainty_ns,
                  self.origin_sampling_width_ns, self.marker[2] - self.marker[0],
                  _MAX_SAMPLE_SPAN_NS, _MAX_MODEL_LAG_NS, self.max_model_lag_ns,
                  self.max_processing_duration_ns, self.progress_ms))

    def _model_interval(self, model_ms):
        if self.origin_ns is None:
            raise RuntimeError('simulator clock origin was not captured')
        if not isinstance(model_ms, int) or model_ms < self.initial_ms:
            raise ValueError('invalid simulated event timestamp')
        lower = self.origin_ns - self.origin_uncertainty_ns + (model_ms - self.initial_ms) * 1_000_000
        upper = self.origin_ns + self.origin_uncertainty_ns + (model_ms - self.initial_ms + 1) * 1_000_000
        return lower, upper  # upper is exclusive

    def validate_processing(self, kind, model_ms, before_ns, after_ns, expiry_ms):
        lower, upper = self._model_interval(model_ms)
        if before_ns > after_ns or before_ns < lower:
            raise RuntimeError('PEER_MODEL_TIME_INVALID: {} processing clock is inconsistent'.format(kind))
        # The sample may have occurred anywhere in [lower, upper).  The
        # validity limit must hold for the entire interval, not just its end.
        min_lag = max(0, after_ns - upper)
        max_lag = max(0, after_ns - lower)
        self.max_model_lag_ns = max(self.max_model_lag_ns, max_lag)
        self.max_processing_duration_ns = max(self.max_processing_duration_ns, after_ns - before_ns)
        # Only receive can refresh a lease with an older timestamp. Advance
        # may perform slow historical catch-up; it cannot renew authorization.
        if kind == 'receive' and max_lag > _MAX_MODEL_LAG_NS:
            raise RuntimeError('PEER_MODEL_TIME_INVALID: {} stale model sample '
                               'possible_lag_ns=[{},{}] limit_ns={}'.format(
                                   kind, min_lag, max_lag, _MAX_MODEL_LAG_NS))
        # A receive using an earlier sample must not cross the previous expiry.
        if kind == 'receive' and expiry_ms is not None and model_ms < expiry_ms:
            expiry_lower, _ = self._model_interval(expiry_ms)
            if after_ns >= expiry_lower:
                raise RuntimeError('PEER_MODEL_TIME_INVALID: {} processing could cross lease expiry'.format(kind))

    def definitely_before_end(self, model_ms):
        # Count positive evidence only if its entire possible interval is
        # before the earliest possible observation-end sample.
        if self.marker is None:
            raise RuntimeError('observation end was not captured')
        _, upper = self._model_interval(model_ms)
        return upper <= self.marker[0]

    def possibly_before_end(self, model_ms):
        # Treat a fault as in-window if any possible occurrence overlaps it.
        if self.marker is None:
            raise RuntimeError('observation end was not captured')
        lower, _ = self._model_interval(model_ms)
        return lower <= self.marker[2]

    def definitely_processed_before_end(self, model_ms, before_ns, after_ns):
        if before_ns > after_ns:
            raise ValueError('processing clock interval is out of order')
        return self.definitely_before_end(model_ms) and after_ns <= self.marker[0]

    def report_invalid_timeouts(self, host_exit, terminal_rows):
        if self.clock_error is None or self.marker is None:
            return
        expiries = [row[3] for row in terminal_rows
                    if row[1:3] == (3, 3) and self.possibly_before_end(row[3])]
        print('PEER_MODEL_INVALID_DIAGNOSTIC test_valid=NO host_exit={} '
              'origin_ns={} end_before_ns={} end_after_ns={} '
              'in_window_expiry_ms={} max_possible_model_lag_ns={}'.format(
                  host_exit, self.origin_ns, self.marker[0], self.marker[2],
                  expiries, self.max_model_lag_ns), flush=True)

    def close(self):
        if self.read_fd is not None:
            os.close(self.read_fd)
            self.read_fd = None
        transport.time = self.previous_transport_time
