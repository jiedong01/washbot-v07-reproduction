"""RC1 simulator session state and synthetic timing owner."""
from __future__ import annotations
from collections import deque
import struct
from .protocol6_rc1_sim_types import Event, Faults, RequestLedger, _age, _loopback
from .protocol6_rc1_sim_control import ControlMixin
from .protocol6_rc1_sim_telemetry import TelemetryMixin
from .protocol6_rc1_sim_wire import crc16, encode_frame, validate_mcu_payload

class P6Peer(ControlMixin, TelemetryMixin):
    """Synthetic RC1 MCU peer. All addresses are constrained to IPv4 loopback."""
    def __init__(self, *, boot_id=0x0102030405060708,
                 mcu_addr=('127.0.0.2', 20001), host_addr=('127.0.0.1', 20001), initial_ms=0):
        if (not _loopback(mcu_addr) or not _loopback(host_addr) or not 0 < boot_id < 2**64
                or isinstance(initial_ms, bool) or not isinstance(initial_ms, int) or initial_ms < 0):
            raise ValueError('simulator needs loopback endpoints and nonzero boot')
        self.boot_id = boot_id
        self.mcu_addr = (mcu_addr[0], int(mcu_addr[1]))
        self.host_addr = (host_addr[0], int(host_addr[1]))
        self.faults = Faults()
        self.now_ms = initial_ms
        self.clock_origin = 0
        self.last_feedback = initial_ms
        self.session_highwater = 0
        self.session = 0
        self.active = False
        self.interlocked = False
        self.motion_authorized = False
        self.heartbeat_ms = initial_ms
        self.motion_ms = initial_ms
        self.motion_valid_ms = 0
        self.ledger = RequestLedger()
        self.device_ledgers = {0x15: RequestLedger(capacity=8),
                               0x16: RequestLedger(capacity=8)}
        self.open_cache = None
        self.barrier = 0
        self.action = None
        self.last_action_id = 0
        self.stop_pending = None
        self.events = {}
        self.next_event_id = 1
        self.event_window_ms = initial_ms
        self.event_attempts = 0
        self.event_cursor = 0
        self.link_history = deque(maxlen=8)
        self.seq = {}
        self.last_sent = {typ: initial_ms for typ in (0x23, 0x24, 0x25, 0x26, 0x15, 0x16)}
        self.buffer = []
        self.delayed = []
        self.x_mm = 0.0
        self.y_mm = 0.0
        self.yaw_mrad = 0.0
        self.travel_mm = 0.0
        self.vx_mm_s = 0.0
        self.wz_mrad_s = 0.0
        self.feedback_x_mm = 0.0
        self.feedback_y_mm = 0.0
        self.feedback_travel_mm = 0.0
        self.feedback_yaw_mrad = 0.0
        self.feedback_vx_mm_s = 0.0
        self.feedback_wz_mrad_s = 0.0
        self.odom_epoch = 1
        self.imu_epoch = 1
        self.pair_epoch = 1
        self.spray_session = 0
        self.spray_request = 0
        # Synthetic measured feedback is not changed by accepting an axis goal.
        self.height = 42
        self.pitch = 0
        self.height_target = None
        self.pitch_target = None
        self.water = 0
        self.foam = 0
        self.camera_session = 0
        self.camera_request = 0
        self.camera_target = 0
        self.camera_started = 0
        self.camera_reply_ms = 0
        self.camera_angle = -32768

    def _stamp(self, now):
        return (now - self.clock_origin) & 0xffffffff

    @property
    def progress(self):
        return 0.0 if self.action is None else self.action.progress

    def _next_seq(self, typ):
        self.seq[typ] = (self.seq.get(typ, 0) + 1) & 0xffff
        return self.seq[typ]

    def _encode(self, typ, payload):
        return encode_frame(typ, self._next_seq(typ), payload)

    def _delivery(self, raw, now):
        """Bounded deterministic outgoing faults; delays can reorder packets."""
        typ = raw[3]
        remaining = self.faults.drop_next.get(typ, 0)
        if not isinstance(remaining, int) or not 0 <= remaining <= 256:
            raise ValueError('invalid drop budget')
        if remaining:
            self.faults.drop_next[typ] = remaining - 1
            return []
        delay = self.faults.delay_next_ms.pop(typ, 0)
        duplicates = self.faults.duplicate_next.pop(typ, 0)
        if (not isinstance(delay, int) or not 0 <= delay <= 60000
                or not isinstance(duplicates, int) or not 0 <= duplicates <= 8):
            raise ValueError('invalid bounded delay or duplicate fault')
        corruption = self.faults.corrupt_next.pop(typ, None)
        if corruption == 'crc':
            raw = raw[:-1] + bytes((raw[-1] ^ 0x80,))
        elif corruption == 'length':
            altered = bytearray(raw)
            altered[6] = (altered[6] + 1) & 0xff
            altered[-2:] = struct.pack('<H', crc16(altered[:-2]))
            raw = bytes(altered)
        elif corruption is not None:
            raise ValueError('unknown corruption fault')
        count = 1 + duplicates
        if delay:
            if len(self.delayed) + count > 128:
                raise RuntimeError('delayed packet budget exceeded')
            self.delayed.extend((now + delay, raw) for _ in range(count))
            return []
        return [raw] * count

    def _buffer_packets(self, packets):
        if len(self.buffer) + len(packets) > 8192:
            raise RuntimeError('undrained output packet budget exceeded')
        self.buffer.extend(packets)

    def _queue(self, typ, payload, now):
        if not validate_mcu_payload(typ, payload):
            raise RuntimeError('simulator produced an invalid RC1 MCU payload')
        raw = self._encode(typ, payload)
        self._buffer_packets(self._delivery(raw, now))

    def _response(self, typ, seq, session, request, op, result, now):
        payload = struct.pack('<QIIHBBBBH', self.boot_id, session, request,
                              seq, typ, op if typ == 0x20 else 0, result, 0, 0)
        if not validate_mcu_payload(0x21, payload):
            raise RuntimeError('simulator produced an invalid RC1 response')
        return self._delivery(self._encode(0x21, payload), now)

    def _feedback_good(self, now):
        return (self.faults.odom_valid and self.faults.reference_ready
                and 0 < self.odom_epoch <= 0xffffffff and 0 < self.imu_epoch <= 0xffff
                and self.pair_epoch > 0 and _age(now, self.last_feedback) <= 120)

    def _epochs_match(self, action):
        return (action.odom_epoch == self.odom_epoch and action.imu_epoch == self.imu_epoch
                and action.pair_epoch == self.pair_epoch)

    def _stopped(self, now):
        return (self._feedback_good(now) and abs(self.feedback_vx_mm_s) <= 10.0
                and abs(self.feedback_wz_mrad_s) <= 20.0)

    def _reserve(self, resource):
        maxima = {'action': 8, 'stop': 2}
        if resource not in maxima:
            raise ValueError('unknown event resource')
        limit = self.faults.action_slots if resource == 'action' else self.faults.stop_slots
        if isinstance(limit, bool) or not isinstance(limit, int) or not 0 <= limit <= maxima[resource]:
            raise ValueError('event capacity exceeds RC1 bounds')
        if sum(event.resource == resource for event in self.events.values()) >= limit:
            return 0
        if self.next_event_id > 0xffffffff:
            return 0
        if resource == 'action' and self.next_event_id == 0xffffffff:
            return 0
        event_id = self.next_event_id
        self.next_event_id += 1
        self.events[event_id] = Event(event_id, resource, self.session)
        return event_id

    def _publish_event(self, event_id, request, action, revision, kind, reason, now):
        event = self.events.get(event_id)
        if event is None or event.published:
            raise RuntimeError('event not reserved or already published')
        event.request, event.action, event.revision = request, action, revision
        event.kind, event.reason, event.stamp = kind, reason, self._stamp(now)
        if not self.active:
            event.closed_at = now

    def _terminate_action(self, kind, reason, now):
        if self.action is None or self.action.phase != 'running':
            return
        a = self.action
        self._publish_event(a.event_id, a.request, a.action_id, a.revision, kind, reason, now)
        a.phase = 'terminal'
        self.motion_authorized = False

    def _end_session(self, now, reason):
        if not self.active:
            return
        self.active = False
        self.interlocked = True
        self.motion_authorized = False
        self._terminate_action(3, reason, now)
        self.water = self.foam = 0
        for event in self.events.values():
            if event.session == self.session and event.closed_at < 0:
                event.closed_at = now

    def reboot(self, boot_id):
        if not 0 < boot_id < 2**64 or boot_id == self.boot_id:
            raise ValueError('reboot must provide a distinct nonzero boot id')
        old_faults, mcu, host, now = self.faults, self.mcu_addr, self.host_addr, self.now_ms
        in_network, emitted = list(self.delayed), list(self.buffer)
        self.__init__(boot_id=boot_id, mcu_addr=mcu, host_addr=host, initial_ms=now)
        self.faults = old_faults
        self.clock_origin = now
        self.delayed, self.buffer = in_network, emitted

    def _tick_authority(self, now):
        # Runtime observe() invalidates device faults before router tick.
        fault = self.faults.mcu_fault or self.faults.height_fault or self.faults.pitch_fault
        if self.active and fault:
            self._end_session(now, 2)
        elif self.active and now - self.heartbeat_ms >= 1000:
            self._end_session(now, 4)
        elif self.active and not self._feedback_good(now):
            self._end_session(now, 4)
        if self.active and self.motion_authorized and now - self.motion_ms >= self.motion_valid_ms:
            self.interlocked = True
            self.motion_authorized = False
            self._terminate_action(3, 3, now)
        if self.active and not self.faults.safety_ready and self.motion_authorized:
            self.interlocked = True
            self.motion_authorized = False
            self._terminate_action(2, 1, now)

    def _advance_to(self, now_ms):
        if not isinstance(now_ms, int) or now_ms < self.now_ms:
            raise ValueError('test clock must be monotonically nondecreasing')
        while self.now_ms < now_ms:
            dt = min(20, now_ms - self.now_ms)
            self.now_ms += dt
            now = self.now_ms
            # ControlEngine_Tick retires heartbeat/lease before RelativeMotion_Step.
            self._tick_authority(now)
            self._update_plant(now, dt)
            self._stop_update(now)
            for typ, period, callback in ((0x23, 100, self._link), (0x24, 20, self._odom),
                                          (0x25, 20, self._imu), (0x26, 50, self._action_state),
                                          (0x15, 50, self._spray_state), (0x16, 100, self._camera_state)):
                if now - self.last_sent[typ] >= period:
                    self.last_sent[typ] = now
                    callback(now)
            self._events(now)
            ready = [row for row in self.delayed if row[0] <= now]
            self.delayed = [row for row in self.delayed if row[0] > now]
            self._buffer_packets([raw for _, raw in ready])

    def advance(self, now_ms):
        """Advance synthetic time, returning periodic statuses and pending events."""
        self._advance_to(now_ms)
        result, self.buffer = self.buffer, []
        return result
