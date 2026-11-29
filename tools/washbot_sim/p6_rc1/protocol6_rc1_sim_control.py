"""RC1 simulator request routing and control state transitions."""
from __future__ import annotations
import struct
from .protocol6_rc1_sim_types import Action, RequestLedger, Stop, _age, _loopback
from .protocol6_rc1_sim_wire import decode_frame, validate_host_payload

class ControlMixin:
    def _open(self, p, session, request, now):
        if self.open_cache is not None:
            old_session, old_request, old_payload, old_result = self.open_cache
            if session < old_session or (session == old_session and request < old_request):
                return 5
            if session == old_session and request == old_request:
                return old_result if p == old_payload else 9
        if self.active:
            result = 3
        elif session <= self.session_highwater:
            result = 5
        elif (not self._stopped(now) or not self.faults.safety_ready
              or not self.faults.resources_ready
              or self.faults.mcu_fault or self.faults.height_fault or self.faults.pitch_fault
              or (self.faults.height_available and not self.faults.height_ready)
              or (self.faults.pitch_available and not self.faults.pitch_ready)
              or self.stop_pending is not None):
            result = 3
        else:
            self.active = True
            self.session = session
            self.session_highwater = session
            self.heartbeat_ms = now
            self.ledger = RequestLedger(open_id=request)
            self.device_ledgers = {0x15: RequestLedger(capacity=8),
                                   0x16: RequestLedger(capacity=8)}
            self.barrier = request
            self.action = None
            self.last_action_id = 0
            result = 0
        self.open_cache = session, request, p, result
        return result

    def _valid_time(self, stamp, now):
        return stamp in self.link_history and _age(self._stamp(now), stamp) <= 500

    def _stop(self, request, now):
        # MCU StopTransaction_Start checks pending/published replay before order.
        if self.stop_pending is not None and self.stop_pending.request == request:
            return 0
        if any(e.resource == 'stop' and e.published and e.session == self.session
               and e.request == request for e in self.events.values()):
            return 0
        if request <= self.barrier:
            return 5
        self.barrier = request
        self.interlocked = True
        self.motion_authorized = False
        self._terminate_action(4, 6, now)
        if self.stop_pending is not None:
            return 3
        event_id = self._reserve('stop')
        if not event_id:
            return 10
        self.stop_pending = Stop(request, event_id, now, self.odom_epoch, self.imu_epoch)
        return 0

    def _goal(self, request, action_id, revision, target, valid, op, now):
        if not 50 <= valid <= 300:
            return 1
        if request <= self.barrier:
            return 5
        if (self.interlocked or self.stop_pending is not None or not self.faults.safety_ready
                or not self.faults.motor_enabled or not self._feedback_good(now)):
            return 6
        if abs(target) > 100000:
            return 6
        if self.action is None:
            if not self._stopped(now):
                return 2
            if action_id <= self.last_action_id:
                return 5
            if revision != 1:
                return 1
            if abs(target) > 500:
                return 6
            event_id = self._reserve('action')
            if not event_id:
                return 10
            origin = self.feedback_travel_mm if op == 2 else self.feedback_yaw_mrad
            self.action = Action(action_id, revision, request, op, target, event_id, now, now,
                                 origin, self.odom_epoch, self.imu_epoch, self.pair_epoch,
                                 progress_ms=self.last_feedback,
                                 previous_travel_mm=self.feedback_travel_mm,
                                 previous_yaw_mrad=self.feedback_yaw_mrad)
            self.last_action_id = action_id
        else:
            a = self.action
            if a.phase == 'terminal':
                return 5 if action_id <= self.last_action_id else 3
            if action_id != a.action_id:
                return 3
            if revision <= a.revision or request <= a.request:
                return 5
            if op != a.kind or (target > 0) != (a.target > 0):
                return 1
            if not self._epochs_match(a):
                self.interlocked = True
                self._terminate_action(3, 4, now)
                return 6
            remaining = (1 if target > 0 else -1) * (target - a.progress)
            if remaining < -10:
                self.interlocked = True
                self._terminate_action(3, 4, now)
                return 6
            if remaining > 500:
                return 6
            a.target, a.revision, a.request, a.stable_since = target, revision, request, -1
        self.barrier = request
        self.motion_authorized = True
        self.motion_ms = now
        self.motion_valid_ms = valid
        return 0

    def _control(self, payload, now):
        boot, session, request, action, revision, target, valid, op, _, stamp = struct.unpack(
            '<QIIIIiHBBI', payload)
        notify = op not in (4, 7)
        if boot != self.boot_id:
            return 4, notify
        if op == 1:
            return self._open(payload, session, request, now), notify
        if session != self.session:
            return 4, notify
        if self.open_cache is not None and session == self.open_cache[0] and request == self.open_cache[1]:
            return 9, notify
        group = {4: 'lease', 5: 'stop', 6: 'close', 7: 'heartbeat'}.get(op, 'goal')
        verdict, cached = self.ledger.lookup(group, request, payload)
        if verdict in ('replay', 'conflict'):
            return cached, notify
        if op == 5 and self.active:
            if verdict == 'stale' and request > self.barrier:
                self.barrier = request
                self.interlocked = True
                self.motion_authorized = False
                self._terminate_action(4, 6, now)
                result = 10
            else:
                result = self._stop(request, now)
        elif not self.active:
            result = 4
        elif verdict != 'new':
            result = 5
        elif op == 7:
            self.heartbeat_ms = now
            result = 0
        elif op == 6:
            if not self._stopped(now) or self.stop_pending is not None or self.motion_authorized:
                result = 3
            else:
                self.active = False
                self.water = self.foam = 0
                for event in self.events.values():
                    if event.session == self.session and event.closed_at < 0:
                        event.closed_at = now
                result = 0
        elif not self._valid_time(stamp, now):
            result = 5
        elif op == 4:
            if (not 50 <= valid <= 300 or not self.motion_authorized or self.action is None
                    or self.action.phase != 'running' or action != self.action.action_id):
                result = 5
            else:
                self.motion_ms, self.motion_valid_ms = now, valid
                result = 0
        else:
            result = self._goal(request, action, revision, target, valid, op, now)
        if verdict == 'new':
            self.ledger.record(group, request, payload, result)
        return result, notify

    def _device(self, typ, payload, now):
        boot, session, request = struct.unpack_from('<QII', payload)
        if boot != self.boot_id or session != self.session:
            return 4
        ledger = self.device_ledgers[typ]
        verdict, cached = ledger.lookup('device', request, payload.ljust(36, b'\x00'))
        if verdict in ('replay', 'conflict'):
            return cached
        if not self.active:
            result = 4
        elif verdict != 'new':
            result = 5
        elif typ == 0x15:
            mask = payload[16]
            height, pitch = struct.unpack_from('<Hh', payload, 20)
            axis = 'height' if mask == 1 else 'pitch' if mask == 2 else None
            value = height if mask == 1 else pitch
            if axis and not getattr(self.faults, axis + '_available'):
                result = 8
            elif mask == 1 and not 42 <= height <= 1444:
                result = 1
            elif mask == 2 and not 0 <= pitch <= 2094:
                result = 1
            elif axis and getattr(self.faults, axis + '_fault'):
                result = 7
            elif axis and not getattr(self.faults, axis + '_ready'):
                result = 2
            else:
                if axis:
                    setattr(self, axis + '_target', value)
                elif mask == 4:
                    self.water = payload[17]
                else:
                    self.foam = payload[18]
                self.spray_session, self.spray_request = session, request
                result = 0
        else:
            target = payload[16]
            if target != self.camera_target:
                self.camera_started = now
            self.camera_session, self.camera_request = session, request
            self.camera_target = target
            self.camera_reply_ms, self.camera_angle = 0, -32768
            result = 0
        if verdict == 'new':
            ledger.record('device', request, payload.ljust(36, b'\x00'), result)
        return result

    def receive(self, raw, source, now_ms):
        """Consume one datagram from the exact configured loopback peer."""
        self._advance_to(now_ms)
        # Even at an unchanged clock value, runtime observes faults before routing.
        self._tick_authority(now_ms)
        if source != self.host_addr or not _loopback(source):
            return []
        try:
            typ, seq, payload = decode_frame(raw, 'host')
        except ValueError:
            return []
        if not validate_host_payload(typ, payload):
            return []
        boot, session, request = struct.unpack_from('<QII', payload)
        if typ == 0x21:
            event = self.events.get(request)
            if boot == self.boot_id and event is not None and event.published and event.session == session:
                del self.events[request]
                if self.action is not None and self.action.phase == 'terminal' and self.action.event_id == request:
                    self.action = None
            return []
        if typ == 0x20:
            result, notify = self._control(payload, now_ms)
            return self._response(typ, seq, session, request, payload[30], result, now_ms) if notify else []
        result = self._device(typ, payload, now_ms)
        return self._response(typ, seq, session, request, 0, result, now_ms)

