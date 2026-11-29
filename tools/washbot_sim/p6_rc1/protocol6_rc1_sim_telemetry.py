"""RC1 simulator's bounded plant, telemetry and event scheduling."""
from __future__ import annotations
import math
import struct
from .protocol6_rc1_sim_types import _age

class TelemetryMixin:
    def _update_plant(self, now, dt):
        # Bounded acceleration approximates inertia; these are synthetic values.
        desired_v = desired_w = 0.0
        a = self.action
        if (a is not None and a.phase == 'running' and self.motion_authorized
                and now - a.started >= 120000):
            self.interlocked = True
            self._terminate_action(3, 4, now)
        if a is not None and a.phase == 'running' and not self._epochs_match(a):
            self.interlocked = True
            self._terminate_action(3, 4, now)
        if (a is not None and a.phase == 'running' and self.motion_authorized
                and self.faults.motor_enabled and not self.faults.stall_motion):
            sign = 1 if a.target > 0 else -1
            remaining = sign * (a.target - a.progress)
            limit = 100.0 if a.kind == 2 else 200.0
            desired = sign * min(limit, max(0.0, remaining * 2.0))
            if a.kind == 2:
                desired_v = desired
            else:
                desired_w = desired
        def approach(value, target, amount):
            return min(target, value + amount) if value < target else max(target, value - amount)
        old_v, old_w = self.vx_mm_s, self.wz_mrad_s
        self.vx_mm_s = approach(old_v, desired_v, 1000.0 * dt / 1000.0)
        self.wz_mrad_s = approach(old_w, desired_w, 2000.0 * dt / 1000.0)
        delta_v = (old_v + self.vx_mm_s) * 0.5 * dt / 1000.0
        delta_w = (old_w + self.wz_mrad_s) * 0.5 * dt / 1000.0
        self.x_mm += delta_v * math.cos(self.yaw_mrad / 1000.0)
        self.y_mm += delta_v * math.sin(self.yaw_mrad / 1000.0)
        self.yaw_mrad += delta_w
        self.travel_mm += delta_v
        if not self.faults.freeze_feedback:
            self.last_feedback = now
            self.feedback_x_mm = self.x_mm
            self.feedback_y_mm = self.y_mm
            self.feedback_travel_mm = self.travel_mm
            self.feedback_yaw_mrad = self.yaw_mrad
            self.feedback_vx_mm_s = self.vx_mm_s
            self.feedback_wz_mrad_s = self.wz_mrad_s
        self._update_action_feedback(now)

    def _update_action_feedback(self, now):
        # Mirrors RelativeMotion_Step against the most recent sensor sample;
        # sample age/delta are measured from its time, not callback time.
        a = self.action
        if a is None or a.phase != 'running' or not self.motion_authorized:
            return
        if (not self._feedback_good(now) or not self._epochs_match(a)
                or abs(self.feedback_vx_mm_s) > 3000
                or abs(self.feedback_wz_mrad_s) > 12000):
            self.interlocked = True
            self._terminate_action(3, 4, now)
            return
        elapsed = _age(self._stamp(self.last_feedback), self._stamp(a.progress_ms))
        if elapsed > 200:
            self.interlocked = True
            self._terminate_action(3, 4, now)
            return
        if elapsed == 0:
            return
        observed = self.feedback_travel_mm if a.kind == 2 else self.feedback_yaw_mrad
        previous = a.previous_travel_mm if a.kind == 2 else a.previous_yaw_mrad
        a.progress = observed - a.origin
        # MCU writes progress before these checks, and only updates sample_ms
        # afterwards. Failure telemetry can therefore carry this old timestamp.
        max_step = elapsed * (3.0 if a.kind == 2 else 12.0)
        if abs(observed - previous) > max_step:
            self.interlocked = True
            self._terminate_action(3, 4, now)
            return
        a.previous_travel_mm = self.feedback_travel_mm
        a.previous_yaw_mrad = self.feedback_yaw_mrad
        direction = 1 if a.target > 0 else -1
        error = a.target - a.progress
        if direction * error < -10 or (abs(error) > 10 and now - a.last_advanced >= 3000):
            self.interlocked = True
            self._terminate_action(3, 4, now)
            return
        if direction * (a.progress - a.last_progress) >= 1:
            a.last_progress, a.last_advanced = a.progress, now
        a.progress_ms = self.last_feedback
        if abs(error) <= 10 and self._stopped(now):
            if a.stable_since < 0:
                a.stable_since = self.last_feedback
            elif _age(self._stamp(self.last_feedback), self._stamp(a.stable_since)) >= 200:
                self._terminate_action(1, 0, now)
        else:
            a.stable_since = -1

    def _stop_update(self, now):
        stop = self.stop_pending
        if stop is None:
            return
        if now - stop.started >= 1500:
            self._publish_event(stop.event_id, stop.request, 0, 0, 6, 7, now)
            self.stop_pending = None
            return
        delay = self.faults.zero_delivery_delay_ms
        if not isinstance(delay, int) or not 0 <= delay <= 1500:
            raise ValueError('invalid zero-output delivery delay')
        if (not self.faults.block_zero_delivery and stop.zero_delivered_ms < 0
                and now - stop.started >= delay):
            stop.zero_delivered_ms = now
        valid = (not self.faults.freeze_feedback and not self.faults.block_stop_evidence
                 and self.odom_epoch == stop.odom_epoch and self.imu_epoch == stop.imu_epoch
                 and stop.zero_delivered_ms >= 0 and self.last_feedback > stop.zero_delivered_ms
                 and self._stopped(now))
        if not valid:
            stop.observations.clear()
        if valid:
            if not stop.observations or stop.observations[-1] != self.last_feedback:
                stop.observations.append(self.last_feedback)
            if len(stop.observations) >= 3 and stop.observations[-1] - stop.observations[0] >= 100:
                self._publish_event(stop.event_id, stop.request, 0, 0, 5, 0, now)
                self.stop_pending = None
                self.interlocked = False

    def _link(self, now):
        fault = self.faults.mcu_fault or self.faults.height_fault or self.faults.pitch_fault
        blocked = not self.faults.safety_ready or self.interlocked or fault
        flags = ((1 if self._stopped(now) else 0) |
                 (2 if self.faults.reference_ready and self._feedback_good(now) else 0) |
                 (4 if self._feedback_good(now) else 0) | (8 if blocked else 0) |
                 (16 if fault else 0))
        state = 3 if blocked else 2 if self.active else 1
        payload = struct.pack('<QIIIBBBB', self.boot_id, self._stamp(now),
                              self.session_highwater, self.session if self.active else 0,
                              state, flags, 1 if fault else 0, 0)
        self.link_history.append(self._stamp(now))
        self._queue(0x23, payload, now)

    def _odom(self, now):
        valid = 3 if self._feedback_good(now) else 0
        payload = struct.pack('<QIIiiihhHH', self.boot_id, self._stamp(self.last_feedback),
                              self.odom_epoch, int(self.feedback_x_mm), int(self.feedback_y_mm), int(self.feedback_yaw_mrad),
                              int(self.feedback_vx_mm_s), int(self.feedback_wz_mrad_s), valid, 0)
        self._queue(0x24, payload, now)

    def _imu(self, now):
        good = self._feedback_good(now)
        flags = 0x4f if good else 0
        # MCU wraps source degrees into [-180, 180) before nearest mrad.
        wrapped = (self.feedback_yaw_mrad + math.pi * 1000) % (math.tau * 1000) - math.pi * 1000
        yaw = int(wrapped + 0.5) if wrapped >= 0 else int(wrapped - 0.5)
        payload = struct.pack('<QIIIIiiiiiiiiiBBH', self.boot_id, self._stamp(now),
                              self._stamp(self.last_feedback), self._stamp(self.last_feedback),
                              self._stamp(self.last_feedback), 0, 0, yaw,
                              0, 0, int(self.feedback_wz_mrad_s), 0, 0, 9807, flags, 0,
                              self.imu_epoch if good else 0)
        self._queue(0x25, payload, now)

    def _action_state(self, now):
        a = self.action
        phase = (2 if self.stop_pending else 1 if a is not None and a.phase == 'running'
                 else 3 if a is not None else 4 if self.interlocked else 0)
        progress_valid = a is not None and self._feedback_good(now) and self._epochs_match(a)
        flags = phase | (0x18 if progress_valid else 0) | (0x20 if self._stopped(now) else 0)
        remaining = max(0, self.motion_valid_ms - (now - self.motion_ms)) if self.motion_authorized else 0
        if remaining:
            flags |= 0x40
        stop_id = self.stop_pending.request if self.stop_pending else 0
        if not stop_id:
            for event in self.events.values():
                if event.resource == 'stop' and event.published and event.session == self.session:
                    stop_id = event.request
        payload = struct.pack('<QIIIIIIiiIHHBBII', self.boot_id, self.session,
                              self._stamp(now), self._stamp(a.progress_ms) if progress_valid else 0,
                              a.action_id if a else 0, a.revision if a else 0,
                              a.request if a else 0, a.target if a else 0,
                              int(a.progress) if progress_valid else 0,
                              self.odom_epoch if progress_valid else 0,
                              self.imu_epoch if progress_valid else 0, min(65535, remaining),
                              a.kind if a else 0, flags,
                              a.event_id if a and a.phase == 'terminal' else 0, stop_id)
        self._queue(0x26, payload, now)

    def _spray_state(self, now):
        # Inputs are synthetic observed positions, never the accepted targets.
        f = self.faults
        available = 12 | (1 if f.height_available else 0) | (2 if f.pitch_available else 0)
        valid = (12 | (1 if f.height_valid and not f.height_fault else 0)
                 | (2 if f.pitch_valid and not f.pitch_fault else 0)) & available
        status = 1 if f.height_fault or f.pitch_fault else 2 if valid != available else 0
        payload = struct.pack('<QIIIHhBBBBBBBB', self.boot_id, self._stamp(now),
                              self.spray_session, self.spray_request, self.height, self.pitch,
                              self.water, self.foam, available, valid, 0, status, 0, 0)
        self._queue(0x15, payload, now)

    def _camera_state(self, now):
        moving = self.camera_target != 0 and now - self.camera_started < 1000
        if self.camera_target and not moving:
            self.camera_reply_ms = self._stamp(now)
            self.camera_angle = 190 if self.camera_target == 1 else 350
        flags = (4 if self.camera_session else 0) | (1 if self.camera_angle != -32768 else 0)
        payload = struct.pack('<QIIIIhBBBBH', self.boot_id, self._stamp(now),
                              self.camera_session, self.camera_request, self.camera_reply_ms,
                              self.camera_angle, self.camera_target, 0, 1 if moving else 0, flags, 0)
        self._queue(0x16, payload, now)

    def _events(self, now):
        # RC1 uses an overall 2-attempt budget per 100 ms and 200 ms retry.
        for event in list(self.events.values()):
            if event.published and event.closed_at >= 0 and now - event.closed_at >= 120000:
                del self.events[event.event_id]
        if now - self.event_window_ms >= 100:
            self.event_window_ms, self.event_attempts = now, 0
        ids = sorted(self.events)
        if not ids or self.event_attempts >= 2:
            return
        ordered = [eid for eid in ids if eid >= self.event_cursor] + [eid for eid in ids if eid < self.event_cursor]
        for event_id in ordered:
            if self.event_attempts >= 2:
                break
            event = self.events[event_id]
            if not event.published or (event.last_sent >= 0 and now - event.last_sent < 200):
                continue
            payload = struct.pack('<QIIIIIIBBH', self.boot_id, event.session, event.event_id,
                                  event.request, event.action, event.revision,
                                  event.stamp, event.kind, event.reason, 0)
            self._queue(0x22, payload, now)
            event.last_sent = now
            self.event_attempts += 1
            self.event_cursor = event_id + 1

