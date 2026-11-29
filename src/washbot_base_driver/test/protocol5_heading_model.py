"""Test-only Protocol 5 heading model; never opens a hardware transport.

Derived from base_protocol.c, tracked_heading_pid.c and tracked6010.c. This is
a limited test reference, not a firmware replacement: plan delay and the IMU
fault latch are approximations; RTOS scheduling, CAN feedback and full safety
arbitration are not modelled. Finite acceleration/deceleration is a synthetic
plant, not a measurement or a physical stopping guarantee. Bench sensor flags are observations, not
permission.
"""

from dataclasses import dataclass
import math
import struct


@dataclass(frozen=True)
class Command:
    sequence: int
    session: int
    vx_mm_s: int
    heading_mrad: int
    valid_ms: int
    mode: int
    flags: int


def _crc16(data):
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def decode_command(data):
    if len(data) != 20 or data[:4] != b"\xaa\x55\x01\x01":
        raise ValueError("invalid command frame")
    sequence, length, session, vx, heading, valid_ms, mode, flags = (
        struct.unpack_from("<HHHhhHBB", data, 4)
    )
    if length != 10 or _crc16(data[:18]) != struct.unpack_from("<H", data, 18)[0]:
        raise ValueError("invalid payload length or CRC")
    if session == 0 or mode not in (0, 1, 2, 3) or not flags & 1:
        raise ValueError("invalid command fields")
    if mode == 1 and not -3142 <= heading <= 3142:
        raise ValueError("invalid absolute heading")
    return Command(sequence, session, vx, heading, valid_ms, mode, flags)


def _newer(candidate, previous):
    delta = (candidate - previous) & 0xFFFF
    return 0 < delta < 0x8000


def _wrap(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class HeadingModel:
    """Deterministic, externally clocked approximation for isolated tests."""

    def __init__(self, profile="bench", plan_delay_s=0.0):
        if profile not in ("bench", "synthetic"):
            raise ValueError("unknown simulated sensor profile")
        if not 0.0 <= plan_delay_s <= 1.0:
            raise ValueError("invalid simulated plan delay")
        self.plan_delay_s = plan_delay_s
        self.odom_valid = profile == "synthetic"
        self.ultrasonic_valid_mask = 0x0F if profile == "synthetic" else 0
        self.session_id = 0
        self.robot_mode = 0
        self.task_state = 0
        self.imu_valid = True
        self.fault_code = 0
        self._bound_session = 0
        self._candidate = 0
        self._candidate_seq = 0
        self._candidate_time = 0.0
        self._stops = 0
        self._last_seq = 0
        self._retired = set()
        self.last_accepted_at = None
        self._valid_ms = 0
        self._last_tick = None
        self.yaw_rad = 0.0
        self.odom_yaw_rad = 0.0
        self.x_m = 0.0
        self.y_m = 0.0
        self.actual_wz_rad_s = 0.0
        self.actual_vx_m_s = 0.0
        self.active = False
        self.motor_permitted = False
        self.target_heading_rad = None
        self.target_vx_m_s = 0.0
        self._current_command = None
        self._approved_command = None
        self._approved_at = None
        self._plan_due = None
        self._pending_command = None
        self._pending_at = None

    def _stop(self):
        self.active = False
        self.motor_permitted = False
        self.target_heading_rad = None
        self.target_vx_m_s = 0.0
        # Disabling command output does not instantly stop the synthetic plant.
        self._current_command = None
        self._approved_command = None
        self._approved_at = None
        self._plan_due = None
        self._pending_command = None
        self._pending_at = None

    def _start_candidate(self, cmd, now):
        self._candidate = cmd.session
        self._candidate_seq = cmd.sequence
        self._candidate_time = now
        self._stops = 1
        self._stop()

    def request_mode(self, session, robot_mode):
        # The full MODE_COMMAND sequence gate and ACK cache are not modelled.
        if self.fault_code or session != self.session_id or not session or not 0 <= robot_mode <= 5:
            return False
        if self._bound_session:
            return self._bound_session == session and self.robot_mode == robot_mode
        self._bound_session = session
        self.robot_mode = robot_mode
        self.task_state = 0 if robot_mode == 0 else 1
        self._stop()
        return True

    def complete_mode_start(self):
        # Called by the test harness only, not a claim of actual MCU readiness.
        if self.task_state != 1:
            raise ValueError("mode is not starting")
        self.task_state = 5 if self.robot_mode == 3 else 2

    def _authorized(self, cmd):
        if cmd.flags & 0xF8:
            return False
        if cmd.flags & 4 and (cmd.vx_mm_s != 0 or cmd.heading_mrad != 0):
            return False
        if cmd.mode != 1:
            return True
        if self.fault_code:
            return False
        if self.task_state != 2:
            return False
        autonomous = bool(cmd.flags & 2)
        if self.robot_mode == 1:
            return not autonomous
        if self.robot_mode in (2, 4, 5):
            return autonomous
        return False

    def receive(self, raw, now):
        try:
            cmd = decode_command(raw)
        except ValueError:
            return False
        if not self._authorized(cmd):
            return False
        if self.session_id:
            if cmd.session != self.session_id:
                # BASE_GATE_HOLD_STOP does not renew the active watchdog.
                self._stop()
                if cmd.mode == 0 and cmd.session not in self._retired:
                    self._retired.add(self.session_id)
                    self.session_id = 0
                    self._bound_session = 0
                    self.task_state = 3 if self.robot_mode else 0
                    self._start_candidate(cmd, now)
                return False
            if not _newer(cmd.sequence, self._last_seq):
                return False
            self._last_seq = cmd.sequence
        else:
            if cmd.session in self._retired:
                return False
            if not self._candidate or cmd.session != self._candidate:
                if cmd.mode == 0:
                    if self._candidate:
                        self._retired.add(self._candidate)
                    self._start_candidate(cmd, now)
                return False
            if now - self._candidate_time > 0.1:
                self._stops = 0
            if cmd.mode != 0:
                if _newer(cmd.sequence, self._candidate_seq):
                    self._candidate_seq = cmd.sequence
                self._candidate_time = now
                self._stops = 0
                return False
            if not _newer(cmd.sequence, self._candidate_seq):
                return False
            self._candidate_seq = cmd.sequence
            self._candidate_time = now
            self._stops += 1
            if self._stops < 3:
                return False
            self.session_id = cmd.session
            self._last_seq = cmd.sequence
            self._candidate = 0

        self.last_accepted_at = now
        self._valid_ms = max(50, min(300, cmd.valid_ms))
        if self._last_tick is None:
            self._last_tick = now
        if cmd.mode != 1:
            self._stop()
        else:
            self.active = True
            self._current_command = cmd
            if self._plan_due is None:
                self._pending_command = cmd
                self._pending_at = now
                self._plan_due = now + self.plan_delay_s
            self.target_vx_m_s = cmd.vx_mm_s / 1000.0
            # Firmware handles rounded +/-pi specially.
            self.target_heading_rad = (
                math.copysign(math.pi, cmd.heading_mrad)
                if abs(cmd.heading_mrad) == 3142
                else cmd.heading_mrad / 1000.0
            )
        return True

    @staticmethod
    def _approach(actual, desired, acceleration, deceleration, dt):
        slowing = (actual * desired < 0.0 or (actual != 0.0 and abs(desired) < abs(actual)))
        limit = (deceleration if slowing else acceleration) * dt
        return actual + max(-limit, min(limit, desired - actual))

    def tick(self, now):
        dt = 0.0 if self._last_tick is None else max(0.0, min(0.1, now - self._last_tick))
        self._last_tick = now
        if self.last_accepted_at is not None:
            if now >= self.last_accepted_at + self._valid_ms / 1000.0:
                self._stop()
            if now >= self.last_accepted_at + 0.5 and self.session_id:
                self._retired.add(self.session_id)
                self.session_id = 0
                self._bound_session = 0
                self.task_state = 3 if self.robot_mode else 0
                self._candidate = 0
        desired_vx = desired_wz = 0.0
        if self.active and not self.imu_valid:
            # Approximate the observed 0x122 latch, not the entire fault lifecycle.
            self.fault_code = 0x122
            self.task_state = 4
            self._stop()
        if self.active:
            if self._plan_due is not None and now >= self._plan_due:
                candidate = self._pending_command
                current = self._current_command
                compatible = bool(candidate and current and (
                    candidate.session, candidate.vx_mm_s, candidate.valid_ms,
                    candidate.mode, candidate.flags
                ) == (
                    current.session, current.vx_mm_s, current.valid_ms,
                    current.mode, current.flags
                ))
                exact = bool(candidate and current and candidate.sequence == current.sequence)
                older_running = bool(compatible and self.motor_permitted and
                                     _newer(current.sequence, candidate.sequence))
                candidate_fresh = bool(candidate and now < self._pending_at +
                                       max(50, min(300, candidate.valid_ms)) / 1000.0)
                if candidate_fresh and (exact or older_running):
                    self._approved_command = candidate
                    self._approved_at = self._pending_at
                self._plan_due = None
                self._pending_command = None
                self._pending_at = None
                if current and candidate and current.sequence != candidate.sequence:
                    self._pending_command = current
                    self._pending_at = self.last_accepted_at
                    self._plan_due = now + self.plan_delay_s
            approved = self._approved_command
            current = self._current_command
            compatible = bool(approved and current and (
                approved.session, approved.vx_mm_s, approved.valid_ms,
                approved.mode, approved.flags
            ) == (
                current.session, current.vx_mm_s, current.valid_ms,
                current.mode, current.flags
            ))
            exact = bool(compatible and approved.sequence == current.sequence and
                         approved.heading_mrad == current.heading_mrad)
            bridge = bool(compatible and self.motor_permitted and
                          _newer(current.sequence, approved.sequence))
            approved_valid = bool((exact or bridge) and now < self._approved_at +
                                  max(50, min(300, approved.valid_ms)) / 1000.0)
            self.motor_permitted = approved_valid
            if approved_valid:
                approved_heading = (math.copysign(math.pi, approved.heading_mrad)
                                    if abs(approved.heading_mrad) == 3142
                                    else approved.heading_mrad / 1000.0)
                error = _wrap(approved_heading - self.yaw_rad)
                if abs(error) > math.radians(1.0) or abs(self.actual_wz_rad_s) > 0.03:
                    output = 1.8 * error - 0.15 * self.actual_wz_rad_s
                    desired_wz = max(-0.349066, min(0.349066, output))
                desired_vx = approved.vx_mm_s / 1000.0

        # Synthetic closed-loop response only. These are deliberately finite
        # model constants, not measured device deceleration or safety limits.
        self.actual_vx_m_s = self._approach(self.actual_vx_m_s, desired_vx, 0.4, 0.15, dt)
        self.actual_wz_rad_s = self._approach(self.actual_wz_rad_s, desired_wz, 0.7, 0.5, dt)
        self.x_m += self.actual_vx_m_s * math.cos(self.odom_yaw_rad) * dt
        self.y_m += self.actual_vx_m_s * math.sin(self.odom_yaw_rad) * dt
        # Odometry and IMU have separate state even though this simple
        # synthetic plant currently applies the same angular rate.
        self.odom_yaw_rad += self.actual_wz_rad_s * dt
        self.yaw_rad = _wrap(self.yaw_rad + self.actual_wz_rad_s * dt)
