"""Check identity and freshness of the driver's manual-control ROS feedback.

The driver remains responsible for authenticating MCU frames and safety gates.
Mode confirmation is supplied only after the adapter checks the driver's mode
transaction diagnostics for the same identity and the current request.
"""
import math

from .manual_control_session import ManualFeedback


def _newer16(value, previous):
    difference = (value - previous) & 0xFFFF
    return 0 < difference < 0x8000


def _stamp_ns(message):
    stamp = message.header.stamp
    if (type(stamp.sec) is not int or type(stamp.nanosec) is not int
            or stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000):
        return None
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def _stamp_fresh(stamp, now_ros_ns, timeout_s):
    return (type(stamp) is int and stamp > 0 and type(now_ros_ns) is int
            and -20_000_000 <= now_ros_ns - stamp < int(timeout_s * 1_000_000_000))


def _fresh(received, now, timeout):
    return (type(now) in (int, float) and math.isfinite(now)
            and received is not None and 0 <= now - received < timeout)


def _identity(message):
    result = (message.boot_id, message.session_id, message.command_generation)
    if (any(type(value) is not int or value <= 0 for value in result)
            or result[0] > 0xFFFF or result[1] > 0xFFFF):
        return None
    return result


def _unit_yaw(message):
    try:
        if message.orientation_covariance[0] == -1:
            return None
        q = message.orientation
        values = (q.x, q.y, q.z, q.w)
        if any(type(v) not in (float, int) or not math.isfinite(v) for v in values):
            return None
        x, y, z, w = values
        norm = math.sqrt(sum(v * v for v in values))
        if not .98 <= norm <= 1.02:
            return None
        x, y, z, w = (v / norm for v in values)
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    except (AttributeError, IndexError, TypeError, ValueError):
        return None


class ManualTelemetry:
    def __init__(self, *, state_timeout_s, system_timeout_s, imu_timeout_s):
        values = (state_timeout_s, system_timeout_s, imu_timeout_s)
        if any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError('invalid telemetry timeout')
        self._state_timeout, self._system_timeout, self._imu_timeout = values
        self.identity = None
        self.failure = ''
        self._locked = False
        self._link = self._base = self._system = self._imu = None
        self._link_at = self._base_at = self._system_at = self._imu_at = None
        self._link_stamp = self._base_stamp = self._imu_stamp = None
        self._base_sequence = self._system_sequence = None
        self._mode_identity = None
        self._mode_at = None

    def _clear_observations(self):
        self._link = self._base = self._system = self._imu = None
        self._link_at = self._base_at = self._system_at = self._imu_at = None
        self._link_stamp = self._base_stamp = self._imu_stamp = None
        self._base_sequence = self._system_sequence = None
        self._mode_identity = self._mode_at = None

    def on_link(self, message, received_at, now_ros_ns):
        stamp = _stamp_ns(message)
        if (not _stamp_fresh(stamp, now_ros_ns, self._state_timeout)
                or (self._link_stamp is not None and stamp <= self._link_stamp)):
            return False
        identity = _identity(message)
        if self._locked and identity != self.identity:
            self.failure = 'identity_changed'
            self._clear_observations()
            return False
        if identity is None:
            self._clear_observations()
            self.identity = None
            return False
        if identity != self.identity:
            self._clear_observations()
            self.identity = identity
        self._link, self._link_at, self._link_stamp = message, received_at, stamp
        return True

    def on_base(self, message, received_at, now_ros_ns):
        stamp = _stamp_ns(message)
        seq = message.frame_seq
        if (self.identity is None or (message.boot_id, message.session_id_echo) != self.identity[:2]
                or type(seq) is not int or not 0 <= seq <= 0xFFFF
                or (self._base_sequence is not None and not _newer16(seq, self._base_sequence))
                or not _stamp_fresh(stamp, now_ros_ns, self._state_timeout)
                or (self._base_stamp is not None and stamp <= self._base_stamp)):
            return False
        self._base, self._base_at, self._base_stamp, self._base_sequence = message, received_at, stamp, seq
        return True

    def on_system(self, message, received_at):
        seq = message.frame_seq
        if (self.identity is None or (message.boot_id, message.session_id_echo) != self.identity[:2]
                or type(seq) is not int or not 0 <= seq <= 0xFFFF
                or (self._system_sequence is not None and not _newer16(seq, self._system_sequence))):
            return False
        self._system, self._system_at, self._system_sequence = message, received_at, seq
        return True

    def on_imu(self, message, received_at, now_ros_ns):
        stamp = _stamp_ns(message)
        if (self.identity is None or not _stamp_fresh(stamp, now_ros_ns, self._imu_timeout)
                or (self._imu_stamp is not None and stamp <= self._imu_stamp)):
            return False
        yaw = _unit_yaw(message)
        if yaw is None:
            self._imu = self._imu_at = None
            self._imu_stamp = stamp
            return False
        self._imu, self._imu_at, self._imu_stamp = yaw, received_at, stamp
        return True

    def set_mode_confirmed(self, identity, received_at):
        if identity != self.identity:
            return False
        self._mode_identity, self._mode_at = identity, received_at
        return True

    def has_fresh_context(self, now):
        return (not self.failure and self.identity is not None
                and _fresh(self._link_at, now, self._state_timeout)
                and _fresh(self._base_at, now, self._state_timeout)
                and _fresh(self._system_at, now, self._system_timeout)
                and _fresh(self._imu_at, now, self._imu_timeout))

    def revoke_mode(self):
        self._mode_identity = self._mode_at = None

    @property
    def latest_link(self):
        return self._link

    @property
    def latest_system(self):
        return self._system

    def lock_identity(self):
        if self.identity is None:
            raise ValueError('cannot lock an unknown driver identity')
        self._locked = True

    @property
    def latest_base(self):
        return self._base

    def feedback(self, now, stopped_epoch):
        if self.failure or self.identity is None:
            return None
        if not (_fresh(self._link_at, now, self._state_timeout)
                and _fresh(self._base_at, now, self._state_timeout)
                and _fresh(self._system_at, now, self._system_timeout)
                and _fresh(self._imu_at, now, self._imu_timeout)
                and self._mode_identity == self.identity and _fresh(self._mode_at, now, 2.0)):
            return None
        link, base, system = self._link, self._base, self._system
        if (not link.transport_connected or not link.communication_ready or not link.base_state_fresh
                or not link.ultrasonic_state_fresh or not link.motion_allowed or link.motion_inhibited
                or link.upper_layer_inhibit or link.fresh_twist_required
                or link.communication_rearm_required or link.odom_availability != 1
                or link.ultrasonic_availability != 1 or link.imu_availability != 1
                or base.status_flags & (1 << 16) or base.safety_state not in (0, 1)
                or system.mode != 1 or system.state != 2 or system.fault_code != 0):
            return None
        return ManualFeedback(self.identity, min(self._link_at, self._base_at,
            self._system_at, self._imu_at), True, self._imu,
            base.vx_actual_mm_s / 1000., base.wz_actual_mrad_s / 1000., stopped_epoch)
