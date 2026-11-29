"""Mode 48.1 adapter. Reuse public services/lap bookkeeping, never legacy steering."""
from collections import deque
from dataclasses import fields
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from washbot_msgs.msg import BaseState
from washbot_decision.mode48_1_turn import TurnWatch, command_stage

from washbot_decision.mode48_1_recovery import RecoveryGate
from washbot_decision.mode48_1_timing import TimingRecorder, diagnostic, profiled, state_of
from washbot_decision.vehicle_lidar_follow import FollowState
from washbot_decision.vehicle_lidar_follow_node import VehicleLidarFollowNode
from washbot_decision.vehicle_geometry_follow import (
    Freshness, GeometryConfig, GeometryController, LocalScanGeometry, Pose, Scan, scan_points, wrap, line_heading,
)


def stamp_ns(message):
    return message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec


def pose_at(history, stamp, tolerance):
    """Interpolate wrapped yaw; allow only a bounded nearest sample at the ends."""
    if not history:
        return None
    for (ta, a), (tb, b) in zip(history, list(history)[1:]):
        if ta <= stamp <= tb:
            if max(stamp-ta, tb-stamp)*1e-9 > tolerance:
                return None
            u = (stamp-ta)/(tb-ta)
            return Pose(a.x+u*(b.x-a.x), a.y+u*(b.y-a.y),
                        wrap(a.yaw+u*wrap(b.yaw-a.yaw)),
                        a.v+u*(b.v-a.v), a.w+u*(b.w-a.w))
    t, p = min(history, key=lambda item: abs(item[0]-stamp))
    return p if abs(t-stamp)*1e-9 <= tolerance else None


class ScanOdomSyncGate:
    """Count only new accepted scan headers; never count control timer ticks."""
    def __init__(self, required=5):
        if isinstance(required, bool) or not isinstance(required, int) or required < 1:
            raise ValueError('sync_required_scans must be a positive integer')
        self.required = required
        self.consecutive = 0
        self.last_stamp = 0
        self.last_ok = None

    @property
    def ready(self):
        return self.consecutive >= self.required

    def reset(self):
        self.consecutive = 0
        self.last_ok = None

    def record(self, stamp, matched, now):
        if stamp <= self.last_stamp:
            return
        self.last_stamp = stamp
        if not matched:
            self.reset()
            return
        self.consecutive = min(self.required, self.consecutive + 1)
        self.last_ok = now


class VehicleGeometryFollowNode(VehicleLidarFollowNode):
    # Only perception warm-up faults may wait; all other faults remain hard.
    WAITABLE_INPUT_FAULTS = frozenset({
        'scan_header_age', 'odom_header_age', 'scan_odom_unsynchronized',
        'scan_invalid', 'scan_processing_overrun',
    })

    def __init__(self):
        self.geometry = None  # superclass publishes state during initialization
        super().__init__()
        if self.enable_semantic_capture:
            raise ValueError('mode48_1_geometry cannot enable semantic capture')
        defaults = GeometryConfig()
        values = {}
        for field in fields(defaults):
            name = field.name if field.name == 'development_mode' else 'geometry.' + field.name
            self.declare_parameter(name, getattr(defaults, field.name))
            values[field.name] = self.get_parameter(name).value
        self.cfg = GeometryConfig(**values)
        self.geometry = GeometryController(self.cfg)
        self.local_geometry = LocalScanGeometry(self.cfg)
        self.geometry.perception = self.local_geometry
        self.heading_error_pub = self.create_publisher(Float32, '/workbay_mapping/heading_error_deg', 10)
        self._lap_generation_seen = 0
        self.declare_parameter('sync_required_scans', 5)
        self.sync_gate = ScanOdomSyncGate(self.get_parameter('sync_required_scans').value)
        self.declare_parameter('geometry_process_every_n_scans', 1)
        self.geometry_process_every_n_scans = self.get_parameter('geometry_process_every_n_scans').value
        if (type(self.geometry_process_every_n_scans) is not int
                or self.geometry_process_every_n_scans < 1):
            raise ValueError('geometry_process_every_n_scans must be a positive integer')
        self.declare_parameter('armed_geometry_timeout_s', 5.0)
        self.armed_geometry_timeout_s = float(self.get_parameter('armed_geometry_timeout_s').value)
        if not math.isfinite(self.armed_geometry_timeout_s) or self.armed_geometry_timeout_s <= 0:
            raise ValueError('armed_geometry_timeout_s must be finite and positive')
        self._armed_since = None
        self._waiting_elapsed_s = 0.0
        self._waiting_reasons = []
        self._geometry_scan_index = 0
        self._sync_started = time.monotonic()
        self._sync_ready_elapsed = None
        self._last_sync_warning = -math.inf
        self._sync_diagnostic = {}
        self.target_lateral_m = self.cfg.target
        self.declare_parameter('link_backwards_recoverable_max_ms', 20.0)
        self.link_backwards_recoverable_max_ms = float(self.get_parameter('link_backwards_recoverable_max_ms').value)
        if not math.isfinite(self.link_backwards_recoverable_max_ms) or not 0 < self.link_backwards_recoverable_max_ms <= 20.0:
            raise ValueError('link_backwards_recoverable_max_ms must be in (0, 20]')
        self._link_identity_accepted = None
        self._link_backwards_diagnostic = {}
        self.freshness = Freshness()
        self.input_faults = {}
        self.recovery = None
        self.pause_count = 0
        self.last_resume_reason = ''
        self.recovery_limits = {}
        for name, default in (('odom', 3), ('scan', 2), ('safety_clear', 3)):
            parameter = 'recovery_fresh_'+name+'_count' if name != 'safety_clear' else 'recovery_safety_clear_count'
            self.declare_parameter(parameter, default)
            value = self.get_parameter(parameter).value
            if type(value) is not int or value < default:
                raise ValueError(parameter+' must be an integer >= '+str(default))
            self.recovery_limits[name] = value
        self.resume_service = self.create_service(Trigger, '/workbay_mapping/resume', self._on_resume)
        self.pose_history = deque(maxlen=200)
        self.pose = None
        self.allowed = False
        self.diagnostics_pub = self.create_publisher(
            String, '/workbay_mapping/geometry', 10)
        self._timing = TimingRecorder()
        self._timing.clock_metadata = {'type': str(self.get_clock().clock_type),
                                      'use_sim_time': self.get_parameter('use_sim_time').value}
        self._turn_watch = TurnWatch()
        self._turn_chain = {}
        self._turn_history = deque(maxlen=60)
        self._last_turn_record = -math.inf
        self._turn_base = None
        self._turn_output_w = 0.
        self.create_subscription(BaseState, '/base/state', self._on_turn_base, 10)
        self._last_diag = 0.
        self.get_logger().info(
            'Mode48.1 geometry: scan zero=left, negative=front, positive=rear; '
            'runtime requires rplidar_link and approximately 180deg stitched FOV. '
            'two-window heading; FOLLOW period=%.1fs; arc R=d_edge+%.4f m.'
            % (self.cfg.heading_observation_period_s, self.cfg.lidar_y))

    def _active(self):
        if self._waiting_nfc():
            return False  # Development startup has its own hard-only waiting checks.
        return self.controller.state in (FollowState.FOLLOWING, FollowState.WAIT_NFC)

    def _waiting_nfc(self):
        return not self._paused() and self.cfg.development_mode and self.controller.state == FollowState.WAIT_NFC

    def _startup_waiting(self):
        return self._armed() or self._waiting_nfc()

    def _armed(self):
        return self.geometry is not None and self.geometry.state == 'ARMED_WAIT_GEOMETRY'

    def _paused(self):
        return self.geometry is not None and self.geometry.state == 'WAIT_RECOVERY'

    def _base_pause_reason(self):
        link = self._base_link
        if link is None:
            return ''
        flags, inhibits = int(link.status_flags), int(link.motion_inhibit_reasons)
        if link.safety_state == 5 or flags & (1 << 3):
            return 'emergency_stop'
        # Do not relabel driver/encoder/power/control faults as an obstacle pause.
        hard = sum(1 << b for b in (7, 8, 9, 10, 11, 12, 13, 20, 23, 26, 27, 28, 29, 30, 31))
        if flags & hard or link.safety_state == 4:
            return ''
        if inhibits & 8 or flags & (1 << 5) or link.safety_state in (2, 3):
            return 'ultrasonic_hard_stop'
        if self._paused() and self._base_start_pending():
            return 'motion_authorization'
        return ''

    def _recoverable_reason(self, reason):
        if not self.cfg.development_mode:
            return ''
        if reason == 'protocol5_safety_inhibit':
            return self._base_pause_reason()
        if reason in ('turn_command_suppressed', 'turn_motion_stalled', 'turn_feedback_unavailable', 'turn_odom_stalled'):
            return reason
        return {'link_timestamp_backwards': 'link_timestamp_backwards', 'odom_header_age': 'odom_delayed', 'odom_stale': 'odom_delayed',
                'odom_unavailable': 'odom_delayed', 'scan_header_age': 'scan_delayed',
                'scan_stale': 'scan_delayed', 'scan_processing_overrun': 'scan_delayed',
                'scan_odom_unsynchronized': 'scan_odom_unsynchronized',
                'scan_odom_unsynchronized_timeout': 'scan_odom_unsynchronized',
                'lidar_collision': 'collision', 'motion_allow_revoked': 'motion_authorization',
                'motion_not_allowed': 'motion_authorization', 'allow_stale': 'motion_authorization'}.get(reason, '')

    def _pause(self, reason, now):
        gate = getattr(self, 'recovery', None)
        if gate is None:
            previous = (getattr(self.geometry, 'pause_previous_state', self.geometry.state)
                        if self._paused() else self.geometry.state)
            limits = getattr(self, 'recovery_limits', {})
            gate = RecoveryGate(reason, now, previous, limits.get('odom', 3),
                                limits.get('scan', 2), limits.get('safety_clear', 3))
            self.recovery = gate
            self.pause_count = getattr(self, 'pause_count', 0)+1
            self.geometry.pause(now)
            self.sync_gate.reset()
            self._last_recovery_warning = now
        else:
            gate.fail(reason)
        # Callback ordering must not lose an emergency behind an earlier allow=false.
        if self._base_pause_reason() == 'emergency_stop':
            gate.manual = True
            gate.manual_confirmed = False
            gate.reason = reason = 'emergency_stop'
        if reason == 'link_timestamp_backwards':
            gate.required['link'] = 5
            gate.counts['link'] = 0
            gate.stamps['link'] = self.freshness.stamps.get('link', 0)
        self.geometry.reason = ''
        self._waiting_reasons = [reason]
        self._publish_stop()
        self._publish_state(force=True)

    def _expire_recovery_evidence(self, now):
        gate = getattr(self, 'recovery', None)
        if gate is None:
            return
        for source, counter, timeout in (('odom', 'odom', self.cfg.odom_timeout),
                                         ('scan', 'scan', self.cfg.scan_timeout),
                                         ('link', 'safety', self.cfg.link_timeout)):
            age = now-self.freshness.received.get(source, -math.inf)
            if not 0 <= age <= timeout:
                gate.counts[counter] = 0
                if source == 'link' and 'link' in gate.counts:
                    gate.counts['link'] = 0
                if source == 'scan':
                    gate.counts['collision'] = 0
                gate.manual_confirmed = False

    def _recovery_blocker(self, now):
        self._expire_recovery_evidence(now)
        # A new emergency always upgrades the policy, even during another pause.
        base_reason = self._base_pause_reason()
        if base_reason == 'emergency_stop':
            self.recovery.manual = True
            self.recovery.manual_confirmed = False
            return base_reason
        reason = self._safety(now)
        if reason:
            self.recovery.manual_confirmed = False
            return self._recoverable_reason(reason) or reason
        if not self.sync_gate.ready:
            self.recovery.manual_confirmed = False
            return 'scan_odom_unsynchronized'
        gate = self.recovery
        if 'link' in gate.required and gate.counts['link'] < gate.required['link']:
            return 'link_recovering'
        if not gate.stable:
            return ('collision_clearing' if gate.collision else
                    'ultrasonic_clearing' if gate.ultrasonic else gate.reason)
        if self.pose is None or abs(self.pose.v) > self.cfg.stopped_v or abs(self.pose.w) > self.cfg.stopped_w:
            return 'recovering_geometry'
        # The actual resumed state requires additional post-stop fresh observations.
        obs = self.geometry.observation
        if not (obs and obs.received > gate.since and self._geometry_validity(now)['lateral_valid']):
            return 'recovering_geometry'
        return ''

    def _on_resume(self, request, response):
        self._publish_stop()
        if not self._paused() or getattr(self, 'recovery', None) is None:
            response.success, response.message = False, 'not_waiting_recovery'
            return response
        reason = self._recovery_blocker(time.monotonic())
        if reason:
            response.success, response.message = False, reason
            return response
        self.recovery.manual_confirmed = True
        response.success, response.message = True, 'resume_confirmed_waiting_for_fresh_geometry'
        return response

    def _advance_recovery(self, now):
        self._publish_stop()
        gate = self.recovery
        reason = self._recovery_blocker(now)
        safety = self._safety(now)
        if safety and not self._recoverable_reason(safety):
            self._latch(safety)
            return
        if not reason and gate.manual and not gate.manual_confirmed:
            reason = 'emergency_stop_cleared_waiting_manual_resume'
        self._waiting_reasons = [reason or 'recovering_geometry']
        self._waiting_elapsed_s = now-gate.since
        if reason:
            if now-getattr(self, '_last_recovery_warning', now) >= 5.:
                self.get_logger().warning('[48.1] WAIT_RECOVERY: '+reason)
                self._last_recovery_warning = now
            return
        self.last_resume_reason = gate.reason
        self.geometry.resume(now)
        if self.geometry.state == 'NEW_FACE_FIT':
            self.geometry.corner_stop_scan_stamp = max(
                self.geometry.corner_stop_scan_stamp, self.get_clock().now().nanoseconds)
        if self.controller.state == FollowState.WAIT_NFC:
            self.geometry.transition('IDLE', now)
            self._armed_since = now
        if self._armed():
            self._armed_since = now
        self.recovery = None
        self._waiting_reasons = ['recovering_geometry']
        self._publish_state(force=True)

    def _latch(self, reason):
        recoverable = self._recoverable_reason(reason)
        if recoverable and (self.geometry.state not in ('IDLE', 'ABORTED', 'COMPLETED') or self._waiting_nfc()):
            self._pause(recoverable, time.monotonic())
            return
        self.recovery = None
        self._armed_since = None
        self.geometry.abort(reason)
        self.controller.abort()
        self._publish_stop()
        self._publish_state(force=True)
        self.get_logger().error('Mode48.1 STOP: ' + reason)

    def _invalid(self, name, reason):
        if name in ('scan', 'scan_sync', 'odom'):
            self.sync_gate.reset()
        self.input_faults[name] = reason
        if self._paused() or self._active() or (self._startup_waiting() and reason not in self.WAITABLE_INPUT_FAULTS):
            self._latch(reason)

    def _accept_header(self, name, message, now, timeout):
        stamp = stamp_ns(message)
        check_ros_ns = self.get_clock().now().nanoseconds
        age = (check_ros_ns-stamp)*1e-9
        diagnostic(self, 'header', name, message, check_ros_ns, now, state_of(self), timeout)
        if not math.isfinite(age) or age < -.02 or age > timeout:
            self._invalid(name, name + '_header_age')
            return False
        self._expire_recovery_evidence(now)
        if not self.freshness.touch(name, now, stamp):
            # Duplicate frames never refresh a lease or count as confirmation.
            if stamp < self.freshness.stamps.get(name, 0):
                self._invalid(name, name + '_timestamp_backwards')
            return False
        return True

    @profiled
    def _on_scan(self, message):
        now = time.monotonic()
        self._expire_sync(now)
        if not self._accept_header('scan', message, now, self.cfg.scan_timeout):
            return
        n = len(message.ranges)
        values = (message.angle_min, message.angle_max, message.angle_increment,
                  message.range_min, message.range_max)
        if (not all(math.isfinite(v) for v in values) or n < 90 or n > 10000
                or message.angle_increment <= 0 or message.range_min < 0
                or message.range_max <= message.range_min
                or message.header.frame_id.lstrip('/') != 'rplidar_link'):
            self._invalid('scan', 'scan_metadata_or_frame')
            return
        span = (n-1)*message.angle_increment
        if (abs(span-math.pi) > math.radians(6)
                or abs(message.angle_min+math.pi/2) > math.radians(6)
                or abs(message.angle_max-math.pi/2) > math.radians(6)
                or abs(message.angle_min+span-message.angle_max) > 2*message.angle_increment):
            self._invalid('scan', 'scan_fov_not_expected_stitched_180deg')
            return
        lookup_started = time.monotonic()
        scan_pose = pose_at(self.pose_history, stamp_ns(message), self.cfg.pose_sync_tolerance)
        diagnostic(self, 'sync', stamp_ns(message), self.pose_history, scan_pose is not None,
                   (time.monotonic()-lookup_started)*1000)
        if scan_pose is None:
            self.sync_gate.record(stamp_ns(message), False, now)
            self._report_sync_failure(stamp_ns(message), now)
            # IDLE waits for history; active sessions still latch STOP immediately.
            self._invalid('scan_sync', 'scan_odom_unsynchronized')
            return
        self._startup_sync_failed_since = None  # Any actual matched scan breaks continuous failure.
        scan = Scan(stamp_ns(message), message.angle_min, message.angle_increment,
                    np.asarray(message.ranges, dtype=float), message.range_min, message.range_max)
        # Identical basic validity/collision checks to observe(), on EVERY new scan.
        # No fitting or endpoint search is allowed before sensor synchronization.
        points, _ = scan_points(scan, self.cfg)
        valid = len(points) >= self.cfg.line_min_points
        collision = bool(len(points) and np.any(
            np.linalg.norm(points, axis=1) < self.cfg.collision_distance))
        self.input_faults.pop('scan', None)
        if not valid or collision:
            self._invalid('scan', 'scan_invalid' if not valid else 'lidar_collision')
            return
        if self._paused():
            self.recovery.record('scan', stamp_ns(message))
            self.recovery.record('collision', stamp_ns(message))
        was_ready = self.sync_gate.ready
        self.sync_gate.record(stamp_ns(message), True, now)
        if self.sync_gate.ready:
            # Clear only the transient synchronization fault, never other safety faults.
            self.input_faults.pop('scan_sync', None)
            if not was_ready:
                self._sync_ready_elapsed = now-self._sync_started
                self.get_logger().info(
                    'SCAN_ODOM_SYNC_READY (%d consecutive scans, %.3fs since node init)'
                    % (self.sync_gate.required, self._sync_ready_elapsed))

        if not self.sync_gate.ready:
            return
        if not was_ready:
            self._geometry_scan_index = 0
        process_geometry = self._geometry_scan_index % self.geometry_process_every_n_scans == 0
        self._geometry_scan_index += 1
        if process_geometry:
            observation = self.local_geometry.observe(scan, scan_pose, now, self.geometry.state, controller=self.geometry)
            self.geometry.update_scan(observation)
        # Skipped frames never renew the fitted observation or advance edge evidence.
        if time.monotonic()-now > self.cfg.scan_timeout:
            self._invalid('scan', 'scan_processing_overrun')

    def _expire_sync(self, now):
        gate = self.sync_gate
        if gate.last_ok is not None and (
                now-gate.last_ok > self.cfg.scan_timeout or
                now-self.freshness.received.get('odom', -math.inf) > self.cfg.odom_timeout):
            gate.reset()

    def _report_sync_failure(self, stamp, now):
        history = self.pose_history
        nearest = min(history, key=lambda item: abs(item[0]-stamp))[0] if history else None
        self._sync_diagnostic = {
            'scan_stamp': stamp, 'matched_odom_stamp': None,
            'nearest_odom_stamp': nearest,
            'latest_odom_stamp': history[-1][0] if history else None,
            'delta_ms': (nearest-stamp)/1e6 if nearest is not None else None,
            'odom_history_oldest_stamp': history[0][0] if history else None,
            'odom_history_newest_stamp': history[-1][0] if history else None,
            'history_size': len(history), 'sync_ready': self.sync_gate.ready,
            'consecutive_sync_ok': self.sync_gate.consecutive,
            'phase': 'RUNNING' if self._active() else 'WAIT_SYNC_READY',
        }
        if now-self._last_sync_warning >= 1.:
            self._last_sync_warning = now
            self.get_logger().warning('scan_odom_unsynchronized ' + json.dumps(self._sync_diagnostic))

    @profiled
    def _on_odom(self, message):
        now = time.monotonic()
        if not self._accept_header('odom', message, now, self.cfg.odom_timeout):
            return
        p, q, t = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                  t.linear.x, t.linear.y, t.angular.z, *message.pose.covariance,
                  *message.twist.covariance)
        if (not all(math.isfinite(v) for v in values)
                or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.) > .02
                or message.header.frame_id.lstrip('/') != 'odom'
                or message.child_frame_id.lstrip('/') not in ('base_footprint', 'base_link')):
            self._invalid('odom', 'odom_invalid_or_frame')
            return
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        pose = Pose(p.x, p.y, yaw, math.hypot(t.linear.x, t.linear.y), t.angular.z)
        if self.pose_history:
            last_stamp, last = self.pose_history[-1]
            dt = (stamp_ns(message)-last_stamp)*1e-9
            # A reset/jump is not motion; do not feed it to lap or action tracking.
            if (math.hypot(pose.x-last.x, pose.y-last.y) > .03+.30*dt
                    or abs(wrap(pose.yaw-last.yaw)) > .05+.8*dt):
                self.pose_history.clear()
                self._invalid('odom', 'odom_jump_or_reset')
                return
        self.pose = pose
        self.pose_history.append((stamp_ns(message), pose))
        self.input_faults.pop('odom', None)
        if self._paused():
            self.recovery.record('odom', stamp_ns(message))
        if self._active() and not self._paused():
            reason = self._safety(now)
            if reason:
                self._latch(reason)
                return
        # Keep path/envelope bookkeeping; never invoke legacy abs(yaw)/NFC completion.
        if self.controller.state == FollowState.FOLLOWING and not self._paused() and self.geometry.lap_start_pose is not None:
            self._sync_lap_accounting()
            c = self.controller
            if c.start_xy is None:
                c.start_xy = (pose.x, pose.y)
            if c.last_xy is not None:
                c.arc_length_m += math.hypot(pose.x-c.last_xy[0], pose.y-c.last_xy[1])
            c.last_xy, c.last_yaw = (pose.x, pose.y), pose.yaw
            c.yaw_traveled_rad = self.geometry.signed_corner_yaw
            self._sample_path(pose.x, pose.y)

    def _on_motion_allow(self, message):
        self.allowed = bool(message.data)
        if self.allowed and self._startup_waiting():
            self._startup_authorized_once = True
        self.freshness.touch('allow', time.monotonic())
        super()._on_motion_allow(message)
        if not self.allowed and (self._paused() or self._active() or self._startup_waiting()):
            if (self.cfg.development_mode and self._startup_waiting()
                    and not getattr(self, '_startup_authorized_once', True)):
                return  # Initial authorization pending, not revocation of a granted lease.
            if self._paused():
                self.recovery.manual_confirmed = False
            else:
                self._latch('motion_allow_revoked')
            self._publish_stop()

    def _link_identity(self, message):
        # Humble here lacks per-message MessageInfo. Require one observed publisher;
        # unknown/multiple writers can never qualify a backwards frame for recovery.
        try:
            publishers = self.get_publishers_info_by_topic('/base/link_state')
        except Exception:
            publishers = []  # Unknown writer identity cannot authorize recovery.
        writer = ((publishers[0].node_namespace, publishers[0].node_name,
                   bytes(publishers[0].endpoint_gid)) if len(publishers) == 1 else None)
        return (writer, message.session_id, message.command_generation, message.boot_id)

    def _on_base_link(self, message):
        now = time.monotonic()
        stamp = stamp_ns(message)
        previous = self.freshness.stamps.get('link', 0)
        identity = self._link_identity(message)
        accepted_identity = getattr(self, '_link_identity_accepted', None)
        if stamp < previous:
            backward_ms = (previous-stamp)/1e6
            self._link_backwards_diagnostic = dict(
                last_link_stamp_ns=previous, offending_link_stamp_ns=stamp,
                link_backward_ms=backward_ms)
            same_identity = (identity[0] is not None and identity == accepted_identity)
            limit = getattr(self, 'link_backwards_recoverable_max_ms', 20.0)
            age = (self.get_clock().now().nanoseconds-stamp)*1e-9
            reason = ('link_timestamp_backwards_large' if backward_ms > limit else
                      'link_header_age' if not -.02 <= age <= self.cfg.link_timeout else
                      'link_timestamp_backwards_identity' if not same_identity else
                      'link_timestamp_backwards')
            if now-getattr(self, '_last_link_order_warning', -math.inf) >= 1.:
                self._last_link_order_warning = now
                self.get_logger().warning('link order: previous=%d offending=%d backward_ms=%.6f reason=%s' %
                                          (previous, stamp, backward_ms, reason))
            self._invalid('link', reason)
            return  # Never update lease, base safety, session or rearm from the old frame.
        gate = getattr(self, 'recovery', None)
        if stamp == previous and gate is not None and 'link' in gate.counts:
            gate.counts['link'] = 0
        if not self._accept_header('link', message, now, self.cfg.link_timeout):
            return
        self._link_identity_accepted = identity
        super()._on_base_link(message)
        if gate is not None and 'link' in gate.counts:
            if identity != accepted_identity:
                gate.counts['link'] = 0
            healthy = (identity[0] is not None and self._base_accepts_motion()
                       and not self._base_pause_reason())
            gate.record('link', stamp, healthy)
        self.input_faults.pop('link', None)
        if self._paused():
            cause = self._base_pause_reason()
            if cause in ('emergency_stop', 'ultrasonic_hard_stop') and cause != self.recovery.reason:
                self.recovery.fail(cause)
            if cause == 'emergency_stop':
                self.recovery.manual = True
                self.recovery.manual_confirmed = False
                self.recovery.reason = 'emergency_stop'
            self.recovery.record('safety', stamp_ns(message),
                                 self._base_accepts_motion() and not self._base_pause_reason())
            # Allow explicit rearm/authorization to catch up, but do not soften unknown faults.
            if self._base_accepts_motion() or self._base_pause_reason():
                self._publish_stop()
                return
        if (self._paused() or self._active() or self._startup_waiting()) and not self._base_accepts_motion() and not (
                self.cfg.development_mode and self._startup_waiting() and self._base_start_pending()):
            self._latch('protocol5_safety_inhibit')

    def _base_start_pending(self):
        link = self._base_link
        # Only explicit normal startup/rearm states; never communication loss or hard inhibit.
        return bool(link and link.transport_connected and link.base_state_fresh
                    and link.ultrasonic_state_fresh and link.odom_availability == 1
                    and link.imu_availability == 1 and link.ultrasonic_availability == 1
                    and link.state in (1, 2, 3, 9) and link.safety_state == 0
                    and not (link.motion_inhibit_reasons & ~(1 | 2 | 128))
                    and link.reason in ('waiting_for_stop_echo_and_stopped_base',
                                        'communication_ready_rearm_required',
                                        'communication_ready_waiting_for_fresh_twist',
                                        'communication_rearmed_waiting_for_fresh_twist',
                                        'mode_change_stopping_old_session'))

    def _base_accepts_motion(self):
        if not super()._base_accepts_motion():
            return False
        link = self._base_link
        return (link.transport_connected and link.base_state_fresh
                and link.ultrasonic_state_fresh and not link.motion_inhibit_reasons
                and link.odom_availability == 1 and link.imu_availability == 1
                and link.ultrasonic_availability == 1)

    def _safety(self, now):
        if self._base_pause_reason() == 'emergency_stop':
            return 'protocol5_safety_inhibit'
        if self.input_faults:
            return next(iter(self.input_faults.values()))
        reason = self.freshness.stale(now, self.cfg)
        if reason:
            return reason
        if self.pose is None:
            return 'odom_unavailable'
        if not self.allowed:
            return 'motion_not_allowed'
        if not self._base_accepts_motion():
            return 'protocol5_safety_inhibit'
        return ''

    def _start_hard_fault(self, now):
        for reason in self.input_faults.values():
            if reason not in self.WAITABLE_INPUT_FAULTS:
                return reason
        # Missing/expired authorization may wait at zero; explicit false never may.
        if 'allow' in self.freshness.received and not self.allowed:
            initial_pending = (self.cfg.development_mode and not self._active()
                               and (not self._startup_waiting()
                                    or not getattr(self, '_startup_authorized_once', True)))
            if not initial_pending:
                return 'motion_not_allowed'
        link_age = now-self.freshness.received.get('link', -math.inf)
        if link_age < 0 or link_age > self.cfg.link_timeout:
            return 'link_stale'
        if not self._base_accepts_motion() and not (self.cfg.development_mode and self._base_start_pending()):
            return 'protocol5_safety_inhibit'
        return ''

    def _waiting_hard_fault(self, now):
        reason = self._start_hard_fault(now)
        if reason:
            return reason
        for name in ('scan', 'odom', 'allow'):
            age = now-self.freshness.received.get(name, self._armed_since)
            # No authorization yet is pending; a received authorization expiring is a fault.
            if name == 'allow' and name not in self.freshness.received:
                continue
            if age < 0 or age > getattr(self.cfg, name+'_timeout'):
                return name+'_stale'
        reason = next((r for r in self.input_faults.values() if r != 'scan_odom_unsynchronized'), '')
        if reason:
            return reason
        rearm_context = (getattr(self._base_link, 'communication_rearm_required', False)
                         or getattr(self, '_startup_rearm_since', None) is not None)
        pending_rearm = bool(rearm_context and not self.allowed
                             and (self._base_start_pending() or self._base_accepts_motion()))
        if pending_rearm:
            if getattr(self, '_startup_rearm_since', None) is None:
                self._startup_rearm_since = now
            if now-self._startup_rearm_since > self.cfg.rearm_failure_timeout_s:
                return 'rearm_failed_timeout'
        else:
            self._startup_rearm_since = None
        # last_ok can be cleared by a later failure; successful raw matching resets the timer above.
        unsynced = 'scan_odom_unsynchronized' in self.input_faults.values() and self.sync_gate.last_ok is None
        if unsynced:
            if getattr(self, '_startup_sync_failed_since', None) is None:
                self._startup_sync_failed_since = now
            if now-self._startup_sync_failed_since > self.cfg.startup_sync_failure_timeout_s:
                return 'scan_odom_unsynchronized_timeout'
        else:
            self._startup_sync_failed_since = None
        return ''

    def _enter_geometry_wait(self, now):
        self.controller.reset_idle()
        self.geometry.transition('ARMED_WAIT_GEOMETRY', now)
        self.geometry.reason = ''
        self._armed_since = now
        self._waiting_elapsed_s = 0.
        self._last_wait_warning = now
        self._waiting_reasons = self._geometry_wait_reasons(now)
        self._last_diag = -math.inf
        self._publish_stop()
        self._publish_state(force=True)

    def _fit_valid(self, now):
        # Compatibility readiness composite; the three observation validities remain independent.
        obs = self.geometry.observation
        return bool(obs and obs.valid and not obs.collision and obs.fit is not None
                    and self._geometry_validity(now)['lateral_valid'] and self._geometry_validity(now)['heading_valid']
                    and 0 <= now-obs.received <= self.cfg.scan_timeout
                    and (self._armed_since is None or obs.received >= self._armed_since))

    def _geometry_wait_reasons(self, now):
        reasons = []
        for name in ('scan', 'odom'):
            age = now-self.freshness.received.get(name, -math.inf)
            if age < 0 or age > getattr(self.cfg, name + '_timeout'):
                reasons.append(name + '_not_fresh')
        if self.pose is None:
            reasons.append('odom_unavailable')
        if not self.sync_gate.ready:
            reasons.append('scan_odom_not_ready')
        obs = self.geometry.observation
        surface_ready = bool(obs and obs.valid and not obs.collision
                             and self._geometry_validity(now)['lateral_valid']
                             and 0 <= now-obs.received <= self.cfg.scan_timeout
                             and (self._armed_since is None or obs.received >= self._armed_since))
        if not (surface_ready if self.cfg.development_mode else self._fit_valid(now)):
            reasons.append('fit_invalid')
        allow_age = now-self.freshness.received.get('allow', -math.inf)
        if not self.allowed or not 0 <= allow_age <= self.cfg.allow_timeout:
            reasons.append('motion_not_allowed')
        link_age = now-self.freshness.received.get('link', -math.inf)
        if not self._base_accepts_motion() or not 0 <= link_age <= self.cfg.link_timeout:
            reasons.append('base_not_ready')
        reasons.extend(r for r in self.input_faults.values() if r not in reasons)
        if self.cfg.development_mode:
            labels = {'fit_invalid': 'vehicle_surface', 'scan_odom_not_ready': 'scan_sync',
                      'scan_odom_unsynchronized': 'scan_sync',
                      'odom_not_fresh': 'odom', 'odom_unavailable': 'odom',
                      'motion_not_allowed': 'motion_authorization', 'base_not_ready': 'base_ready'}
            reasons = list(dict.fromkeys(labels.get(r, r) for r in reasons))
            if getattr(self._base_link, 'communication_rearm_required', False):
                reasons.append('protocol5_rearm')
        return reasons

    def _on_start(self, request, response):
        if self._paused():
            response.success, response.message = False, 'use_resume_service'
            return response
        if self._paused() or self._active() or self._startup_waiting():
            response.success, response.message = False, 'already_active'
            return response
        now = time.monotonic()
        self._expire_sync(now)
        reason = self._start_hard_fault(now)
        if reason:
            response.success, response.message = False, reason
            self._publish_stop()
            return response
        diagnostic(self, 'new_session')
        self.controller.reset_idle()  # session bookkeeping only; never resets EKF
        self._startup_rearm_since = None
        self._startup_sync_failed_since = None
        self._startup_authorized_once = self.allowed
        if self.cfg.development_mode and not self.controller.nfc_matches():
            self.controller.state = FollowState.WAIT_NFC
            self.geometry.transition('IDLE', now)
            self.geometry.reason = ''
            self._armed_since = now
            self._waiting_elapsed_s = 0.
            self._last_wait_warning = now
            self._waiting_reasons = ['nfc']
            self._last_diag = -math.inf
            self._publish_stop()
            self._publish_state(force=True)
            response.success, response.message = True, 'wait_nfc'
            return response
        self.geometry.transition('ARMED_WAIT_GEOMETRY', now)
        self.geometry.reason = ''
        self._armed_since = now
        self._waiting_elapsed_s = 0.0
        self._last_wait_warning = now
        self._waiting_reasons = self._geometry_wait_reasons(now)
        self._last_diag = -math.inf
        self._publish_stop()
        self._publish_state(force=True)
        response.success, response.message = True, 'armed_waiting_for_geometry'
        return response

    def _advance_armed(self, now):
        self._waiting_elapsed_s = now-self._armed_since
        self._waiting_reasons = self._geometry_wait_reasons(now)
        hard_fault = self._waiting_hard_fault(now) if self.cfg.development_mode else self._start_hard_fault(now)
        if hard_fault:
            self._latch(hard_fault)
        elif not self.cfg.development_mode and self._waiting_elapsed_s >= self.armed_geometry_timeout_s:
            self.get_logger().error('geometry_not_ready_timeout: ' +
                                    ', '.join(self._waiting_reasons or ['deadline_expired']))
            self._latch('geometry_not_ready_timeout')
        elif not self._waiting_reasons:
            # Preserve original NFC/lap bookkeeping and stopped INITIAL_FIT.
            self._armed_since = None
            self.geometry.transition('IDLE', now)
            if self.cfg.development_mode:
                # NFC was fulfilled before entering ARMED; do not ask for it a second time.
                self.controller._begin_following()
                response = Trigger.Response(success=True, message='following')
            else:
                response = super()._on_start(None, Trigger.Response())
            if not response.success:
                self._latch(response.message)
            elif self.controller.state == FollowState.FOLLOWING:
                self.geometry.start(self.pose, now)
            self._publish_state(force=True)
        elif (self.cfg.development_mode
              and self._waiting_elapsed_s >= self.armed_geometry_timeout_s
              and now-self._last_wait_warning >= 5.0):
            self._last_wait_warning = now
            message = ('waiting_for_vehicle_surface' if self._waiting_reasons == ['vehicle_surface']
                       else 'waiting_for_start_readiness: '+', '.join(self._waiting_reasons))
            self.get_logger().warning('[48.1] '+message)
        if not self._armed():
            self._last_diag = -math.inf  # Report promotion/timeout in this same tick.

    def _on_nfc(self, message):
        if self._paused():
            self.controller.current_tag_id = str(message.data or '').strip()
            return
        if self._waiting_nfc():
            now = time.monotonic()
            reason = self._waiting_hard_fault(now)
            if reason:
                self._latch(reason)
                return
            self.controller.current_tag_id = str(message.data or '').strip()
            if self.controller.nfc_matches():
                self._enter_geometry_wait(now)
            return
        if self._active():
            reason = self._safety(time.monotonic())
            if reason:
                self._latch(reason)
                return
        super()._on_nfc(message)
        if self.controller.state == FollowState.FOLLOWING and self.geometry.state == 'IDLE':
            self.geometry.start(self.pose, time.monotonic())

    def _on_abort(self, request, response):
        self.recovery = None
        self._armed_since = None
        self.geometry.abort('operator_abort')
        return super()._on_abort(request, response)

    def _on_turn_base(self, message):
        # Diagnostic-only cache: never substitutes for the existing safety/link checks.
        stamp = stamp_ns(message)
        previous = getattr(self, '_turn_base', None)
        if previous is not None and stamp <= stamp_ns(previous):
            return
        age = (self.get_clock().now().nanoseconds-stamp)*1e-9
        if not -.02 <= age <= self.cfg.link_timeout:
            return
        self._turn_base = message
        self._turn_base_received = time.monotonic()

    def _publish_stop(self):
        self._turn_output_w = 0.
        super()._publish_stop()

    def _inspect_turn(self, now, requested, output):
        g = self.geometry
        if not hasattr(self, '_turn_watch'):
            self._turn_watch = TurnWatch()
            self._turn_history = deque(maxlen=60)
            self._last_turn_record = -math.inf
        plan = g.adjust_plan
        if g.state not in ('TURN', 'MOVE', 'TURN_BACK') or plan is None or self.pose is None:
            self._turn_watch.reset()
            return False
        if self.controller.state in (FollowState.ABORTED, FollowState.COMPLETED):
            g.abort('controller_terminal_during_adjust')
            self._publish_stop()
            return True
        target = plan.face_heading if g.state == 'TURN_BACK' else plan.move_heading
        error = wrap(target-self.pose.yaw)
        base = getattr(self, '_turn_base', None)
        base_fresh = (base is not None and 0 <= now-getattr(self, '_turn_base_received', -math.inf) <= self.cfg.link_timeout
                      and -.02 <= (self.get_clock().now().nanoseconds-stamp_ns(base))*1e-9 <= self.cfg.link_timeout)
        applied = base.wz_applied_mrad_s*.001 if base_fresh else None
        actual = base.wz_actual_mrad_s*.001 if base_fresh else None
        reason = ''
        if self.cfg.development_mode and g.state in ('TURN', 'TURN_BACK'):
            reason = self._turn_watch.update((g.state, plan.generation), now, self.pose.yaw,
                                            error, requested, output, applied, actual, self.cfg)
        else:
            self._turn_watch.reset()
        self._turn_chain = dict(
            adjust_plan_generation=plan.generation, adjust_face_heading_deg=math.degrees(plan.face_heading),
            adjust_move_heading_deg=math.degrees(plan.move_heading), adjust_move_distance_m=plan.move_distance,
            adjust_alpha_deg=math.degrees(plan.adjust_alpha), adjust_delta_m=plan.adjust_delta,
            adjust_created_scan_stamp=plan.created_scan_stamp,
            adjust_created_odom_pose=[plan.created_odom_pose.x, plan.created_odom_pose.y, plan.created_odom_pose.yaw],
            adjust_heading_source=plan.heading_source, turn_target_yaw_deg=math.degrees(target),
            turn_current_yaw_deg=math.degrees(self.pose.yaw), turn_error_deg=math.degrees(error),
            turn_cmd_w=requested, turn_output_w=output,
            turn_output_semantics='geometry_publish_argument_not_external_echo', turn_applied_w=applied, turn_actual_w=actual,
            turn_base_feedback_fresh=base_fresh, turn_base_command_w=base.wz_command_mrad_s*.001 if base_fresh else None,
            turn_base_stamp_ns=stamp_ns(base) if base else None,
            turn_odom_stamp_ns=self.freshness.stamps.get('odom'), turn_progress_deg=self._turn_watch.progress_deg,
            turn_stall_s=self._turn_watch.elapsed, controller_state=self.controller.state.value,
            turn_chain_stage=command_stage(requested, output, applied, actual, self.cfg.stopped_w) if reason else '',
            turn_observed_state=g.state, turn_observed_ros_ns=self.get_clock().now().nanoseconds)
        if now-self._last_turn_record >= .095 or reason:
            self._last_turn_record = now
            self._turn_history.append(dict(self._turn_chain))
        if reason:
            # Zero + state transition precede any diagnostic file I/O.
            self._pause(reason, now)
            self._last_diag = -math.inf
            try:
                from pathlib import Path
                path = Path('/tmp/mode48_1_turn_stall_%d.json' % time.time_ns())
                path.write_text(json.dumps(dict(reason=reason, trigger=self._turn_chain,
                                                samples=list(self._turn_history)), allow_nan=False))
                self._turn_chain['turn_failure_dump'] = str(path)
            except (OSError, ValueError) as exc:
                self._turn_chain['turn_dump_error'] = str(exc)
            self.get_logger().warning('Mode48.1 TURN paused: '+reason+' '+json.dumps(self._turn_chain))
            return True
        return False

    @profiled
    def _control_tick(self):
        now = time.monotonic()
        self._expire_sync(now)
        recovering_tick = self._paused()
        if recovering_tick:
            self._advance_recovery(now)
        if self._waiting_nfc() and not recovering_tick:
            self._waiting_elapsed_s = now-self._armed_since
            reason = self._waiting_hard_fault(now)
            if reason:
                self._latch(reason)
                return
            self._publish_stop()
            if now-self._last_wait_warning >= 5.:
                self._last_wait_warning = now
                self.get_logger().warning('[48.1] waiting_for_nfc')
        obs = self.geometry.observation
        if (self.cfg.development_mode and self.geometry.state == 'INITIAL_FIT'
                and self.geometry.lap_start_pose is None
                and obs and obs.valid and not obs.collision
                and 0 <= now-obs.received <= self.cfg.scan_timeout and not obs.lateral_valid
                and not self._safety(now)):
            # A surface that disappears during the stopped startup dwell is still waiting,
            # not a motion fault. Freshness and hard input faults are checked below.
            self.controller.reset_idle()
            self.geometry.transition('ARMED_WAIT_GEOMETRY', now)
            self._armed_since = now
            self._last_wait_warning = now
        was_armed = self._armed() and not recovering_tick
        if was_armed:
            self._publish_stop()
            self._advance_armed(now)
        if self._active() and not self._paused() and not recovering_tick:
            reason = self._safety(now)
            if reason:
                self._latch(reason)
                return
        if self.controller.state == FollowState.FOLLOWING and not was_armed and not recovering_tick and not self._paused():
            v, w = self.geometry.step(self.pose, now, ros_stamp_ns=self.get_clock().now().nanoseconds)
            self._sync_lap_accounting()
            if self._paused():
                self._pause(self._recoverable_reason(self.geometry.reason) or self.geometry.reason, now)
                v, w = 0., 0.
            if self.geometry.state == 'ABORTED':
                self._latch(self.geometry.reason)
                return
            if self.geometry.state == 'COMPLETED':
                self.controller.state = FollowState.COMPLETED
                self.controller.reason = self.geometry.reason
                self._publish_stop()
                self._publish_progress(1.)
                self._publish_vehicle_envelope_once()
                v, w = 0., 0.
            if self._inspect_turn(now, float(w), float(w)):
                v, w = 0., 0.
            self._turn_output_w = float(w)
            msg = Twist()
            msg.linear.x, msg.angular.z = float(v), float(w)
            self.cmd_pub.publish(msg)
        else:
            self._publish_stop()
            self._inspect_turn(now, 0., 0.)
        self._publish_state()
        self._publish_progress(1. if self.geometry.state == 'COMPLETED' else min(.99, self.geometry.signed_corner_yaw/(2*math.pi)))
        lateral, bearing = self._geometry_measurements(now)
        if now-getattr(self, '_last_measure', -math.inf) >= .095:
            self._last_measure = now
            self.lateral_measure_pub.publish(Float32(data=lateral))
            self.bearing_measure_pub.publish(Float32(data=bearing))
            self.heading_error_pub.publish(Float32(data=bearing))  # bearing is a 48.1-only compatibility alias
        if now-self._last_diag >= .5:
            self._last_diag = now
            obs = self.geometry.observation
            fit = obs.fit if obs else None
            display_state = (self.controller.state.value if self.controller.state == FollowState.WAIT_NFC else self.geometry.state)
            data = {'profile': 'mode48_1_geometry', 'state': display_state,
                    'geometry_state': self.geometry.state,
                    'development_mode': self.cfg.development_mode,
                    'warning': self.geometry.warning if now <= self.geometry.warning_until else '',
                    'completion_armed': self.geometry.completion_armed,
                    'observation_generation': self.geometry.observation_generation,
                    'reason': self.geometry.reason, 'scan_stamp': self.geometry.last_scan,
                    'adjust_attempts': self.geometry.attempts,
                    'arc_yaw_deg': math.degrees(self.geometry.arc_progress)}
            data.update(getattr(self, '_turn_chain', {}))
            data['adjust_plan_valid'] = self.geometry.adjust_plan is not None
            data['adjust_plan_generation'] = self.geometry.adjust_plan_generation
            data['turn_output_w'] = getattr(self, '_turn_output_w', 0.)
            data.update(lateral_m=lateral if math.isfinite(lateral) else None,
                        bearing_deg=bearing if math.isfinite(bearing) else None,
                        heading_frozen=bool(fit and fit.heading_frozen),
                        corner_count=self.geometry.confirmed_corner_count,
                        signed_corner_yaw_deg=math.degrees(self.geometry.signed_corner_yaw),
                        arc_yaw_this_corner_deg=math.degrees(self.geometry.arc_yaw_this_corner),
                        lap_corner_yaw_total_deg=math.degrees(self.geometry.lap_corner_yaw_total),
                        pending_corner=self.geometry.pending_corner,
                        corner_stop_time=self.geometry.corner_stop_time if math.isfinite(self.geometry.corner_stop_time) else None,
                        corner_stop_scan_stamp=self.geometry.corner_stop_scan_stamp,
                        back_count=self.local_geometry.back_count, front_count=self.local_geometry.front_count)
            data.update(armed=self._armed(), fit_valid=self._fit_valid(now),
                        motion_allowed=(self.allowed and 0 <= now-self.freshness.received.get(
                            'allow', -math.inf) <= self.cfg.allow_timeout),
                        base_ready=(self._base_accepts_motion() and 0 <= now-self.freshness.received.get(
                            'link', -math.inf) <= self.cfg.link_timeout),
                        waiting_elapsed_s=self._waiting_elapsed_s,
                        waiting_reason=([('nfc' if self.cfg.development_mode else 'waiting_for_nfc_tag')]
                                        if self.controller.state == FollowState.WAIT_NFC else list(self._waiting_reasons)),
                        geometry_enabled=self.sync_gate.ready,
                        geometry_status=('GEOMETRY_ENABLED' if self.sync_gate.ready else 'WAIT_SENSOR_READY'),
                        geometry_process_every_n_scans=self.geometry_process_every_n_scans,
                        sync_ready=self.sync_gate.ready,
                        sync_status=('SCAN_ODOM_SYNC_READY' if self.sync_gate.ready else 'WAIT_SYNC_READY'),
                        consecutive_sync_ok=self.sync_gate.consecutive,
                        sync_required_scans=self.sync_gate.required,
                        sync_ready_elapsed_s=self._sync_ready_elapsed,
                        status_stamp_ns=self.get_clock().now().nanoseconds,
                        last_sync_failure=self._sync_diagnostic)
            data.update(heading_calculation_count=self.local_geometry.heading_calculation_count,
                        heading_calculation_ms=self.local_geometry.heading_calculation_ms,
                        heading_observation_period_s=self.cfg.heading_observation_period_s,
                        arc_radius_m=self.geometry.arc_radius,
                        internal_odom_history_lag_ms=(
                            (self.get_clock().now().nanoseconds-self.pose_history[-1][0])/1e6
                            if self.pose_history else None))
            data.update(self._geometry_validity(now))
            if self.cfg.development_mode and display_state == 'FOLLOW':
                data['waiting_reason'] = (['lateral'] if not data['lateral_valid'] else
                                          ['heading_pending'] if not data['heading_valid'] else [])
            if self.geometry.waiting_reason:
                data['waiting_reason'] = [self.geometry.waiting_reason]
            if self._waiting_nfc() and not self.sync_gate.ready:
                data['waiting_reason'] = ['nfc', 'scan_sync']
            data['effective_edge_enabled'] = self.geometry.effective_edge_enabled(now)
            data['edge_enabled'] = data['effective_edge_enabled']
            data['heading_pending_stopped'] = self.geometry.heading_pending_stopped
            data['heading_pending_travel_m'] = self.geometry.heading_pending_travel
            data['closing'] = bool(self.geometry.completion_armed and self.geometry.state not in ('ABORTED', 'COMPLETED'))
            data['closing_travel_m'] = self.geometry.closing_travel
            timing = getattr(self, '_timing', None)
            if timing is not None:
                data['timing_failure_dump'] = timing.dump_path
                data['timing_dump_error'] = timing.dump_error
                data['timing_diagnostic_errors'] = timing.errors
            data.update(getattr(self, '_link_backwards_diagnostic', {}))
            data.setdefault('last_link_stamp_ns', self.freshness.stamps.get('link', 0))
            data.setdefault('offending_link_stamp_ns', None)
            data.setdefault('link_backward_ms', 0.)
            data['link_recovery_required'] = 5
            data['link_recovery_count'] = (self.recovery.counts.get('link', 0)
                                           if getattr(self, 'recovery', None) else 0)
            data.update(pause_count=getattr(self, 'pause_count', 0),
                        last_resume_reason=getattr(self, 'last_resume_reason', ''))
            if self._paused():
                data.update(self.recovery.status())
                data.update(state='WAIT_RECOVERY', waiting_reason=list(self._waiting_reasons), lateral_valid=False,
                            heading_valid=False, edge_valid=False, lateral_m=None, bearing_deg=None)
            data['heading_error_deg'] = data['bearing_deg']
            if fit:
                data.update(d=fit.distance, tangent_deg=math.degrees(fit.tangent),
                            inliers=len(fit.points), ratio=fit.ratio, rms=fit.rms, span=fit.span)
            self.diagnostics_pub.publish(String(data=json.dumps(data)))

    def _sync_lap_accounting(self):
        if self.geometry.lap_generation == getattr(self, '_lap_generation_seen', 0):
            return
        self._lap_generation_seen = self.geometry.lap_generation
        p = self.geometry.lap_start_pose
        self._path_samples = []
        self._envelope_published = False
        self.controller.start_xy = (p.x, p.y)
        self.controller.last_xy = (p.x, p.y)
        self.controller.last_yaw = p.yaw
        self.controller.arc_length_m = 0.
        self.controller.yaw_traveled_rad = 0.
        self._sample_path(p.x, p.y)

    def _geometry_validity(self, now):
        obs = self.geometry.observation
        age = now-obs.received if obs else None
        fresh = bool(obs and obs.valid and not obs.collision and 0 <= age <= self.cfg.scan_timeout
                     and 'scan' not in self.input_faults and 'scan_sync' not in self.input_faults)
        heading_age = obs.fit.heading_age+age if obs and obs.fit else None
        heading_valid = bool(fresh and obs.heading_valid and obs.fit
                             and self.geometry.state not in LocalScanGeometry.FROZEN_STATES
                             and (obs.fit.heading_frozen or 0 <= heading_age <= self.cfg.heading_freshness_s))
        return dict(lateral_valid=bool(fresh and obs.lateral_valid), lateral_age=age,
                    heading_valid=heading_valid, heading_age=heading_age, heading_age_s=heading_age,
                    edge_valid=bool(fresh and obs.edge_valid and heading_valid))

    def _geometry_measurements(self, now):
        obs = self.geometry.observation
        validity = self._geometry_validity(now)
        lateral = obs.distance if validity['lateral_valid'] else math.nan
        bearing = math.nan
        if validity['heading_valid'] and self.pose is not None:
            bearing = math.degrees(line_heading(obs.pose.yaw+obs.fit.tangent-self.pose.yaw))
        return float(lateral), bearing

    def _publish_state(self, force=False):
        if self.geometry is None:
            return super()._publish_state(force)
        state = (self.geometry.state if self._paused() or self._armed() or self.geometry.state in ('ABORTED', 'COMPLETED') or self.controller.state == FollowState.FOLLOWING
                 else self.controller.state.value)
        if force or state != getattr(self, '_last_published_state', ''):
            self._last_published_state = state
            self.state_pub.publish(String(data=state))
            self.get_logger().info('Mode48.1 state=' + state)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VehicleGeometryFollowNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node._publish_stop()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0
