"""ROS adapter for the P6 manual workflow.

This adapter owns no UDP socket. It publishes exactly the sequence supplied by
the page controller and never refreshes the controller's input timestamp.
"""
from collections import deque
import math
import threading
import time

from .manual_p6_control import P6View
from .manual_p6_diagnostics import P6ReadinessError, stop_transaction

WORKFLOW = 'washbot.phase1.manual.v1'
STOP_OP = '5'
STOP_EVENTS = ('5', '6')


def _age_ms(now, observed):
    return (now - observed) / 1_000_000 if observed else None


def _identity(message):
    return (int(message.handle), int(message.boot_id), int(message.session_id))


def _id_fields(identity):
    return dict(zip(('handle', 'boot_id', 'p6_session_id'), identity)) if identity else None


class P6RosBridge:
    def __init__(self, node, *, feedback_timeout_s):
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        from washbot_msgs.msg import P6MotionIntent, P6MotionState, P6SessionState
        from washbot_msgs.srv import P6Session

        self.node, self._Intent, self._Session = node, P6MotionIntent, P6Session
        self._feedback_age_ns = round(feedback_timeout_s * 1_000_000_000)
        self._lock = threading.RLock()
        self._session = self._motion = self._odom = self._imu = None
        self._session_at = self._motion_at = self._odom_at = self._imu_at = 0
        self._events = deque(maxlen=600)
        self._event_dropped = 0
        self._stop_evidence = deque(maxlen=96)
        self._stop_intents = deque(maxlen=16)
        self._motion_publishes = deque(maxlen=32)
        self._release_requested_ns = None
        self._last_view = None
        self._last_healthy_link = None
        self._imu_metadata = None
        self._link_evidence = None
        self._future = self._release_future = None
        self.handle = 0
        self._opening_boot = self._opening_session = 0
        self._writer_gid = None
        self.failure = ''
        self._released = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.pub = node.create_publisher(P6MotionIntent, 'base/p6/v1/motion_intent', 10)
        self.client = node.create_client(P6Session, 'base/p6/v1/session')
        node.create_subscription(P6SessionState, 'base/p6/v1/session_state',
                                 self._on_session, qos)
        node.create_subscription(P6MotionState, 'base/p6/v1/motion_state',
                                 self._on_motion, qos)
        node.create_subscription(Odometry, 'wheel/odom', self._on_odom, 10)
        node.create_subscription(Imu, 'imu/data', self._on_imu, 10)
        node.create_subscription(DiagnosticArray, 'base/p6/v1/diagnostics',
                                 self._on_diagnostic, 100)
        stop_qos = QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(DiagnosticArray, 'base/p6/v1/stop_diagnostics',
                                 self._on_diagnostic, stop_qos)

    def _on_session(self, message):
        with self._lock:
            self._session, self._session_at = message, time.monotonic_ns()
            if (message.api_version == 1 and message.boot_id and message.host_rx_monotonic_ns
                    and message.health_flags & 6 == 6 and not message.health_flags & 16
                    and self._fresh(self._session_at, message.host_rx_monotonic_ns)):
                self._last_healthy_link = (_identity(message), message.host_rx_monotonic_ns)

    def _on_motion(self, message):
        with self._lock:
            self._motion, self._motion_at = message, time.monotonic_ns()

    def _on_odom(self, message):
        with self._lock:
            self._odom, self._odom_at = message, time.monotonic_ns()

    def _on_imu(self, message):
        with self._lock:
            self._imu, self._imu_at = message, time.monotonic_ns()

    def _on_diagnostic(self, array):
        with self._lock:
            for item in array.status:
                if item.name == 'washbot_p6/link_evidence':
                    self._link_evidence = ({pair.key: pair.value for pair in item.values},
                                           time.monotonic_ns())
                    continue
                if item.name not in ('washbot_p6/event', 'washbot_p6/control_result',
                                     'washbot_p6/input_sequence', 'washbot_p6/input_rejected', 'washbot_p6/evidence',
                                     'washbot_p6/stop_transport', 'washbot_p6/imu_metadata'):
                    continue
                values = {pair.key: pair.value for pair in item.values}
                if item.name == 'washbot_p6/imu_metadata':
                    if all(values.get(key, '').isdigit()
                           for key in ('reference_epoch', 'flags', 'host_rx_monotonic_ns')):
                        self._imu_metadata = values
                    continue
                if item.name == 'washbot_p6/stop_transport':
                    self._record_diagnostic(item, values, stop=True)
                    continue
                # Only retain this handle or current boot/session when present.
                try:
                    if values.get('handle') and int(values['handle']) != self.handle:
                        continue
                    session = self._session
                    if values.get('boot_id') and (session is None
                            or int(values['boot_id']) != session.boot_id):
                        continue
                    if values.get('session_id') and (session is None
                            or int(values['session_id']) != session.session_id):
                        continue
                except (ValueError, TypeError):
                    continue
                self._record_diagnostic(item, values, stop=(
                    item.name == 'washbot_p6/event' and values.get('event') in STOP_EVENTS
                    or item.name == 'washbot_p6/control_result' and values.get('operation') == STOP_OP))

    def _record_diagnostic(self, item, values, *, stop=False):
        record = {'name': item.name, 'message': item.message,
                  'values': values, 'host_observed_ns': time.monotonic_ns()}
        if len(self._events) == self._events.maxlen:
            self._event_dropped += 1
        self._events.append(record)
        if stop:
            self._stop_evidence.append(record)

    def drain_events(self):
        with self._lock:
            events, dropped = list(self._events), self._event_dropped
            self._events.clear()
            self._event_dropped = 0
            return events, dropped

    def _unique_writer(self):
        info = self.node.get_publishers_info_by_topic(self.pub.topic_name)
        if len(info) != 1:
            if len(info) > 1:
                self.failure = 'ownership_conflict'
            return False
        gid = bytes(info[0].endpoint_gid)
        if self._writer_gid is None:
            self._writer_gid = gid
        elif gid != self._writer_gid:
            self.failure = 'ownership_conflict'
            return False
        return self.pub.get_subscription_count() >= 1

    def _fresh(self, now, observed):
        return 0 <= now - observed < self._feedback_age_ns

    def _link_failure(self, s, received_ns, now_ns, *, initial=False, allow_blocked=False):
        if s is None:
            return 'session_snapshot_missing'
        if s.api_version != 1 or not s.boot_id or not s.host_rx_monotonic_ns:
            return 'link_reference_invalid'
        flags = int(s.health_flags)
        required = 7 if initial else 6
        if (flags & required) != required or flags & 16 or (not allow_blocked and flags & 8):
            return 'link_unhealthy'
        if not self._fresh(now_ns, s.host_rx_monotonic_ns):
            return 'feedback_stale' if now_ns >= s.host_rx_monotonic_ns else 'link_clock_mismatch'
        if not self._fresh(now_ns, received_ns):
            return 'session_snapshot_stale' if now_ns >= received_ns else 'session_clock_mismatch'
        return None

    def _motion_failure(self, motion, identity, now_ns, received_ns):
        if motion is None:
            return 'motion_snapshot_missing'
        if _identity(motion) != identity:
            if motion.boot_id != identity[1]:
                return 'boot_changed'
            return 'session_mismatch'
        if motion.api_version != 1:
            return 'motion_snapshot_invalid'
        if not self._fresh(now_ns, received_ns):
            return 'motion_snapshot_stale' if now_ns >= received_ns else 'motion_clock_mismatch'
        return None

    def _link_healthy(self, *args, **kwargs):
        return self._link_failure(*args, **kwargs) is None

    @property
    def open_requested(self):
        return self._future is not None

    @property
    def acquired_identity(self):
        if not self.handle:
            return None
        return (self.handle, self._opening_boot, self._opening_session)

    def initialize_step(self):
        if self.failure:
            raise RuntimeError(self.failure)
        with self._lock:
            now = time.monotonic_ns()
            session, received = self._session, self._session_at
        if self._future is None:
            if (not self.client.service_is_ready() or not self._unique_writer()
                    or session is None or session.state != session.INACTIVE
                    or not self._link_healthy(session, received, now, initial=True)):
                return False
            request = self._Session.Request()
            request.api_version = request.API_VERSION
            request.operation = request.ACQUIRE
            request.workflow_id = WORKFLOW
            request.handle = 0
            self._future = self.client.call_async(request)
            return False
        if not self._future.done():
            return False
        if not self.handle:
            response = self._future.result()
            if (response is None or response.status not in (response.OPENING, response.ACTIVE)
                    or not response.handle):
                raise P6ReadinessError('p6_acquire_rejected', 'P6 acquire rejected: ' +
                                       (response.reason if response else 'no response'))
            self.handle = int(response.handle)
            self._opening_boot, self._opening_session = int(response.boot_id), int(response.session_id)
        view = self.view()
        if view.identity and (self._opening_boot and view.identity[1] != self._opening_boot
                              or self._opening_session and view.identity[2] != self._opening_session):
            raise P6ReadinessError('identity_changed', 'P6 identity changed during OPEN')
        return bool(view.identity and view.active and view.healthy and view.stopped_link
                    and view.reason == 'active' and view.motion_phase == 1
                    and view.stop_state != 4 and self._unique_writer())

    def view(self):
        with self._lock:
            now = time.monotonic_ns()
            session, sat = self._session, self._session_at
            motion, mat = self._motion, self._motion_at
            odom, oat = self._odom, self._odom_at
            imu, iat = self._imu, self._imu_at
            link_failure = self._link_failure(session, sat, now, allow_blocked=True)
            identity = _identity(session) if session is not None else None
            motion_failure = self._motion_failure(motion, identity, now, mat) if identity else None
            # Diagnostic callbacks may run again before the consumer logs this view.
            self._last_view = (now, session, sat, motion, mat, identity, link_failure, motion_failure,
                               self._imu_metadata, self._last_healthy_link, self._link_evidence)
        if session is None:
            return P6View(None, False, False, 'waiting_for_session', 0, 0, 0, 0, False, 0, observed_ns=now)
        valid_identity = bool(self.handle and identity[0] == self.handle and identity[1] and identity[2])
        motion_match = motion_failure is None
        feedback_valid = link_failure is None and motion_match
        blocked = bool(session.health_flags & 8)
        fault = bool(session.health_flags & 16)
        healthy = feedback_valid and not blocked
        vx = wz = heading = None
        if odom is not None and 0 <= now - oat < 1_000_000_000:
            candidate = (odom.twist.twist.linear.x, odom.twist.twist.angular.z)
            if all(math.isfinite(x) for x in candidate):
                vx, wz = candidate
        if imu is not None and 0 <= now - iat < 1_000_000_000 and imu.orientation_covariance[0] >= 0:
            q = imu.orientation
            if all(math.isfinite(x) for x in (q.x, q.y, q.z, q.w)):
                heading = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                     1 - 2 * (q.y * q.y + q.z * q.z))
        active = bool(valid_identity and session.state == session.ACTIVE)
        m = motion if motion_match else None
        return P6View(
            identity if valid_identity else None, active, bool(healthy), session.reason,
            int(m.stop_request_id) if m else 0, int(m.stop_state) if m else 0,
            int(m.request_id) if m else 0, int(m.direction) if m else 0,
            bool(session.health_flags & 1), int(m.phase) if m else 0,
            int(m.action_id) if m else 0, int(m.revision) if m else 0,
            int(m.target) if m and m.request_id else None,
            int(m.progress) if m and m.progress_valid else None,
            int(m.unit) if m else 0, vx, wz, heading, m.reason if m else '',
            bool(feedback_valid), blocked, fault, now)

    def publish(self, sequence, direction, issued_ns, valid_ms):
        if not self.handle:
            raise RuntimeError('P6 session has no handle')
        message = self._Intent()
        message.api_version = message.API_VERSION
        message.handle = self.handle
        message.input_seq = sequence
        message.direction = direction
        message.issued_monotonic_ns = issued_ns
        message.valid_ms = valid_ms
        if direction == 0:
            intent = {'input_seq': sequence, 'handle': self.handle,
                      'published_monotonic_ns': None, 'created_monotonic_ns': time.monotonic_ns()}
            with self._lock:
                self._stop_intents.append(intent)
            try:
                self.pub.publish(message)
            except Exception:
                with self._lock:
                    intent['publish_failed'] = True
                raise
            with self._lock:
                intent['published_monotonic_ns'] = time.monotonic_ns()
        else:
            self.pub.publish(message)
            with self._lock:
                self._motion_publishes.append({
                    'input_seq': sequence, 'issued_monotonic_ns': issued_ns,
                    'published_monotonic_ns': time.monotonic_ns(), 'valid_ms': valid_ms,
                })

    def recent_motion_publishes(self):
        with self._lock:
            return list(self._motion_publishes)

    def timeout_stop_request(self, sequence, identity, started_ns):
        """Return only a uniquely bound owner transaction from this STOP intent."""
        handle, boot, session = map(str, identity)
        matches = set()
        with self._lock:
            for row in self._stop_evidence:
                values = row['values']
                if (values.get('stage') != 'intent_bound' or values.get('handle') != handle
                        or values.get('boot_id') != boot or values.get('session_id') != session
                        or values.get('input_seq') != str(sequence)):
                    continue
                try:
                    request = int(values.get('request_id', ''))
                    observed = int(values.get('observed_monotonic_ns', ''))
                except ValueError:
                    continue
                if request > 0 and observed >= started_ns:
                    matches.add(request)
        return next(iter(matches)) if len(matches) == 1 else None

    def feedback_evidence(self, expected, *, initial=False):
        snapshot = self._last_view
        if snapshot is None:
            return {}
        (now, session, sat, motion, mat, identity, link_failure, motion_failure,
         metadata, last_link, owner_link) = snapshot
        if initial:
            link_failure = self._link_failure(session, sat, now, initial=True)
        failures = [f for f in (link_failure, motion_failure) if f]
        if identity and expected and identity != expected:
            failures.insert(0, 'boot_changed' if identity[1] != expected[1] else 'session_mismatch')
        raw_link = None
        if owner_link and self._fresh(now, owner_link[1]):
            values = owner_link[0]
            if identity and (values.get('boot_id'), values.get('session_id')) == tuple(map(str, identity[1:])):
                raw_link = values
        if last_link and last_link[0] != identity:
            last_link = None
        last_healthy_age = _age_ms(now, last_link[1]) if last_link else None
        if link_failure == 'link_reference_invalid' and last_healthy_age is not None and last_healthy_age >= self._feedback_age_ns / 1_000_000:
            failures.append('last_healthy_link_stale')
        if link_failure == 'link_reference_invalid' and raw_link and raw_link.get('link_withheld_reason'):
            failures.append(raw_link['link_withheld_reason'])
        if metadata and (not identity or metadata.get('boot_id') != str(identity[1])):
            metadata = None
        return {
            'failed_checks': list(dict.fromkeys(failures)), 'sample_monotonic_ns': now,
            'link_healthy': link_failure is None and not bool(session.health_flags & 8),
            'link_feedback_valid': link_failure is None,
            'session_snapshot': _id_fields(identity),
            'motion_snapshot': _id_fields(_identity(motion)) if motion is not None else None,
            'identity_matches': identity == expected if identity and expected else None,
            'motion_identity_matches': _identity(motion) == identity if motion is not None and identity else None,
            'feedback_age_ms': (_age_ms(now, session.host_rx_monotonic_ns)
                                if session is not None and session.host_rx_monotonic_ns else last_healthy_age),
            'session_received_monotonic_ns': sat or None,
            'motion_received_monotonic_ns': mat or None,
            'link_mcu_stamp_ms': (getattr(session, 'mcu_stamp_ms', None) if session is not None else None),
            'link_received_monotonic_ns': (session.host_rx_monotonic_ns or None if session is not None else None),
            'motion_mcu_progress_ms': (getattr(motion, 'mcu_progress_ms', None) if motion is not None else None),
            'motion_mcu_received_monotonic_ns': (
                getattr(motion, 'host_rx_monotonic_ns', None) or None if motion is not None else None),
            'link_feedback_valid_bits': (int(session.health_flags) & 6 if session is not None else None),
            'mcu_link_observation': raw_link or 'UNKNOWN',
            'mcu_link_age_ms': (
                _age_ms(now, int(raw_link['last_link_rx_monotonic_ns']))
                if raw_link and raw_link.get('last_link_rx_monotonic_ns', '').isdigit() else None),
            'last_healthy_link_age_ms': last_healthy_age,
            'last_healthy_link_monotonic_ns': last_link[1] if last_link else None,
            'session_snapshot_age_ms': _age_ms(now, sat),
            'motion_snapshot_age_ms': _age_ms(now, mat),
            'feedback_threshold_ms': self._feedback_age_ns / 1_000_000,
            'health_flags': int(session.health_flags) if session is not None else None,
            'link_required_mask': 7 if initial else 6,
            'link_blocked': bool(session.health_flags & 8) if session is not None else None,
            'link_fault': bool(session.health_flags & 16) if session is not None else None,
            'owner_session_state': int(session.state) if session is not None else None,
            'owner_session_reason': session.reason if session is not None else None,
            'motion_phase': int(motion.phase) if motion is not None else None,
            'owner_stop_state': int(motion.stop_state) if motion is not None else None,
            'owner_stop_pending': motion.stop_state == 2 if motion is not None else None,
            'owner_stop_request_id': (int(motion.stop_request_id) or None) if motion is not None else None,
            'motion_reason': motion.reason if motion is not None else None,
            'motion_progress_valid': bool(motion.progress_valid) if motion is not None else None,
            'action_id': (int(motion.action_id) or None) if motion is not None else None,
            'action_revision': (int(motion.revision) or None) if motion is not None else None,
            'imu_reference_epoch': int(metadata['reference_epoch']) if metadata else None,
            'imu_valid_flags': int(metadata['flags']) if metadata else None,
            'imu_reference_latched_invalid': (metadata.get('reference_latched_invalid') == 'true'
                                              if metadata and 'reference_latched_invalid' in metadata else None),
            'imu_reference_monotonic_ns': int(metadata['host_rx_monotonic_ns']) if metadata else None,
        }

    def stop_evidence(self, controller, ending_ns):
        with self._lock:
            observations = tuple(self._stop_evidence)
            intents = tuple(dict(row) for row in self._stop_intents)
        return stop_transaction(controller, ending_ns, intents, observations,
                                release_requested_ns=self._release_requested_ns)

    def check(self):
        if self.handle and not self._unique_writer() and not self.failure:
            self.failure = 'ownership_conflict'
        return self.failure

    def begin_release(self):
        if not self.handle or self._release_future is not None:
            return
        request = self._Session.Request()
        request.api_version = request.API_VERSION
        request.operation = request.RELEASE
        request.workflow_id = WORKFLOW
        request.handle = self.handle
        self._release_requested_ns = time.monotonic_ns()
        self._release_future = self.client.call_async(request)

    def release_step(self):
        if not self.handle:
            return 'not_acquired'
        if self._released:
            return 'released'
        if self._release_future is None or not self._release_future.done():
            return 'pending'
        response = self._release_future.result()
        if response is None or response.status != response.CLOSING or response.handle != self.handle:
            return 'unknown'
        with self._lock:
            session = self._session
        if session is None:
            return 'pending'
        if session.state == session.INVALIDATED or session.reason == 'release_outcome_unknown':
            return 'unknown'
        if session.state == session.INACTIVE and session.reason == 'release_complete':
            self._released = True
            return 'released'
        return 'pending'

