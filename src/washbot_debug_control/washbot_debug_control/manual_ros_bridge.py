"""ROS transport adapter for a P5 manual session.

This adapter does not decide browser input or grant motion permission. It binds
commands to the driver's current identity and one ROS publisher, and translates
only driver-checked feedback into the session's telemetry contract.
"""
from functools import wraps
import math
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import UInt8, UInt64
from washbot_msgs.msg import (AbsoluteHeadingCommand, AbsoluteHeadingStopReceipt,
                              BaseLinkState, BaseState, SystemState)

from .manual_command_relay import ManualCommandRelay
from .manual_heading_inputs import HEADING, STOP, ManualDecision
from .manual_ros_telemetry import ManualTelemetry
from .manual_stop_confirmation import BaseStopSample
from .manual_stop_receipt import StopReceipt


def _synchronized(method):
    @wraps(method)
    def locked(self, *args, **kwargs):
        with self._lock:
            return method(self, *args, **kwargs)
    return locked


class OwnershipConflict(RuntimeError):
    reason = 'ownership_conflict'


class ManualRosBridge:
    def __init__(self, node, values, *, stop_timeout_s, clock=time.monotonic, topics=None):
        self._lock = threading.RLock()
        self.node, self.values, self._clock = node, values, clock
        self.topics = {'command': '/base/heading_command', 'receipt': '/base/heading_stop_receipt',
                       'mode': '/base/mode_command', 'rearm': '/base/communication_rearm_ack',
                       'link': '/base/link_state', 'base': '/base/state',
                       'system': '/base/system_state', 'imu': '/imu/data',
                       'diagnostics': '/diagnostics'}
        if topics is not None:
            if not isinstance(topics, dict) or set(topics) - set(self.topics):
                raise ValueError('invalid manual ROS topics')
            self.topics.update(topics)
        if any(not isinstance(name, str) or not name.startswith('/') or len(name) < 2
               for name in self.topics.values()):
            raise ValueError('manual ROS topics must be absolute')
        state = values['state_timeout_ms'] / 1000.
        system = values['system_state_timeout_ms'] / 1000.
        imu = values['imu_stale_threshold_ms'] / 1000.
        self.telemetry = ManualTelemetry(state_timeout_s=state,
                                          system_timeout_s=system, imu_timeout_s=imu)
        self._timeout = stop_timeout_s
        self._feedback_timeout = min(state, imu)
        self._wire_valid = values['valid_ms']
        self._cmd_timeout = values['cmd_timeout_ms']
        if (type(self._wire_valid) is not int or type(self._cmd_timeout) is not int
                or not 50 <= self._wire_valid <= 300
                or self._cmd_timeout < self._wire_valid + 20):
            raise ValueError('driver command lease cannot support heading relay')
        self._request_valid = min(300, self._cmd_timeout, max(150, self._wire_valid + 40))
        self._command = node.create_publisher(AbsoluteHeadingCommand, self.topics['command'], 20)
        self._mode = node.create_publisher(UInt8, self.topics['mode'], 10)
        self._rearm = node.create_publisher(UInt64, self.topics['rearm'], 10)
        self._subscriptions = [
            node.create_subscription(BaseLinkState, self.topics['link'], self.on_link, 20),
            node.create_subscription(BaseState, self.topics['base'], self.on_base, 20),
            node.create_subscription(SystemState, self.topics['system'], self.on_system, 20),
            node.create_subscription(Imu, self.topics['imu'], self.on_imu, qos_profile_sensor_data),
            node.create_subscription(DiagnosticArray, self.topics['diagnostics'], self.on_diagnostics, 20),
            node.create_subscription(AbsoluteHeadingStopReceipt, self.topics['receipt'],
                                     self.on_receipt, 20),
        ]
        self._relay = None
        self._gid = None
        self._mode_sent_at = None
        self._mode_sent_ros_ns = None
        self._mode_boot = None
        self._rearmed = set()
        self._initialized = False
        self.failure = ''

    def _ros_ns(self):
        return self.node.get_clock().now().nanoseconds

    def _publisher_gid(self, *, allow_conflict_for_stop=False):
        writers = self.node.get_publishers_info_by_topic(self.topics['command'])
        if len(writers) > 1:
            if not allow_conflict_for_stop or self._gid is None:
                raise OwnershipConflict('heading publisher ownership conflict')
            writers = [writer for writer in writers if bytes(writer.endpoint_gid) == self._gid]
            if len(writers) != 1:
                raise OwnershipConflict('heading publisher ownership conflict')
        if not writers:
            return None
        writer = writers[0]
        if (writer.node_name != self.node.get_name()
                or writer.node_namespace != self.node.get_namespace()):
            raise OwnershipConflict('heading publisher ownership conflict')
        gid = bytes(writer.endpoint_gid)
        if len(gid) != 24 or not any(gid):
            raise RuntimeError('heading publisher GID unavailable')
        if self._gid is not None and gid != self._gid:
            raise OwnershipConflict('heading publisher ownership changed')
        return gid

    @_synchronized
    def on_link(self, message):
        accepted = self.telemetry.on_link(message, self._clock(), self._ros_ns())
        if self.telemetry.failure:
            self.failure = self.telemetry.failure
        elif accepted and self._initialized and message.reason == 'heading_input_latched_stop':
            self.failure = 'heading_input_latched_stop'

    @_synchronized
    def on_system(self, message):
        self.telemetry.on_system(message, self._clock())

    @_synchronized
    def on_imu(self, message):
        self.telemetry.on_imu(message, self._clock(), self._ros_ns())

    @_synchronized
    def on_base(self, message):
        now = self._clock()
        if not self.telemetry.on_base(message, now, self._ros_ns()):
            return
        if self._relay is not None:
            sample = BaseStopSample((message.boot_id, message.session_id_echo,
                                     self._relay.identity[2]), message.frame_seq,
                message.cmd_seq_echo, message.control_mode, message.vx_actual_mm_s,
                message.wz_actual_mrad_s, now)
            result = self._relay.observe(now, sample)
            if result not in ('waiting', 'confirmed'):
                self.failure = result

    @_synchronized
    def on_receipt(self, message):
        if self._relay is None:
            return
        row = StopReceipt((message.boot_id, message.session_id, message.command_generation),
                          message.command_sequence, message.wire_sequence, bytes(message.publisher_gid))
        self._relay.accept(row, self._clock())

    @_synchronized
    def on_diagnostics(self, array):
        rows = {status.name: {item.key: item.value for item in status.values}
                for status in array.status}
        gate = rows.get('washbot_base_driver/protocol5/communication', {})
        mode = rows.get('washbot_base_driver/protocol5/mode_camera_echo', {})
        try:
            identity = tuple(int(gate[key]) for key in
                             ('boot_id', 'session_id', 'protocol5_command_generation'))
        except (KeyError, ValueError):
            self.telemetry.revoke_mode()
            return
        stamp = array.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        now_ros_ns = self._ros_ns()
        valid = (self._mode_sent_at is not None and self._clock() >= self._mode_sent_at
                 and self._mode_sent_ros_ns is not None and stamp_ns >= self._mode_sent_ros_ns
                 and -20_000_000 <= now_ros_ns - stamp_ns < 2_000_000_000
                 and identity == self.telemetry.identity and gate.get('motion_allowed') == 'true'
                 and gate.get('fresh_twist_required') == 'false'
                 and gate.get('communication_rearm_required') == 'false'
                 and mode.get('mode_has_request') == 'true' and mode.get('mode_requested') == '1'
                 and mode.get('mode_actual') == '1' and mode.get('mode_echo_matches') == 'true'
                 and mode.get('mode_acknowledged') == 'true'
                 and mode.get('mode_causally_confirmed') == 'true'
                 and mode.get('mode_command_session') == str(identity[1]))
        if valid:
            self.telemetry.set_mode_confirmed(identity, self._clock())
        else:
            self.telemetry.revoke_mode()

    def _send(self, outgoing):
        message = AbsoluteHeadingCommand()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.mode = message.MODE_STOP if outgoing.mode == STOP else message.MODE_HEADING
        message.reference = message.REFERENCE_IMU_POWER_ON
        message.linear_velocity_mps = outgoing.vx
        message.target_heading_rad = outgoing.heading
        message.boot_id, message.session_id, message.command_generation = outgoing.identity
        message.sequence, message.valid_ms = outgoing.sequence, outgoing.valid_ms
        self._command.publish(message)

    def _new_relay(self, gid):
        self._gid = gid
        self._relay = ManualCommandRelay(identity=self.telemetry.identity, publisher_gid=gid,
            valid_ms=self._request_valid, stop_timeout_s=self._timeout,
            feedback_timeout_s=self._feedback_timeout,
            required_frames=self.values['stopped_confirm_frames'],
            linear_threshold_mm_s=round(self.values['stopped_linear_threshold'] * 1000),
            angular_threshold_mrad_s=round(self.values['stopped_angular_threshold'] * 1000))

    @_synchronized
    def send_decision(self, decision):
        if decision.mode == HEADING and (
                not self._initialized or self.failure or self.feedback() is None):
            raise RuntimeError('manual feedback is not ready for heading control')
        # A competing writer terminates control, but must not prevent this
        # owner from attempting its explicit STOP while the driver lease expires.
        gid = self._publisher_gid(allow_conflict_for_stop=decision.mode == STOP)
        if self._relay is None or gid != self._gid or self.telemetry.identity != self._relay.identity:
            raise RuntimeError('manual command ownership or identity unavailable')
        base = self.telemetry.latest_base
        if base is None:
            raise RuntimeError('manual command has no current base feedback')
        return self._relay.publish(decision, baseline_wire_sequence=base.cmd_seq_echo,
                                   now=self._clock(), sink=self._send)

    @_synchronized
    def attempt_emergency_stop(self):
        """Publish one best-effort STOP; this does not confirm physical stopping."""
        if self._relay is None or self._gid is None:
            return False
        if self._publisher_gid(allow_conflict_for_stop=True) != self._gid:
            return False
        self._relay.publish_emergency_stop(now=self._clock(), sink=self._send)
        return True

    def stop_and_confirm(self, executor, timeout_s):
        """Attempt a new correlated STOP and report only fresh confirmed feedback."""
        with self._lock:
            if self._relay is None or timeout_s <= 0:
                return False
            epoch = self._relay.next_stop_epoch
        deadline = self._clock() + timeout_s
        next_send = 0.
        try:
            while self._clock() < deadline:
                if self._clock() >= next_send:
                    self.send_decision(ManualDecision(STOP, 0., None, 'stopping', epoch))
                    next_send = self._clock() + .05
                executor.spin_once(timeout_sec=.02)
                feedback = self.feedback()
                if feedback is not None and feedback.stopped_epoch == epoch:
                    return True
        except Exception as error:
            with self._lock:
                self.failure = 'stop_send_failed:' + type(error).__name__
            try:
                self.attempt_emergency_stop()
            except Exception as stop_error:
                with self._lock:
                    self.failure += ';emergency_stop_failed:' + type(stop_error).__name__
        return False

    @_synchronized
    def initialize_step(self):
        if self.failure:
            raise RuntimeError(self.failure)
        gid = self._publisher_gid()
        now = self._clock()
        if gid is None or not self.telemetry.has_fresh_context(now):
            return False
        link, system = self.telemetry.latest_link, self.telemetry.latest_system
        if self._mode_boot is not None and self.telemetry.identity[0] != self._mode_boot:
            raise RuntimeError('identity_changed')
        if system.fault_code:
            raise RuntimeError('MCU reported fault')
        pending = (BaseLinkState.MOTION_INHIBIT_COMMUNICATION_REARM_REQUIRED |
                   BaseLinkState.MOTION_INHIBIT_MODE_TRANSITION)
        # A new process may only try its own STOP to release an abandoned,
        # latched owner; the driver independently verifies disappearance,
        # current identity, quiet time and fresh stopped feedback.
        latched = link.reason == 'heading_input_latched_stop'
        reasons = link.motion_inhibit_reasons
        if latched:
            reasons &= ~BaseLinkState.MOTION_INHIBIT_LEGACY
        if (not link.transport_connected or not link.communication_ready or not link.base_state_fresh
                or not link.ultrasonic_state_fresh or link.odom_availability != 1
                or link.ultrasonic_availability != 1 or link.imu_availability != 1
                or reasons & ~pending):
            return False
        if self._mode_sent_at is None:
            if self._mode.get_subscription_count() != 1:
                return False
            request = UInt8(); request.data = 1
            self._mode_sent_ros_ns = self._ros_ns()
            self._mode.publish(request)
            self._mode_sent_at, self._mode_boot = now, self.telemetry.identity[0]
            return False
        if system.mode != 1 or system.state != 2:
            return False
        if link.communication_rearm_required:
            if reasons != BaseLinkState.MOTION_INHIBIT_COMMUNICATION_REARM_REQUIRED:
                return False
            if self.telemetry.identity not in self._rearmed:
                request = UInt64(); request.data = link.command_generation
                self._rearm.publish(request)
                self._rearmed.add(self.telemetry.identity)
            return False
        if (link.motion_inhibited or link.motion_inhibit_reasons) and not latched:
            return False
        if reasons:
            return False
        if self._relay is not None and self._relay.identity != self.telemetry.identity:
            self._relay = None
        if self._relay is None:
            self._new_relay(gid)
        self.send_decision(ManualDecision(STOP, 0., None, 'initializing', 0))
        if self._relay.stopped_epoch != 0 or self.feedback() is None:
            return False
        self.telemetry.lock_identity()
        self._initialized = True
        return True

    @_synchronized
    def feedback(self):
        stopped = self._relay.stopped_epoch if self._relay is not None else None
        return self.telemetry.feedback(self._clock(), stopped)
