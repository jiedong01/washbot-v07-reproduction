#!/usr/bin/env python3
"""Protocol 5 task admission and mode/camera target coordination."""

from dataclasses import dataclass
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8
from washbot_msgs.msg import BaseLinkState, SystemState


@dataclass(frozen=True)
class TaskRequirements:
    mode: int
    camera_target: Optional[int]


@dataclass(frozen=True)
class LinkObservation:
    received_at: float
    communication_ready: bool
    base_state_fresh: bool
    motion_inhibited: bool
    ultrasonic_availability: int
    session_id: int
    boot_id: int
    odom_availability: int
    imu_availability: int


@dataclass(frozen=True)
class SystemObservation:
    received_at: float
    boot_id: int
    session_id_echo: int
    mode: int
    state: int
    camera_target: int
    camera_state: int
    fault_code: int


@dataclass(frozen=True)
class AdmissionResult:
    allowed: bool
    reason: str


TASK_REQUIREMENTS = {
    'idle': TaskRequirements(SystemState.ROBOT_MODE_IDLE, None),
    'mapping': TaskRequirements(
        SystemState.ROBOT_MODE_MANUAL_MAPPING,
        SystemState.CAMERA_TARGET_LEVEL,
    ),
    'navigation': TaskRequirements(
        SystemState.ROBOT_MODE_MANUAL_NAVIGATION,
        None,
    ),
    'auto_navigation': TaskRequirements(
        SystemState.ROBOT_MODE_AUTO_NAVIGATION,
        None,
    ),
    'auto_work': TaskRequirements(
        SystemState.ROBOT_MODE_AUTO_WORK,
        SystemState.CAMERA_TARGET_DOWN,
    ),
}


def evaluate_task_admission(
    requirements: TaskRequirements,
    link: Optional[LinkObservation],
    system: Optional[SystemObservation],
    now: float,
    state_timeout: float,
    require_imu: bool,
    allow_unverified_camera: bool,
) -> AdmissionResult:
    if requirements == TASK_REQUIREMENTS['idle']:
        return AdmissionResult(False, 'task_role_idle')
    if link is None or now - link.received_at > state_timeout:
        return AdmissionResult(False, 'base_link_state_unavailable_or_stale')
    if not link.communication_ready or not link.base_state_fresh:
        return AdmissionResult(False, 'base_communication_not_ready')
    if link.motion_inhibited:
        return AdmissionResult(False, 'motion_gate_inhibited')
    if (
        link.ultrasonic_availability
        != BaseLinkState.AVAILABILITY_AVAILABLE
    ):
        return AdmissionResult(False, 'ultrasonic_unavailable')
    if link.odom_availability != BaseLinkState.AVAILABILITY_AVAILABLE:
        return AdmissionResult(False, 'wheel_odometry_unavailable')
    if require_imu and (
        link.imu_availability != BaseLinkState.AVAILABILITY_AVAILABLE
    ):
        return AdmissionResult(False, 'imu_unavailable')
    if system is None or now - system.received_at > state_timeout:
        return AdmissionResult(False, 'system_state_unavailable_or_stale')
    if system.boot_id != link.boot_id:
        return AdmissionResult(False, 'system_boot_mismatch')
    if system.session_id_echo != link.session_id:
        return AdmissionResult(False, 'system_session_mismatch')
    if system.fault_code != 0:
        return AdmissionResult(False, 'system_fault')
    if system.mode != requirements.mode:
        return AdmissionResult(False, 'robot_mode_not_confirmed')
    if system.state in (
        SystemState.TASK_STATE_PAUSED,
        SystemState.TASK_STATE_ERROR,
        SystemState.TASK_STATE_NOT_IMPLEMENTED,
    ):
        return AdmissionResult(False, 'task_state_not_runnable')
    if requirements.camera_target is not None:
        if system.camera_target != requirements.camera_target:
            return AdmissionResult(False, 'camera_target_not_confirmed')
        accepted_states = {SystemState.CAMERA_STATE_READY}
        if allow_unverified_camera:
            accepted_states.add(SystemState.CAMERA_STATE_ACCEPTED_UNVERIFIED)
        if system.camera_state not in accepted_states:
            return AdmissionResult(False, 'camera_state_not_ready')
    return AdmissionResult(True, 'task_admitted')


class Protocol5TaskCoordinator(Node):
    def __init__(self):
        super().__init__('protocol5_task_coordinator')
        self.declare_parameter('task_role', 'idle')
        self.declare_parameter('base_link_state_topic', '/base/link_state')
        self.declare_parameter('system_state_topic', '/base/system_state')
        self.declare_parameter('mode_command_topic', '/base/mode_command')
        self.declare_parameter('camera_command_topic', '/base/camera_command')
        self.declare_parameter(
            'external_inhibit_topic', '/motion_gate/external_inhibit'
        )
        self.declare_parameter(
            'admission_allowed_topic', '/protocol5/task_admission/allowed'
        )
        self.declare_parameter(
            'admission_reason_topic', '/protocol5/task_admission/reason'
        )
        self.declare_parameter('state_timeout_s', 0.2)
        self.declare_parameter('command_publish_period_s', 1.0)
        self.declare_parameter('require_imu', True)
        self.declare_parameter('allow_unverified_camera', False)

        role = str(self.get_parameter('task_role').value)
        if role not in TASK_REQUIREMENTS:
            raise ValueError(
                'task_role must be idle, mapping, navigation, '
                'auto_navigation or auto_work'
            )
        self.requirements = TASK_REQUIREMENTS[role]
        self.state_timeout = float(
            self.get_parameter('state_timeout_s').value
        )
        self.command_publish_period = float(
            self.get_parameter('command_publish_period_s').value
        )
        if self.state_timeout <= 0.0 or self.command_publish_period <= 0.0:
            raise ValueError('Protocol 5 task timing must be positive')
        if self.state_timeout > 0.20:
            raise ValueError('Protocol 5 state timeout cannot exceed 200 ms')
        self.require_imu = bool(self.get_parameter('require_imu').value)
        self.allow_unverified_camera = bool(
            self.get_parameter('allow_unverified_camera').value
        )

        self.link: Optional[LinkObservation] = None
        self.system: Optional[SystemObservation] = None
        self.last_command_publish = 0.0
        self.last_admission: Optional[AdmissionResult] = None

        self.mode_publisher = self.create_publisher(
            UInt8, str(self.get_parameter('mode_command_topic').value), 10
        )
        self.camera_publisher = self.create_publisher(
            UInt8, str(self.get_parameter('camera_command_topic').value), 10
        )
        self.inhibit_publisher = self.create_publisher(
            Bool, str(self.get_parameter('external_inhibit_topic').value), 10
        )
        self.allowed_publisher = self.create_publisher(
            Bool, str(self.get_parameter('admission_allowed_topic').value), 10
        )
        self.reason_publisher = self.create_publisher(
            String, str(self.get_parameter('admission_reason_topic').value), 10
        )
        self.create_subscription(
            BaseLinkState,
            str(self.get_parameter('base_link_state_topic').value),
            self._link_callback,
            10,
        )
        self.create_subscription(
            SystemState,
            str(self.get_parameter('system_state_topic').value),
            self._system_callback,
            10,
        )
        self.create_timer(0.1, self._timer_callback)

    def _link_callback(self, message: BaseLinkState) -> None:
        self.link = LinkObservation(
            received_at=time.monotonic(),
            communication_ready=bool(message.communication_ready),
            base_state_fresh=bool(message.base_state_fresh),
            motion_inhibited=bool(message.motion_inhibited),
            ultrasonic_availability=int(message.ultrasonic_availability),
            session_id=int(message.session_id),
            boot_id=int(message.boot_id),
            odom_availability=int(message.odom_availability),
            imu_availability=int(message.imu_availability),
        )

    def _system_callback(self, message: SystemState) -> None:
        self.system = SystemObservation(
            received_at=time.monotonic(),
            boot_id=int(message.boot_id),
            session_id_echo=int(message.session_id_echo),
            mode=int(message.mode),
            state=int(message.state),
            camera_target=int(message.camera_target),
            camera_state=int(message.camera_state),
            fault_code=int(message.fault_code),
        )

    def _publish_targets(self, now: float) -> None:
        if now - self.last_command_publish < self.command_publish_period:
            return
        mode_message = UInt8()
        mode_message.data = self.requirements.mode
        self.mode_publisher.publish(mode_message)
        if self.requirements.camera_target is not None:
            camera_message = UInt8()
            camera_message.data = self.requirements.camera_target
            self.camera_publisher.publish(camera_message)
        self.last_command_publish = now

    def _timer_callback(self) -> None:
        now = time.monotonic()
        self._publish_targets(now)
        admission = evaluate_task_admission(
            self.requirements,
            self.link,
            self.system,
            now,
            self.state_timeout,
            self.require_imu,
            self.allow_unverified_camera,
        )
        inhibit_message = Bool()
        inhibit_message.data = not admission.allowed
        self.inhibit_publisher.publish(inhibit_message)
        allowed_message = Bool()
        allowed_message.data = admission.allowed
        self.allowed_publisher.publish(allowed_message)
        reason_message = String()
        reason_message.data = admission.reason
        self.reason_publisher.publish(reason_message)
        if admission != self.last_admission:
            log = self.get_logger().info if admission.allowed else (
                self.get_logger().warning
            )
            log(f'Protocol 5 task admission: {admission.reason}')
            self.last_admission = admission


def main(args=None):
    rclpy.init(args=args)
    node = Protocol5TaskCoordinator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
