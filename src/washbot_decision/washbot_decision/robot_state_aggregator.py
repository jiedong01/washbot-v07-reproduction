"""Aggregate existing status sources into washbot_msgs/RobotState.

This node only forwards/normalizes facts for App consumption. It must not
publish cmd_vel, cancel Nav2, or re-implement motion_gate / P5 admission.

TEMPORARY: localized is currently mirrored from /localization_health when
present. Replace with formal localization health once available.
"""

from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from washbot_msgs.msg import BaseLinkState, BaseState, RobotState, TaskState


class RobotStateAggregator(Node):
    def __init__(self) -> None:
        super().__init__('robot_state_aggregator')
        self.declare_parameter('publish_rate_hz', 10.0)
        self.declare_parameter('task_state_topic', '/task/state')
        self.declare_parameter('motion_gate_allow_topic', '/motion_gate/allow_motion')
        self.declare_parameter('base_state_topic', '/base/state')
        self.declare_parameter('link_state_topic', '/base/link_state')
        self.declare_parameter('localization_health_topic', '/localization_health')
        self.declare_parameter('mapping_state_topic', '/workbay_mapping/state')
        self.declare_parameter('patrol_state_topic', '/wash_patrol/state')

        self.task = TaskState()
        self.task.state = TaskState.IDLE
        self.task.stage = '空闲'
        self.motion_allowed: Optional[bool] = None
        self.communication_ready: Optional[bool] = None
        # TEMPORARY strategy: Bool from /localization_health.
        self.localized: Optional[bool] = None
        self.battery_voltage = 0.0
        self.battery_validity = RobotState.VALIDITY_UNAVAILABLE
        self.safety_state = 0
        self.safety_validity = RobotState.VALIDITY_UNAVAILABLE
        self.fault_flags = 0
        self.fault_validity = RobotState.VALIDITY_UNAVAILABLE
        self.mapping_state = ''
        self.patrol_state = ''

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub = self.create_publisher(RobotState, '/robot/state', 10)
        self.create_subscription(
            TaskState,
            str(self.get_parameter('task_state_topic').value),
            self._on_task,
            latched,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('motion_gate_allow_topic').value),
            self._on_motion_allowed,
            10,
        )
        self.create_subscription(
            BaseState,
            str(self.get_parameter('base_state_topic').value),
            self._on_base_state,
            10,
        )
        self.create_subscription(
            BaseLinkState,
            str(self.get_parameter('link_state_topic').value),
            self._on_link_state,
            10,
        )
        self.create_subscription(
            Bool,
            str(self.get_parameter('localization_health_topic').value),
            self._on_localization,
            10,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('mapping_state_topic').value),
            self._on_mapping_state,
            latched,
        )
        self.create_subscription(
            String,
            str(self.get_parameter('patrol_state_topic').value),
            self._on_patrol_state,
            latched,
        )
        rate = float(self.get_parameter('publish_rate_hz').value)
        period = 1.0 / max(0.1, rate)
        self.create_timer(period, self._publish)
        self.get_logger().info(
            'robot_state_aggregator ready; localized uses temporary '
            '/localization_health mirror'
        )

    def _on_task(self, message: TaskState) -> None:
        self.task = message

    def _on_motion_allowed(self, message: Bool) -> None:
        # Forward motion_gate output only; do not recompute from sensors.
        self.motion_allowed = bool(message.data)

    def _on_base_state(self, message: BaseState) -> None:
        self.battery_voltage = float(message.battery_mv) / 1000.0
        self.battery_validity = RobotState.VALIDITY_VALID
        self.safety_state = int(message.safety_state)
        self.safety_validity = RobotState.VALIDITY_VALID
        self.fault_flags = int(message.status_flags)
        self.fault_validity = RobotState.VALIDITY_VALID

    def _on_link_state(self, message: BaseLinkState) -> None:
        self.communication_ready = bool(
            message.transport_connected and message.session_ready
        )

    def _on_localization(self, message: Bool) -> None:
        # TEMPORARY: replace when formal localization health exists.
        self.localized = bool(message.data)

    def _on_mapping_state(self, message: String) -> None:
        self.mapping_state = str(message.data)

    def _on_patrol_state(self, message: String) -> None:
        self.patrol_state = str(message.data)

    def _navigation_state(self) -> str:
        if self.patrol_state and self.patrol_state not in ('IDLE',):
            return 'patrol:%s' % self.patrol_state
        if self.mapping_state and self.mapping_state not in ('IDLE',):
            return 'mapping:%s' % self.mapping_state
        if self.task.state == TaskState.NAVIGATING_HOME:
            return 'navigating_home'
        if self.task.state == TaskState.NAVIGATING_TO_START:
            return 'navigating_to_start'
        if self.task.state == TaskState.IDLE:
            return 'idle'
        return 'task:%s' % self.task.stage

    def _publish(self) -> None:
        message = RobotState()
        message.task = self.task
        message.communication_ready = bool(self.communication_ready is True)
        message.motion_allowed = bool(self.motion_allowed is True)
        message.localized = bool(self.localized is True)
        message.battery_voltage = float(self.battery_voltage)
        message.battery_voltage_validity = int(self.battery_validity)
        message.safety_state = int(self.safety_state)
        message.safety_state_validity = int(self.safety_validity)
        message.fault_flags = int(self.fault_flags)
        message.fault_flags_validity = int(self.fault_validity)
        message.navigation_state = self._navigation_state()
        self.pub.publish(message)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = RobotStateAggregator()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
