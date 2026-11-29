#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS 2 wrapper for the fail-closed Protocol 4.4 motion gate policy."""

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String, UInt64
from std_srvs.srv import Trigger
from washbot_msgs.msg import BaseLinkState, BaseState, MotionInhibit

from .motion_gate import (
    DEFAULT_BLOCKING_STATUS_MASK,
    GateDecision,
    InhibitReason,
    LinkState,
    LinkStateSnapshot,
    MotionGateConfig,
    MotionGatePolicy,
    SafetyState,
    VelocityCommand,
)


DEFAULT_SELECTED_TOPIC = "/cmd_vel_selected"
DEFAULT_COLLISION_SAFE_TOPIC = "/cmd_vel_collision_safe"
DEFAULT_BASE_STATE_TOPIC = "/base/state"
DEFAULT_LINK_STATE_TOPIC = "/base/link_state"
DEFAULT_EXTERNAL_INHIBIT_TOPIC = "/motion_gate/external_inhibit"
DEFAULT_OUTPUT_TOPIC = "/cmd_vel_final"
DEFAULT_ALLOW_TOPIC = "/motion_gate/allow_motion"
DEFAULT_REASON_TOPIC = "/motion_gate/reason"
DEFAULT_POLICY_REASON_TOPIC = "/motion_gate/policy_reason"
DEFAULT_INHIBIT_TOPIC = "/motion_gate/inhibit"
DEFAULT_REARM_SERVICE = "/motion_gate/rearm"
DEFAULT_COMMUNICATION_REARM_ACK_TOPIC = "/base/communication_rearm_ack"
DEPLOYMENT_LOCKED_REASON = "deployment_locked"


@dataclass(frozen=True)
class MotionGateNodeConfig:
    """ROS-facing topics, timing, and deployment lock configuration."""

    selected_topic: str = DEFAULT_SELECTED_TOPIC
    collision_safe_topic: str = DEFAULT_COLLISION_SAFE_TOPIC
    base_state_topic: str = DEFAULT_BASE_STATE_TOPIC
    link_state_topic: str = DEFAULT_LINK_STATE_TOPIC
    external_inhibit_topic: str = DEFAULT_EXTERNAL_INHIBIT_TOPIC
    output_topic: str = DEFAULT_OUTPUT_TOPIC
    allow_topic: str = DEFAULT_ALLOW_TOPIC
    reason_topic: str = DEFAULT_REASON_TOPIC
    policy_reason_topic: str = DEFAULT_POLICY_REASON_TOPIC
    inhibit_topic: str = DEFAULT_INHIBIT_TOPIC
    rearm_service: str = DEFAULT_REARM_SERVICE
    communication_rearm_ack_topic: str = (
        DEFAULT_COMMUNICATION_REARM_ACK_TOPIC
    )
    protocol_profile: str = "4.4"
    evaluation_rate_hz: float = 50.0
    output_enabled: bool = False
    protocol44_base_acceptance_authorized: bool = False
    stop_burst_count: int = 3

    def __post_init__(self) -> None:
        """Reject ambiguous names and unsafe scheduler values."""
        topics = (
            self.selected_topic,
            self.collision_safe_topic,
            self.base_state_topic,
            self.link_state_topic,
            self.external_inhibit_topic,
            self.output_topic,
            self.allow_topic,
            self.reason_topic,
            self.policy_reason_topic,
            self.inhibit_topic,
        )
        if any(not value or not value.startswith("/") for value in topics):
            raise ValueError(
                "motion gate topics must be absolute and non-empty"
            )
        if len(set(topics)) != len(topics):
            raise ValueError("motion gate topics must be unique")
        if (
            not self.rearm_service
            or not self.rearm_service.startswith("/")
            or self.rearm_service in topics
        ):
            raise ValueError("rearm_service must be a unique absolute name")
        if (
            not self.communication_rearm_ack_topic
            or not self.communication_rearm_ack_topic.startswith("/")
            or self.communication_rearm_ack_topic in topics
            or self.communication_rearm_ack_topic == self.rearm_service
        ):
            raise ValueError(
                "communication_rearm_ack_topic must be a unique absolute name"
            )
        if self.protocol_profile not in ("4.4", "5.0", "6.0"):
            raise ValueError("protocol_profile must be '4.4' or '5.0'")
        if not math.isfinite(self.evaluation_rate_hz) or not (
            0.0 < self.evaluation_rate_hz <= 200.0
        ):
            raise ValueError("evaluation_rate_hz must be in (0, 200]")
        if not 0 <= self.stop_burst_count <= 100:
            raise ValueError("stop_burst_count must be in [0, 100]")
        if (
            self.output_enabled
            and self.output_topic == DEFAULT_OUTPUT_TOPIC
            and not self.protocol44_base_acceptance_authorized
        ):
            raise ValueError(
                "/cmd_vel_final output requires explicit Protocol 4.4 "
                "base-acceptance authorization"
            )
        if self.protocol44_base_acceptance_authorized and (
            not self.output_enabled
            or self.output_topic != DEFAULT_OUTPUT_TOPIC
        ):
            raise ValueError(
                "base-acceptance authorization is valid only for enabled "
                "/cmd_vel_final output"
            )


@dataclass(frozen=True)
class PublishPlan:
    """One timer cycle's effective status and optional velocity publication."""

    allowed: bool
    reason: str
    command: Optional[VelocityCommand]


class MotionGateOutputPolicy:
    """Apply the deployment lock and finite stop-burst behavior."""

    def __init__(self, output_enabled: bool, stop_burst_count: int) -> None:
        if not 0 <= stop_burst_count <= 100:
            raise ValueError("stop_burst_count must be in [0, 100]")
        self.output_enabled = output_enabled
        self.stop_burst_count = stop_burst_count
        self._was_allowed = False
        self._remaining_stop_messages = 0

    def plan(self, decision: GateDecision) -> PublishPlan:
        """Return status plus an allowed command or finite transition stop."""
        if not self.output_enabled:
            self._was_allowed = False
            self._remaining_stop_messages = 0
            return PublishPlan(False, DEPLOYMENT_LOCKED_REASON, None)

        if decision.allowed and decision.command is not None:
            self._was_allowed = True
            self._remaining_stop_messages = 0
            return PublishPlan(True, decision.state.value, decision.command)

        if decision.allowed:
            self._was_allowed = False
            self._remaining_stop_messages = 0
            return PublishPlan(False, "allowed_without_command", None)

        if self._was_allowed:
            self._was_allowed = False
            self._remaining_stop_messages = self.stop_burst_count
        command = None
        if self._remaining_stop_messages > 0:
            command = VelocityCommand()
            self._remaining_stop_messages -= 1
        return PublishPlan(False, decision.state.value, command)


@dataclass(frozen=True)
class InhibitEvent:
    """One structured inhibit publication with a repeatable edge marker."""

    edge: bool
    generation: int
    reason_code: InhibitReason
    reason: str
    detail: str


class MotionInhibitTracker:
    """Track effective and policy changes while preserving deployment lock."""

    def __init__(self) -> None:
        self._last_key = None
        self._generation = 0

    def observe(
        self, decision: GateDecision, plan: PublishPlan
    ) -> InhibitEvent:
        """Return an edge only when effective or policy state changes."""
        if plan.allowed:
            reason_code = InhibitReason.NONE
            detail = ""
        elif plan.reason == DEPLOYMENT_LOCKED_REASON:
            reason_code = InhibitReason.DEPLOYMENT_LOCKED
            detail = "motion_gate_output_enabled=false"
        elif plan.reason == "allowed_without_command":
            reason_code = InhibitReason.INVALID_COMMAND
            detail = "allowed_decision_missing_command"
        else:
            reason_code = decision.reason_code
            detail = decision.detail

        key = (
            plan.allowed,
            plan.reason,
            int(reason_code),
            detail,
            decision.allowed,
            decision.state.value,
            int(decision.reason_code),
            decision.detail,
            decision.link_state,
            decision.boot_id,
            decision.session_id,
            decision.external_inhibit,
            decision.rearm_required,
            decision.speed_limited,
        )
        edge = key != self._last_key
        if edge:
            self._generation += 1
            self._last_key = key
        return InhibitEvent(
            edge=edge,
            generation=self._generation,
            reason_code=reason_code,
            reason=plan.reason,
            detail=detail,
        )


def velocity_command_from_twist(message: Twist) -> VelocityCommand:
    """Copy all Twist fields into the ROS-independent command type."""
    return VelocityCommand(
        linear_x=float(message.linear.x),
        linear_y=float(message.linear.y),
        linear_z=float(message.linear.z),
        angular_x=float(message.angular.x),
        angular_y=float(message.angular.y),
        angular_z=float(message.angular.z),
    )


def twist_from_velocity_command(command: VelocityCommand) -> Twist:
    """Copy one validated command into a new Twist message."""
    message = Twist()
    message.linear.x = command.linear_x
    message.linear.y = command.linear_y
    message.linear.z = command.linear_z
    message.angular.x = command.angular_x
    message.angular.y = command.angular_y
    message.angular.z = command.angular_z
    return message


class MotionGateNode(Node):
    """Wrap MotionGatePolicy in ROS subscriptions and stable status outputs."""

    def __init__(self) -> None:
        super().__init__("motion_gate")
        self._declare_parameters()
        node_config, policy_config = self._load_configuration()

        self._node_config = node_config
        self._lock = threading.RLock()
        self._policy = MotionGatePolicy(policy_config)
        self._output_policy = MotionGateOutputPolicy(
            node_config.output_enabled,
            node_config.stop_burst_count,
        )
        self._inhibit_tracker = MotionInhibitTracker()
        self._last_reason: Optional[str] = None
        self._last_policy_reason: Optional[str] = None

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        input_status_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._output_publisher = self.create_publisher(
            Twist, node_config.output_topic, 10
        )
        self._allow_publisher = self.create_publisher(
            Bool, node_config.allow_topic, status_qos
        )
        self._reason_publisher = self.create_publisher(
            String, node_config.reason_topic, status_qos
        )
        self._policy_reason_publisher = self.create_publisher(
            String, node_config.policy_reason_topic, status_qos
        )
        self._inhibit_publisher = self.create_publisher(
            MotionInhibit, node_config.inhibit_topic, status_qos
        )
        self._communication_rearm_ack_publisher = None
        if node_config.protocol_profile in ("5.0", "6.0"):
            self._communication_rearm_ack_publisher = self.create_publisher(
                UInt64,
                node_config.communication_rearm_ack_topic,
                input_status_qos,
            )

        self._selected_subscription = self.create_subscription(
            Twist,
            node_config.selected_topic,
            self._selected_callback,
            10,
        )
        self._collision_subscription = self.create_subscription(
            Twist,
            node_config.collision_safe_topic,
            self._collision_callback,
            10,
        )
        self._base_subscription = self.create_subscription(
            BaseState,
            node_config.base_state_topic,
            self._base_callback,
            20,
        )
        self._link_subscription = self.create_subscription(
            BaseLinkState,
            node_config.link_state_topic,
            self._link_callback,
            input_status_qos,
        )
        self._external_inhibit_subscription = self.create_subscription(
            Bool,
            node_config.external_inhibit_topic,
            self._external_inhibit_callback,
            input_status_qos,
        )
        self._rearm_server = self.create_service(
            Trigger,
            node_config.rearm_service,
            self._rearm_callback,
        )
        self._timer = self.create_timer(
            1.0 / node_config.evaluation_rate_hz,
            self._evaluate_and_publish,
        )

        with self._lock:
            decision = self._policy.evaluate(time.monotonic())
            plan = self._output_policy.plan(decision)
        self._publish_cycle(decision, plan, publish_command=False)

        if node_config.protocol44_base_acceptance_authorized:
            self.get_logger().warning(
                "Protocol 4.4 base-only acceptance output is enabled; "
                "FINAL_MOTION_CHAIN_READY and Nav2 remain locked"
            )
        elif node_config.output_enabled:
            self.get_logger().warning(
                "motion_gate output enabled only on an isolated "
                "non-production "
                "topic; this is not real-base acceptance"
            )
        else:
            self.get_logger().info(
                "motion_gate started with final velocity output "
                "deployment-locked"
            )

    def _declare_parameters(self) -> None:
        self.declare_parameter("selected_topic", DEFAULT_SELECTED_TOPIC)
        self.declare_parameter(
            "collision_safe_topic", DEFAULT_COLLISION_SAFE_TOPIC
        )
        self.declare_parameter("base_state_topic", DEFAULT_BASE_STATE_TOPIC)
        self.declare_parameter("link_state_topic", DEFAULT_LINK_STATE_TOPIC)
        self.declare_parameter(
            "external_inhibit_topic", DEFAULT_EXTERNAL_INHIBIT_TOPIC
        )
        self.declare_parameter("output_topic", DEFAULT_OUTPUT_TOPIC)
        self.declare_parameter("allow_topic", DEFAULT_ALLOW_TOPIC)
        self.declare_parameter("reason_topic", DEFAULT_REASON_TOPIC)
        self.declare_parameter(
            "policy_reason_topic", DEFAULT_POLICY_REASON_TOPIC
        )
        self.declare_parameter("inhibit_topic", DEFAULT_INHIBIT_TOPIC)
        self.declare_parameter("rearm_service", DEFAULT_REARM_SERVICE)
        self.declare_parameter(
            "communication_rearm_ack_topic",
            DEFAULT_COMMUNICATION_REARM_ACK_TOPIC,
        )
        self.declare_parameter("protocol_profile", "4.4")
        self.declare_parameter("evaluation_rate_hz", 50.0)
        self.declare_parameter("output_enabled", False)
        self.declare_parameter(
            "protocol44_base_acceptance_authorized", False
        )
        self.declare_parameter("stop_burst_count", 3)
        self.declare_parameter("selected_timeout_s", 0.25)
        self.declare_parameter("collision_timeout_s", 0.25)
        self.declare_parameter("base_state_timeout_s", 0.50)
        self.declare_parameter("link_state_timeout_s", 0.50)
        self.declare_parameter("max_linear_x", 0.30)
        self.declare_parameter("max_angular_z", 0.60)
        self.declare_parameter("unsupported_component_tolerance", 0.001)
        self.declare_parameter("allowed_safety_states", [0, 1])
        self.declare_parameter(
            "blocking_status_mask", DEFAULT_BLOCKING_STATUS_MASK
        )

    def _load_configuration(self):
        node_config = MotionGateNodeConfig(
            selected_topic=str(self.get_parameter("selected_topic").value),
            collision_safe_topic=str(
                self.get_parameter("collision_safe_topic").value
            ),
            base_state_topic=str(
                self.get_parameter("base_state_topic").value
            ),
            link_state_topic=str(
                self.get_parameter("link_state_topic").value
            ),
            external_inhibit_topic=str(
                self.get_parameter("external_inhibit_topic").value
            ),
            output_topic=str(self.get_parameter("output_topic").value),
            allow_topic=str(self.get_parameter("allow_topic").value),
            reason_topic=str(self.get_parameter("reason_topic").value),
            policy_reason_topic=str(
                self.get_parameter("policy_reason_topic").value
            ),
            inhibit_topic=str(self.get_parameter("inhibit_topic").value),
            rearm_service=str(self.get_parameter("rearm_service").value),
            communication_rearm_ack_topic=str(
                self.get_parameter("communication_rearm_ack_topic").value
            ),
            protocol_profile=str(
                self.get_parameter("protocol_profile").value
            ),
            evaluation_rate_hz=float(
                self.get_parameter("evaluation_rate_hz").value
            ),
            output_enabled=bool(self.get_parameter("output_enabled").value),
            protocol44_base_acceptance_authorized=bool(
                self.get_parameter(
                    "protocol44_base_acceptance_authorized"
                ).value
            ),
            stop_burst_count=int(
                self.get_parameter("stop_burst_count").value
            ),
        )
        policy_config = MotionGateConfig(
            selected_timeout_s=float(
                self.get_parameter("selected_timeout_s").value
            ),
            collision_timeout_s=float(
                self.get_parameter("collision_timeout_s").value
            ),
            base_state_timeout_s=float(
                self.get_parameter("base_state_timeout_s").value
            ),
            link_state_timeout_s=float(
                self.get_parameter("link_state_timeout_s").value
            ),
            max_linear_x=float(self.get_parameter("max_linear_x").value),
            max_angular_z=float(self.get_parameter("max_angular_z").value),
            unsupported_component_tolerance=float(
                self.get_parameter("unsupported_component_tolerance").value
            ),
            allowed_safety_states=tuple(
                int(value) for value in self.get_parameter(
                    "allowed_safety_states"
                ).value
            ),
            blocking_status_mask=int(
                self.get_parameter("blocking_status_mask").value
            ),
            protocol_profile=node_config.protocol_profile,
        )
        return node_config, policy_config

    def _selected_callback(self, message: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            accepted = self._policy.observe_selected(
                velocity_command_from_twist(message), now
            )
        if not accepted:
            self.get_logger().error("Rejected invalid selected velocity")

    def _collision_callback(self, message: Twist) -> None:
        now = time.monotonic()
        with self._lock:
            accepted = self._policy.observe_collision_safe(
                velocity_command_from_twist(message), now
            )
        if not accepted:
            self.get_logger().error("Rejected invalid collision-safe velocity")

    def _base_callback(self, message: BaseState) -> None:
        now = time.monotonic()
        with self._lock:
            try:
                self._policy.observe_base_state(
                    int(message.safety_state),
                    int(message.status_flags),
                    now,
                )
            except ValueError as error:
                self.get_logger().error(
                    f"Rejected invalid BASE_STATE: {error}"
                )

    def _link_callback(self, message: BaseLinkState) -> None:
        now = time.monotonic()
        snapshot = LinkStateSnapshot(
            state=int(message.state),
            transport_connected=bool(message.transport_connected),
            base_state_fresh=bool(message.base_state_fresh),
            ultrasonic_state_fresh=bool(
                message.ultrasonic_state_fresh
            ),
            session_ready=bool(message.session_ready),
            motion_allowed=bool(message.motion_allowed),
            upper_layer_inhibit=bool(message.upper_layer_inhibit),
            session_id=int(message.session_id),
            boot_id=int(message.boot_id),
            requested_control_mode=int(message.requested_control_mode),
            observed_control_mode=int(message.observed_control_mode),
            mode_override_active=bool(message.mode_override_active),
            mode_request_pending=bool(message.mode_request_pending),
            safety_state=int(message.safety_state),
            status_flags=int(message.status_flags),
            communication_ready=bool(message.communication_ready),
            motion_inhibited=bool(message.motion_inhibited),
            motion_inhibit_reasons=int(message.motion_inhibit_reasons),
            fresh_twist_required=bool(message.fresh_twist_required),
            communication_rearm_required=bool(
                message.communication_rearm_required
            ),
            odom_availability=int(message.odom_availability),
            ultrasonic_availability=int(
                message.ultrasonic_availability
            ),
            imu_availability=int(message.imu_availability),
            command_generation=int(message.command_generation),
            reason=str(message.reason),
        )
        with self._lock:
            try:
                boot_changed = self._policy.observe_link_state(snapshot, now)
            except ValueError as error:
                self.get_logger().error(
                    f"Rejected invalid BASE_LINK_STATE: {error}"
                )
                return
        if boot_changed:
            self.get_logger().warning(
                "Lower boot_id changed; motion gate requires explicit rearm"
            )

    def _external_inhibit_callback(self, message: Bool) -> None:
        with self._lock:
            changed = self._policy.observe_external_inhibit(
                bool(message.data),
                "external_inhibit_topic",
            )
        if changed and message.data:
            self.get_logger().warning("External motion inhibit asserted")
        elif changed:
            self.get_logger().info(
                "External inhibit released; explicit rearm remains required"
            )

    def _rearm_callback(self, request, response):
        del request
        with self._lock:
            result = self._policy.request_rearm(time.monotonic())
        response.success = result.accepted
        response.message = result.reason
        if result.accepted:
            if self._communication_rearm_ack_publisher is not None:
                message = UInt64()
                message.data = self._policy.link_command_generation
                self._communication_rearm_ack_publisher.publish(message)
            self.get_logger().info(
                f"Motion gate rearm generation {result.generation} accepted"
            )
        else:
            self.get_logger().warning(
                f"Motion gate rearm rejected: {result.reason}"
            )
        return response

    def _evaluate_and_publish(self) -> None:
        now = time.monotonic()
        with self._lock:
            decision = self._policy.evaluate(now)
            plan = self._output_policy.plan(decision)
        self._publish_cycle(decision, plan)

    def _publish_cycle(
        self,
        decision: GateDecision,
        plan: PublishPlan,
        publish_command: bool = True,
    ) -> None:
        self._publish_policy_reason(decision.state.value)
        self._publish_status(plan.allowed, plan.reason)
        self._publish_inhibit(decision, plan)
        if publish_command and plan.command is not None:
            self._output_publisher.publish(
                twist_from_velocity_command(plan.command)
            )

    def _publish_status(self, allowed: bool, reason: str) -> None:
        allow_message = Bool()
        allow_message.data = allowed
        self._allow_publisher.publish(allow_message)
        reason_message = String()
        reason_message.data = reason
        self._reason_publisher.publish(reason_message)
        if reason != self._last_reason:
            self.get_logger().info(f"motion gate state: {reason}")
            self._last_reason = reason

    def _publish_policy_reason(self, reason: str) -> None:
        message = String()
        message.data = reason
        self._policy_reason_publisher.publish(message)
        if reason != self._last_policy_reason:
            self.get_logger().info(f"motion gate policy state: {reason}")
            self._last_policy_reason = reason

    def _publish_inhibit(
        self, decision: GateDecision, plan: PublishPlan
    ) -> None:
        event = self._inhibit_tracker.observe(decision, plan)
        message = MotionInhibit()
        message.header.stamp = self.get_clock().now().to_msg()
        message.inhibited = not plan.allowed
        message.allowed = plan.allowed
        message.edge = event.edge
        message.generation = event.generation
        message.reason_code = int(event.reason_code)
        message.reason = event.reason
        message.detail = event.detail
        message.policy_allowed = decision.allowed
        message.policy_reason_code = int(decision.reason_code)
        message.policy_reason = decision.state.value
        message.policy_detail = decision.detail
        message.output_enabled = self._node_config.output_enabled
        message.link_state = (
            int(decision.link_state)
            if decision.link_state is not None
            else int(LinkState.UNSUPPORTED)
        )
        message.boot_id = int(decision.boot_id)
        message.session_id = int(decision.session_id)
        message.safety_state = (
            int(decision.safety_state)
            if decision.safety_state is not None
            else int(SafetyState.DISABLED)
        )
        message.status_flags = int(decision.status_flags)
        message.external_inhibit = decision.external_inhibit
        message.rearm_required = decision.rearm_required
        message.speed_limited = decision.speed_limited
        self._inhibit_publisher.publish(message)


def main(args=None) -> None:
    """Run the Protocol 4.4 motion gate ROS wrapper."""
    rclpy.init(args=args)
    node = None
    try:
        node = MotionGateNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
