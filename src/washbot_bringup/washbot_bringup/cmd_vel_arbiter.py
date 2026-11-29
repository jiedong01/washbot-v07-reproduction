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

"""Select one fresh velocity command source using a fixed priority order."""

import math
import threading
import time
from dataclasses import dataclass
from functools import partial
from typing import Dict, Optional

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


@dataclass
class SourceState:
    """Latest command and receive time for one source."""

    topic: str
    timeout_s: float
    command: Optional[Twist] = None
    received_at: float = float("-inf")


class CmdVelArbiter(Node):
    """Arbitrate teleoperation, task, and navigation velocity commands."""

    SOURCE_NAMES = ("teleop", "task", "nav")

    def __init__(self) -> None:
        super().__init__("cmd_vel_arbiter")

        self.declare_parameter("nav_topic", "/cmd_vel_nav")
        self.declare_parameter("teleop_topic", "/cmd_vel_teleop")
        self.declare_parameter("task_topic", "/cmd_vel_task")
        self.declare_parameter("output_topic", "/cmd_vel_selected")
        self.declare_parameter(
            "status_topic", "/cmd_vel_arbiter/active_source"
        )
        self.declare_parameter("nav_timeout_s", 0.1)
        self.declare_parameter("teleop_timeout_s", 0.1)
        self.declare_parameter("task_timeout_s", 0.1)
        self.declare_parameter("publish_rate_hz", 30.0)
        self.declare_parameter("priority", ["teleop", "task", "nav"])

        output_topic = str(self.get_parameter("output_topic").value)
        status_topic = str(self.get_parameter("status_topic").value)
        publish_rate_hz = float(
            self.get_parameter("publish_rate_hz").value
        )
        priority = [
            str(name) for name in self.get_parameter("priority").value
        ]

        self._sources: Dict[str, SourceState] = {}
        for name in self.SOURCE_NAMES:
            topic = str(self.get_parameter(f"{name}_topic").value)
            timeout_s = float(
                self.get_parameter(f"{name}_timeout_s").value
            )
            self._sources[name] = SourceState(
                topic=topic,
                timeout_s=timeout_s,
            )

        self._validate_configuration(
            output_topic,
            status_topic,
            publish_rate_hz,
            priority,
        )

        self._priority = priority
        self._lock = threading.Lock()
        self._last_selected: Optional[str] = None
        self._last_invalid_log = {
            name: float("-inf") for name in self.SOURCE_NAMES
        }
        self._last_unsupported_log = {
            name: float("-inf") for name in self.SOURCE_NAMES
        }

        self._publisher = self.create_publisher(Twist, output_topic, 10)
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_publisher = self.create_publisher(
            String, status_topic, status_qos
        )
        initial_status = String()
        initial_status.data = "none"
        self._status_publisher.publish(initial_status)

        self._input_subscriptions = []
        for name, source in self._sources.items():
            subscription = self.create_subscription(
                Twist,
                source.topic,
                partial(self._command_callback, name),
                10,
            )
            self._input_subscriptions.append(subscription)

        self._timer = self.create_timer(
            1.0 / publish_rate_hz, self._publish_selected
        )

        source_summary = ", ".join(
            f"{name}={self._sources[name].topic}"
            for name in self._priority
        )
        self.get_logger().info(
            f"cmd_vel arbiter started: priority={self._priority}; "
            f"{source_summary}; output={output_topic}"
        )

    def _validate_configuration(
        self,
        output_topic: str,
        status_topic: str,
        publish_rate_hz: float,
        priority: list,
    ) -> None:
        if not output_topic or not status_topic:
            raise ValueError("output_topic and status_topic must not be empty")
        if not 0.0 < publish_rate_hz <= 200.0:
            raise ValueError("publish_rate_hz must be in (0, 200]")
        if len(priority) != len(self.SOURCE_NAMES):
            raise ValueError("priority must contain teleop, task, and nav once")
        if set(priority) != set(self.SOURCE_NAMES):
            raise ValueError("priority must contain teleop, task, and nav once")

        input_topics = []
        for name, source in self._sources.items():
            if not source.topic:
                raise ValueError(f"{name}_topic must not be empty")
            if not 0.0 < source.timeout_s <= 10.0:
                raise ValueError(f"{name}_timeout_s must be in (0, 10]")
            input_topics.append(source.topic)

        if len(set(input_topics)) != len(input_topics):
            raise ValueError("input topics must be unique")
        if output_topic in input_topics:
            raise ValueError("output_topic must differ from every input topic")

    @staticmethod
    def _is_finite(command: Twist) -> bool:
        values = (
            command.linear.x,
            command.linear.y,
            command.linear.z,
            command.angular.x,
            command.angular.y,
            command.angular.z,
        )
        return all(math.isfinite(value) for value in values)

    def _command_callback(self, source_name: str, command: Twist) -> None:
        now = time.monotonic()
        if not self._is_finite(command):
            if now - self._last_invalid_log[source_name] >= 1.0:
                self.get_logger().error(
                    f"Rejected non-finite velocity from {source_name}"
                )
                self._last_invalid_log[source_name] = now
            return

        unsupported_values = (
            command.linear.y,
            command.linear.z,
            command.angular.x,
            command.angular.y,
        )
        if (
            any(abs(value) > 0.001 for value in unsupported_values)
            and now - self._last_unsupported_log[source_name] >= 1.0
        ):
            self.get_logger().warning(
                "Ignoring unsupported Twist components from "
                f"{source_name}: linear.y={command.linear.y:.6f}, "
                f"linear.z={command.linear.z:.6f}, "
                f"angular.x={command.angular.x:.6f}, "
                f"angular.y={command.angular.y:.6f}"
            )
            self._last_unsupported_log[source_name] = now

        differential_command = Twist()
        differential_command.linear.x = command.linear.x
        differential_command.angular.z = command.angular.z
        with self._lock:
            source = self._sources[source_name]
            source.command = differential_command
            source.received_at = now

    def _select_source(self, now: float) -> Optional[str]:
        for name in self._priority:
            source = self._sources[name]
            if (
                source.command is not None
                and now - source.received_at <= source.timeout_s
            ):
                return name
        return None

    def _publish_selected(self) -> None:
        now = time.monotonic()
        with self._lock:
            selected = self._select_source(now)
            # Deliberate silence on timeout lets the Protocol 4 command
            # watchdog detect upstream loss and request QUICK_STOP.
            output = None
            if selected is not None:
                selected_command = self._sources[selected].command
                output = Twist()
                output.linear.x = selected_command.linear.x
                output.angular.z = selected_command.angular.z

        if output is not None:
            self._publisher.publish(output)
        if selected != self._last_selected:
            previous = self._last_selected or "none"
            current = selected or "none"
            self.get_logger().info(
                f"Active velocity source changed: {previous} -> {current}"
            )
            status = String()
            status.data = current
            self._status_publisher.publish(status)
            self._last_selected = selected


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = CmdVelArbiter()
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
