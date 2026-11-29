"""Debug bridge for menu 48: confirmed rearm before motion authorization.

Keeps Protocol 5 MANUAL_MAPPING armed so vehicle_lidar_follow can publish
Twist on /cmd_vel_real_test without a separate teleop terminal.

Important: communication_rearm_ack is only accepted when communication_ready
is already true. Acking earlier is rejected and must be retried after ready.
"""

from __future__ import annotations

import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, UInt8, UInt64
from washbot_msgs.msg import BaseLinkState, SystemState


class FollowDebugMotionBridge(Node):
    def __init__(self) -> None:
        super().__init__('follow_debug_motion_bridge')
        self.declare_parameter(
            'allow_topic', '/washbot/follow/allow_motion'
        )
        self.declare_parameter('mode_command_topic', '/base/mode_command')
        self.declare_parameter(
            'rearm_topic', '/base/communication_rearm_ack'
        )
        self.declare_parameter('mode', 1)  # MANUAL_MAPPING
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('rearm_retry_period', 0.2)
        self.declare_parameter('rearm_timeout_s', 3.0)
        self._rearm_retry_period = float(self.get_parameter('rearm_retry_period').value)
        self._rearm_timeout_s = float(self.get_parameter('rearm_timeout_s').value)
        if (not math.isfinite(self._rearm_retry_period) or self._rearm_retry_period <= 0
                or not math.isfinite(self._rearm_timeout_s)
                or self._rearm_timeout_s <= self._rearm_retry_period):
            raise ValueError('rearm timeout must exceed a finite positive retry period')

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        allow_topic = str(self.get_parameter('allow_topic').value)
        self.allow_pub = self.create_publisher(Bool, allow_topic, latched)
        self.mode_pub = self.create_publisher(
            UInt8, str(self.get_parameter('mode_command_topic').value), 10
        )
        self.rearm_pub = self.create_publisher(
            UInt64, str(self.get_parameter('rearm_topic').value), 10
        )
        self.create_subscription(
            BaseLinkState, '/base/link_state', self._on_link, 10
        )
        self.create_subscription(
            SystemState, '/base/system_state', self._on_system, 10
        )

        self._link: BaseLinkState | None = None
        self._link_received = -math.inf
        self._last_link_stamp = 0
        self._rearm_generation: int | None = None
        self._rearm_state = 'REARM_PENDING'
        self._pending_since: float | None = None
        self._last_rearm_sent_generation: int | None = None
        self._last_rearm_sent_time = -math.inf
        self._rearm_attempts = 0
        self._last_retry_log = -math.inf
        self._last_allow = False
        self._last_log_key: str | None = None
        self._mode = int(self.get_parameter('mode').value)
        rate = max(1.0, float(self.get_parameter('rate_hz').value))
        self.create_timer(1.0 / rate, self._tick)

        msg = Bool()
        msg.data = False
        self.allow_pub.publish(msg)
        self.get_logger().info(
            'follow_debug_motion_bridge ready: allow=%s mode=%d'
            % (allow_topic, self._mode)
        )

    # A cached confirmation must never authorize motion after link updates stop.
    LINK_MAX_AGE_S = 0.30

    def _link_fresh(self, now: float) -> bool:
        if self._link is None:
            return False
        stamp = self._link.header.stamp.sec * 1000000000 + self._link.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) * 1e-9
        return (0 <= now-self._link_received <= self.LINK_MAX_AGE_S
                and -.02 <= age <= self.LINK_MAX_AGE_S)

    def _on_link(self, message: BaseLinkState) -> None:
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        if stamp <= self._last_link_stamp:
            return  # Repeated headers do not renew an authorization lease.
        self._last_link_stamp = stamp
        self._link_received = time.monotonic()
        self._link = message
        self._maybe_rearm(message)
        self._publish_allow()  # Revoke promptly; timer also refreshes at the old rate.

    def _on_system(self, _message: SystemState) -> None:
        return

    def _reset_rearm(self, generation: int) -> None:
        self._rearm_generation = generation
        self._rearm_state = 'REARM_PENDING'
        self._pending_since = None
        self._last_rearm_sent_generation = None
        self._last_rearm_sent_time = -math.inf
        self._rearm_attempts = 0
        self._last_retry_log = -math.inf

    def _maybe_rearm(self, message: BaseLinkState) -> None:
        now = time.monotonic()
        fresh = self._link_fresh(now)
        generation = int(message.command_generation)
        if fresh and generation != self._rearm_generation:
            self._reset_rearm(generation)
        # Timeout is fail-closed for this generation, including delayed replies.
        # A new generation or explicit bridge restart begins a new attempt.
        if self._rearm_state == 'REARM_TIMEOUT':
            return
        if self._pending_since is not None and now-self._pending_since >= self._rearm_timeout_s:
            self._rearm_state = 'REARM_TIMEOUT'
            self.get_logger().error('rearm_ack_timeout: rearm timeout generation=%d attempts=%d'
                                    % (self._rearm_generation, self._rearm_attempts))
            return
        if not fresh:
            return
        if not bool(message.communication_ready):
            self._rearm_state = 'REARM_PENDING'
            return
        if not bool(message.communication_rearm_required):
            if self._rearm_state != 'REARM_CONFIRMED':
                self.get_logger().info('rearm confirmed generation=%d' % generation)
            self._rearm_state = 'REARM_CONFIRMED'
            self._pending_since = None
            return
        if self._rearm_state == 'REARM_CONFIRMED':
            self._reset_rearm(generation)
        if self._pending_since is None:
            self._pending_since = now
            self.get_logger().info('rearm pending generation=%d' % generation)
        if now-self._last_rearm_sent_time < self._rearm_retry_period:
            return
        self.rearm_pub.publish(UInt64(data=generation))
        self._last_rearm_sent_generation = generation
        self._last_rearm_sent_time = now
        self._rearm_attempts += 1
        if self._rearm_attempts > 1 and (
                self._rearm_attempts == 2 or now-self._last_retry_log >= 1.0):
            self.get_logger().info('rearm retry generation=%d attempt=%d'
                                   % (generation, self._rearm_attempts))
            self._last_retry_log = now

    def _motion_allowed(self) -> bool:
        if not self._link_fresh(time.monotonic()) or self._rearm_state != 'REARM_CONFIRMED':
            return False
        link = self._link
        return bool(link.communication_ready and not link.communication_rearm_required
                    and not link.motion_inhibited and not link.motion_inhibit_reasons
                    and link.transport_connected and link.base_state_fresh
                    and link.ultrasonic_state_fresh and link.motion_allowed
                    and not link.fresh_twist_required and link.safety_state == 0
                    and link.odom_availability == 1 and link.imu_availability == 1
                    and link.ultrasonic_availability == 1)

    def _publish_allow(self, force=False) -> None:
        allowed = self._motion_allowed()
        if force or allowed != self._last_allow:
            self.allow_pub.publish(Bool(data=allowed))
            self._last_allow = allowed

    def _tick(self) -> None:
        mode = UInt8()
        mode.data = self._mode
        self.mode_pub.publish(mode)
        link = self._link
        if link is not None:
            self._maybe_rearm(link)
        self._publish_allow(force=True)
        if link is not None:
            key = (
                f"ready={bool(link.communication_ready)} "
                f"rearm={bool(link.communication_rearm_required)} "
                f"fresh={bool(link.fresh_twist_required)} "
                f"allowed={bool(link.motion_allowed)} "
                f"inhibit=0x{int(link.motion_inhibit_reasons):x} "
                f"safety={int(link.safety_state)} "
                f"rearm_state={self._rearm_state}"
            )
            if key != self._last_log_key:
                self._last_log_key = key
                self.get_logger().info('base arm: %s' % key)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = None
    try:
        node = FollowDebugMotionBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.allow_pub.publish(Bool(data=False))
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
