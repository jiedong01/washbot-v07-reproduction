"""Protocol 5 camera servo client: LEVEL/DOWN via /base/camera_command.

Wash-flow mapping: mapping→LEVEL, auto_work→DOWN (see protocol5_task_coordinator).
This client is an explicit programmatic entry (debug, reset after power-cycle,
future wash stages). Long-running task poses remain owned by task_role
coordinator; this module does not change robot mode.

Protocol has no angle/encoder fields — only camera_target / camera_state echo.
Power-on MCU defaults to UNKNOWN; Host does not auto-drive the servo.
"""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from typing import Callable, Optional, Set, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt8
from washbot_msgs.msg import SystemState


CameraEcho = Tuple[int, int]  # (camera_target, camera_state)


@dataclass(frozen=True)
class WaitResult:
    ok: bool
    reason: str
    camera_target: int
    camera_state: int


def accepted_camera_states(accept_unverified: bool) -> Set[int]:
    states = {SystemState.CAMERA_STATE_READY}
    if accept_unverified:
        states.add(SystemState.CAMERA_STATE_ACCEPTED_UNVERIFIED)
    return states


def is_camera_at_target(
    desired_target: int,
    observed_target: int,
    observed_state: int,
    *,
    accept_unverified: bool = False,
) -> bool:
    """Pure check used by wait_until and unit tests."""
    if desired_target not in (
        SystemState.CAMERA_TARGET_LEVEL,
        SystemState.CAMERA_TARGET_DOWN,
    ):
        return False
    if observed_target != desired_target:
        return False
    return observed_state in accepted_camera_states(accept_unverified)


class CameraServoClient:
    """Publish UInt8 camera target; observe SYSTEM_STATE echo."""

    def __init__(
        self,
        node: Node,
        *,
        camera_command_topic: str = '/base/camera_command',
        system_state_topic: str = '/base/system_state',
    ) -> None:
        self.node = node
        self._last_target: Optional[int] = None
        self._last_state: Optional[int] = None
        self._echo_stamp: float = 0.0
        self._publisher = node.create_publisher(
            UInt8, camera_command_topic, 10)
        self._subscription = node.create_subscription(
            SystemState,
            system_state_topic,
            self._on_system_state,
            10,
        )

    def _on_system_state(self, message: SystemState) -> None:
        self._last_target = int(message.camera_target)
        self._last_state = int(message.camera_state)
        self._echo_stamp = time.monotonic()

    def get_echo(self) -> Optional[CameraEcho]:
        if self._last_target is None or self._last_state is None:
            return None
        return (self._last_target, self._last_state)

    def set_target(self, target: int) -> None:
        if target not in (
            SystemState.CAMERA_TARGET_LEVEL,
            SystemState.CAMERA_TARGET_DOWN,
        ):
            raise ValueError(
                f'camera target must be LEVEL(1) or DOWN(2), got {target}')
        message = UInt8()
        message.data = int(target)
        self._publisher.publish(message)

    def wait_until(
        self,
        target: int,
        *,
        timeout_s: float = 10.0,
        accept_unverified: bool = False,
        spin_once: Optional[Callable[[], None]] = None,
        sleep_s: float = 0.05,
    ) -> WaitResult:
        """Spin until echo matches target+ready (or timeout)."""
        if target not in (
            SystemState.CAMERA_TARGET_LEVEL,
            SystemState.CAMERA_TARGET_DOWN,
        ):
            return WaitResult(False, 'invalid_target', 0, 0)

        def _spin() -> None:
            if spin_once is not None:
                spin_once()
            else:
                rclpy.spin_once(self.node, timeout_sec=sleep_s)

        deadline = time.monotonic() + max(0.0, float(timeout_s))
        last_t = self._last_target if self._last_target is not None else 0
        last_s = self._last_state if self._last_state is not None else 0
        while time.monotonic() < deadline:
            _spin()
            echo = self.get_echo()
            if echo is not None:
                last_t, last_s = echo
                if is_camera_at_target(
                    target, last_t, last_s,
                    accept_unverified=accept_unverified,
                ):
                    return WaitResult(True, 'ok', last_t, last_s)
            else:
                time.sleep(sleep_s)
        if self.get_echo() is None:
            return WaitResult(False, 'system_state_timeout', last_t, last_s)
        if last_t != target:
            return WaitResult(
                False, 'camera_target_not_confirmed', last_t, last_s)
        return WaitResult(False, 'camera_state_not_ready', last_t, last_s)

    def goto(
        self,
        target: int,
        *,
        timeout_s: float = 10.0,
        accept_unverified: bool = False,
        spin_once: Optional[Callable[[], None]] = None,
    ) -> WaitResult:
        self.set_target(target)
        return self.wait_until(
            target,
            timeout_s=timeout_s,
            accept_unverified=accept_unverified,
            spin_once=spin_once,
        )

    def goto_level(
        self,
        *,
        timeout_s: float = 10.0,
        accept_unverified: bool = False,
        spin_once: Optional[Callable[[], None]] = None,
    ) -> WaitResult:
        return self.goto(
            SystemState.CAMERA_TARGET_LEVEL,
            timeout_s=timeout_s,
            accept_unverified=accept_unverified,
            spin_once=spin_once,
        )

    def goto_down(
        self,
        *,
        timeout_s: float = 10.0,
        accept_unverified: bool = False,
        spin_once: Optional[Callable[[], None]] = None,
    ) -> WaitResult:
        return self.goto(
            SystemState.CAMERA_TARGET_DOWN,
            timeout_s=timeout_s,
            accept_unverified=accept_unverified,
            spin_once=spin_once,
        )


def _parse_target(name: str) -> int:
    key = name.strip().lower()
    if key in ('level', '1'):
        return SystemState.CAMERA_TARGET_LEVEL
    if key in ('down', '2'):
        return SystemState.CAMERA_TARGET_DOWN
    raise SystemExit(
        f'unknown target {name!r}; use level|down')


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        description=(
            'Explicit Protocol 5 camera servo command (LEVEL/DOWN). '
            'Does not change robot mode. After power-cycle / manual move, '
            'call this (or start mapping/auto_work coordinator) to reset.'))
    parser.add_argument(
        'target',
        help='level (mapping pose) or down (auto_work pose)')
    parser.add_argument('--timeout', type=float, default=10.0)
    parser.add_argument(
        '--allow-unverified',
        action='store_true',
        help='accept CAMERA_STATE_ACCEPTED_UNVERIFIED as success')
    parser.add_argument(
        '--camera-command-topic', default='/base/camera_command')
    parser.add_argument(
        '--system-state-topic', default='/base/system_state')
    parser.add_argument(
        '--set-only',
        action='store_true',
        help='publish once and exit without waiting for echo')
    args = parser.parse_args(argv)
    target = _parse_target(args.target)

    rclpy.init()
    node = Node('camera_servo_cli')
    try:
        client = CameraServoClient(
            node,
            camera_command_topic=args.camera_command_topic,
            system_state_topic=args.system_state_topic,
        )
        # Allow discovery before first publish.
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

        if args.set_only:
            client.set_target(target)
            node.get_logger().info(f'published camera target={target}')
            return 0

        result = client.goto(
            target,
            timeout_s=args.timeout,
            accept_unverified=args.allow_unverified,
        )
        if result.ok:
            node.get_logger().info(
                f'camera at target={result.camera_target} '
                f'state={result.camera_state}')
            return 0
        node.get_logger().error(
            f'camera wait failed: {result.reason} '
            f'(echo target={result.camera_target} '
            f'state={result.camera_state})')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
