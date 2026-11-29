"""CLI: exercise rectangle and/or semantic wheel-stop localization."""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _yaw_from_quat(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


def _format_poses(message: PoseArray) -> List[str]:
    lines = []
    names = ('FL', 'RL', 'RR', 'FR')
    for index, pose in enumerate(message.poses):
        name = names[index] if index < len(names) else 'P%d' % index
        yaw = _yaw_from_quat(pose.orientation.z, pose.orientation.w)
        lines.append(
            '  %s  x=%.3f  y=%.3f  yaw=%.3f'
            % (name, pose.position.x, pose.position.y, yaw)
        )
    return lines


class WheelStopModeDebugger(Node):
    def __init__(self) -> None:
        super().__init__('debug_wheel_stop_modes')
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._latest_poses: Optional[PoseArray] = None
        self._latest_snapshot: Optional[str] = None
        self.create_subscription(
            PoseArray,
            '/washbot/map/wheel_stop_poses',
            self._on_poses,
            latched,
        )
        self.create_subscription(
            String,
            '/washbot/map/wheel_stop_snapshot',
            self._on_snapshot,
            latched,
        )
        self.envelope_pub = self.create_publisher(
            String, '/washbot/map/vehicle_envelope', latched
        )
        self.capture_client = self.create_client(
            Trigger, '/washbot/semantic/capture'
        )
        self.localize_client = self.create_client(
            Trigger, '/washbot/semantic/localize_wheels'
        )

    def _on_poses(self, message: PoseArray) -> None:
        self._latest_poses = message

    def _on_snapshot(self, message: String) -> None:
        self._latest_snapshot = str(message.data or '')

    def wait_service(self, client, name: str, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=0.5):
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().error('%s unavailable after %.1fs' % (name, timeout_sec))
        return False

    def call_trigger(self, client, label: str, timeout_sec: float) -> Tuple[bool, str]:
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if future.done():
                break
        if not future.done():
            return False, '%s timeout' % label
        try:
            result = future.result()
        except Exception as error:  # noqa: BLE001
            return False, '%s error: %s' % (label, error)
        if result is None:
            return False, '%s empty response' % label
        return bool(result.success), str(result.message or '')

    def publish_demo_envelope(
        self,
        center_x: float,
        center_y: float,
        yaw: float,
        length_m: float,
        width_m: float,
    ) -> None:
        payload = {
            'source': 'debug_demo',
            'vehicle_center': [float(center_x), float(center_y)],
            'vehicle_yaw': float(yaw),
            'body_length_m': float(length_m),
            'body_width_m': float(width_m),
        }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        # Latched: publish a few times so late subscribers catch it.
        for _ in range(3):
            self.envelope_pub.publish(message)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)
        self.get_logger().info(
            'published demo envelope L=%.2f W=%.2f at (%.2f, %.2f)'
            % (length_m, width_m, center_x, center_y)
        )

    def wait_poses(self, timeout_sec: float) -> Optional[PoseArray]:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._latest_poses is not None and self._latest_poses.poses:
                return self._latest_poses
        return self._latest_poses


def run_rectangle(node: WheelStopModeDebugger, args: argparse.Namespace) -> int:
    print('=== mode: rectangle (envelope → synthetic 4 wheels) ===')
    if args.publish_demo_envelope:
        node.publish_demo_envelope(
            args.center_x,
            args.center_y,
            args.yaw,
            args.length,
            args.width,
        )
        time.sleep(0.2)
    if not node.wait_service(
        node.localize_client, '/washbot/semantic/localize_wheels', args.timeout
    ):
        print(
            'FAIL: localize service missing. Start rectangle stack first:\n'
            '  ros2 run washbot_decision rectangle_wheel_stop_node\n'
            'or: bash debug.sh 48.1'
        )
        return 1
    ok, message = node.call_trigger(
        node.localize_client, 'localize_wheels', args.timeout
    )
    print('localize success=%s message=%s' % (ok, message))
    if not ok:
        return 1
    poses = node.wait_poses(2.0)
    if poses is None or not poses.poses:
        print('FAIL: no /washbot/map/wheel_stop_poses')
        return 1
    print('wheel_stop_poses (%d):' % len(poses.poses))
    for line in _format_poses(poses):
        print(line)
    if node._latest_snapshot:
        try:
            snap = json.loads(node._latest_snapshot)
            print(
                'snapshot source=%s body=%.2fx%.2f'
                % (
                    snap.get('source', ''),
                    float(snap.get('body_length_m', 0.0) or 0.0),
                    float(snap.get('body_width_m', 0.0) or 0.0),
                )
            )
        except json.JSONDecodeError:
            pass
    print('PASS: rectangle wheel stops')
    return 0


def run_semantic(node: WheelStopModeDebugger, args: argparse.Namespace) -> int:
    print('=== mode: semantic (capture → segment → wheels) ===')
    if args.capture:
        if not node.wait_service(
            node.capture_client, '/washbot/semantic/capture', args.timeout
        ):
            print(
                'FAIL: capture service missing. Start semantic stack:\n'
                '  WASHBOT_SEMANTIC_REAL=1 bash debug.sh 41.1\n'
                'or: bash debug.sh 48.3'
            )
            return 1
        ok, message = node.call_trigger(
            node.capture_client, 'capture', args.timeout
        )
        print('capture success=%s message=%s' % (ok, message))
        if not ok:
            print(
                'HINT: robot must be still; RGB-D must be streaming. '
                'You can skip --capture if cloud already exists.'
            )
            return 1
        # Allow worker time to fuse.
        time.sleep(max(0.5, args.capture_wait))

    if not node.wait_service(
        node.localize_client, '/washbot/semantic/localize_wheels', args.timeout
    ):
        print('FAIL: localize_wheels missing (start 41.1 / 48.3)')
        return 1
    ok, message = node.call_trigger(
        node.localize_client, 'localize_wheels', args.timeout
    )
    print('localize success=%s message=%s' % (ok, message))
    if not ok:
        return 1
    poses = node.wait_poses(2.0)
    if poses is None or not poses.poses:
        print('FAIL: no /washbot/map/wheel_stop_poses')
        return 1
    print('wheel_stop_poses (%d):' % len(poses.poses))
    for line in _format_poses(poses):
        print(line)
    print('PASS: semantic wheel stops')
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            'Debug wheel-stop generation: rectangle (no segmentation) '
            'and/or semantic (camera segmentation).'
        )
    )
    parser.add_argument(
        '--mode',
        choices=('rectangle', 'semantic', 'both'),
        default='rectangle',
        help='which stop-point method to run',
    )
    parser.add_argument(
        '--publish-demo-envelope',
        action='store_true',
        help='publish a synthetic /washbot/map/vehicle_envelope (rectangle)',
    )
    parser.add_argument('--center-x', type=float, default=0.0)
    parser.add_argument('--center-y', type=float, default=0.0)
    parser.add_argument('--yaw', type=float, default=0.0)
    parser.add_argument('--length', type=float, default=4.5)
    parser.add_argument('--width', type=float, default=1.9)
    parser.add_argument(
        '--capture',
        action='store_true',
        help='call /washbot/semantic/capture before localize (semantic)',
    )
    parser.add_argument(
        '--capture-wait',
        type=float,
        default=2.0,
        help='seconds to wait after capture before localize',
    )
    parser.add_argument('--timeout', type=float, default=15.0)
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    rclpy.init(args=None)
    node = WheelStopModeDebugger()
    try:
        if args.mode == 'rectangle':
            if not args.publish_demo_envelope:
                # Default to demo envelope so bench works without a lap.
                args.publish_demo_envelope = True
            return run_rectangle(node, args)
        if args.mode == 'semantic':
            return run_semantic(node, args)
        # both: rectangle first, then semantic if stack present
        rect_rc = run_rectangle(node, argparse.Namespace(**{
            **vars(args),
            'publish_demo_envelope': True,
        }))
        print('')
        sem_rc = run_semantic(node, args)
        if rect_rc == 0 and sem_rc == 0:
            print('PASS: both modes')
            return 0
        if rect_rc == 0:
            print('PARTIAL: rectangle OK, semantic failed')
            return 2
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
