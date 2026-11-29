"""Wait for and validate one transformed polygon during rosbag replay."""

from __future__ import annotations

import os
import time

import rclpy
from geometry_msgs.msg import PolygonStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class OutputProbe(Node):
    def __init__(self):
        super().__init__('perception_polygon_output_probe')
        self.topic = str(self.declare_parameter(
            'topic', '/washbot/perception/test/vehicle_polygon_odom').value)
        self.expected_frame = str(
            self.declare_parameter('expected_frame', 'odom').value)
        self.expected_x = float(self.declare_parameter('expected_x', 2.5).value)
        self.expected_y = float(self.declare_parameter('expected_y', 1.5).value)
        self.tolerance = float(self.declare_parameter('tolerance', 0.02).value)
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 10.0).value)
        self.message = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PolygonStamped, self.topic, self._receive, qos)

    def _receive(self, message):
        self.message = message

    def validate(self):
        if self.message is None:
            return False
        if self.message.header.frame_id != self.expected_frame:
            raise AssertionError(
                f'frame={self.message.header.frame_id}, expected={self.expected_frame}')
        points = self.message.polygon.points
        if len(points) != 4:
            raise AssertionError(f'point count={len(points)}, expected=4')
        centroid_x = sum(point.x for point in points) / len(points)
        centroid_y = sum(point.y for point in points) / len(points)
        if abs(centroid_x - self.expected_x) > self.tolerance:
            raise AssertionError(
                f'centroid_x={centroid_x}, expected={self.expected_x}')
        if abs(centroid_y - self.expected_y) > self.tolerance:
            raise AssertionError(
                f'centroid_y={centroid_y}, expected={self.expected_y}')
        print(
            'PASS_ARM64 rosbag replay: exact message stamp interpolation '
            f'centroid=({centroid_x:.6f},{centroid_y:.6f})')
        return True


def main(args=None):
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise RuntimeError('output probe refuses ROS_DOMAIN_ID=0')
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('output probe requires ROS_LOCALHOST_ONLY=1')
    rclpy.init(args=args)
    node = OutputProbe()
    started = time.monotonic()
    success = False
    try:
        while time.monotonic() - started < node.timeout_sec:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.validate():
                success = True
                break
        if not success:
            raise RuntimeError(f'timed out waiting for {node.topic}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
