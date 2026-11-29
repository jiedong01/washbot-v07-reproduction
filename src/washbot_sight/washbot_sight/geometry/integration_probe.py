"""Acceptance probe for geometry-only, TF, and planning-only chains."""

from __future__ import annotations

import math
import os
import time

import rclpy
from geometry_msgs.msg import PolygonStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image

from .image_codec import stamp_to_nanoseconds


MOTION_TOPICS = (
    '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_final', '/cmd_vel_real_test')


class VisionGeometryProbe(Node):
    def __init__(self):
        super().__init__('vision_geometry_probe')
        if os.environ.get('ROS_DOMAIN_ID', '0') == '0' \
                or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('probe requires an isolated local-only ROS domain')
        self.mode = str(self.declare_parameter('mode', 'geometry').value)
        if self.mode not in ('geometry', 'tf', 'planner'):
            raise ValueError('mode must be geometry, tf, or planner')
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 20.0).value)
        self.odom_topic = str(self.declare_parameter(
            'odom_polygon_topic',
            '/washbot/perception/test/vehicle_polygon_odom').value)
        self.mask_stamps: set[int] = set()
        self.camera_polygons = []
        self.odom_polygons = []
        self.paths = []
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(
            Image,
            '/washbot/perception/test/vehicle_mask',
            self._mask,
            qos_profile_sensor_data,
        )
        self.create_subscription(
            PolygonStamped,
            '/washbot/perception/vehicle_polygon_camera',
            self.camera_polygons.append,
            reliable,
        )
        self.create_subscription(
            PolygonStamped,
            self.odom_topic,
            self.odom_polygons.append,
            reliable,
        )
        self.create_subscription(
            Path, '/washbot_planner/path', self.paths.append, reliable)
        self.started = time.monotonic()

    def _mask(self, message):
        self.mask_stamps.add(stamp_to_nanoseconds(message.header.stamp))
        if len(self.mask_stamps) > 100:
            self.mask_stamps = set(sorted(self.mask_stamps)[-50:])

    @staticmethod
    def _area_xy(message):
        points = message.polygon.points
        return abs(0.5 * sum(
            points[index].x * points[(index + 1) % len(points)].y
            - points[(index + 1) % len(points)].x * points[index].y
            for index in range(len(points))))

    def assert_no_motion_publishers(self):
        active = []
        for topic in MOTION_TOPICS:
            infos = self.get_publishers_info_by_topic(topic)
            if infos:
                active.append(f'{topic}:{len(infos)}')
        if active:
            raise AssertionError('motion publishers detected: ' + ','.join(active))

    def evaluate(self) -> bool:
        self.assert_no_motion_publishers()
        camera = [
            message for message in self.camera_polygons
            if message.header.frame_id == 'test_camera_color_optical_frame'
            and len(message.polygon.points) >= 3
            and stamp_to_nanoseconds(message.header.stamp) in self.mask_stamps
            and 8.5 <= self._area_xy(message) <= 10.5
        ]
        if not camera:
            return False
        if self.mode == 'geometry':
            print(
                'PASS_ARM64 geometry: source stamp preserved, '
                f'camera polygon points={len(camera[-1].polygon.points)} '
                f'area={self._area_xy(camera[-1]):.6f}m2')
            return True
        odom = [
            message for message in self.odom_polygons
            if message.header.frame_id == 'odom'
            and stamp_to_nanoseconds(message.header.stamp) in self.mask_stamps
            and len(message.polygon.points) >= 3
        ]
        if not odom:
            return False
        if self.mode == 'tf':
            print('PASS_ARM64 TF integration: camera metric polygon -> odom; stamp preserved')
            return True
        usable_paths = [message for message in self.paths
                        if message.header.frame_id == 'odom'
                        and len(message.poses) >= 20]
        if usable_paths:
            print(
                'PASS_ARM64 Planner E2E: mask -> metric camera polygon -> '
                f'odom -> Path poses={len(usable_paths[-1].poses)}')
            return True
        return False


def main(args=None):
    rclpy.init(args=args)
    node = VisionGeometryProbe()
    passed = False
    try:
        while time.monotonic() - node.started < node.timeout_sec:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.evaluate():
                passed = True
                break
        if not passed:
            raise RuntimeError(
                f'{node.mode} timed out: camera={len(node.camera_polygons)} '
                f'odom={len(node.odom_polygons)} paths={len(node.paths)}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
