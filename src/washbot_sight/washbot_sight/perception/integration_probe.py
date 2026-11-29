"""Synthetic publisher/probe for Planner and Mapping integration tests."""

from __future__ import annotations

import math
import os
import time

import rclpy
from geometry_msgs.msg import Point32, PolygonStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster


MOTION_TOPICS = (
    '/cmd_vel',
    '/cmd_vel_nav',
    '/cmd_vel_final',
    '/cmd_vel_real_test',
)


class IntegrationProbe(Node):
    def __init__(self):
        super().__init__('perception_integration_probe')
        self.mode = str(self.declare_parameter('mode', 'planner').value)
        self.input_topic = str(self.declare_parameter(
            'input_topic', '/washbot/perception/test/vehicle_polygon_camera').value)
        self.output_topic = str(self.declare_parameter(
            'output_topic', '/washbot/perception/test/vehicle_polygon_map').value)
        self.source_frame = str(self.declare_parameter(
            'source_frame', 'test_camera_optical_frame').value)
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 20.0).value)
        if self.mode not in ('planner', 'mapping'):
            raise ValueError('mode must be planner or mapping')
        default_delay = 3.0 if self.mode == 'mapping' else 0.0
        self.input_stamp_delay_sec = float(self.declare_parameter(
            'input_stamp_delay_sec', default_delay).value)
        if self.input_stamp_delay_sec < 0.0:
            raise ValueError('input_stamp_delay_sec must be non-negative')
        if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
            raise RuntimeError('integration probe refuses ROS_DOMAIN_ID=0')
        if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('integration probe requires ROS_LOCALHOST_ONLY=1')

        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.polygon_publisher = self.create_publisher(
            PolygonStamped, self.input_topic, reliable)
        self.odom_publisher = self.create_publisher(
            Odometry, '/odom', qos_profile_sensor_data)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self.path_messages = []
        self.polygon_messages = []
        self.create_subscription(
            Path, '/washbot_planner/path', self.path_messages.append, reliable)
        self.create_subscription(
            PolygonStamped,
            self.output_topic,
            self.polygon_messages.append,
            reliable,
        )
        self.started = time.monotonic()
        self.timer = self.create_timer(0.1, self.publish_fixture)

    def publish_fixture(self):
        now_time = self.get_clock().now()
        now = now_time.to_msg()
        acquisition_stamp = (
            now_time - Duration(seconds=self.input_stamp_delay_sec)).to_msg()
        transform = TransformStamped()
        transform.header.stamp = now
        transform.child_frame_id = self.source_frame
        transform.transform.rotation.w = 1.0
        if self.mode == 'planner':
            transform.header.frame_id = 'odom'
            transform.transform.translation.x = 2.0
            transform.transform.translation.y = 1.0
        else:
            transform.header.frame_id = 'base_link'
            # SIMULATED / TEST ONLY. This is not a real camera calibration.
            transform.transform.translation.x = 0.2
            transform.transform.translation.z = 0.3
        self.static_broadcaster.sendTransform(transform)

        polygon = PolygonStamped()
        # Simulate a model that preserves its source image acquisition stamp
        # while publishing only after inference completes.
        polygon.header.stamp = acquisition_stamp
        polygon.header.frame_id = self.source_frame
        polygon.polygon.points = [
            Point32(x=0.0, y=0.0, z=0.0),
            Point32(x=4.8, y=0.0, z=0.0),
            Point32(x=4.8, y=2.0, z=0.0),
            Point32(x=0.0, y=2.0, z=0.0),
        ]
        self.polygon_publisher.publish(polygon)

        if self.mode == 'planner':
            odom = Odometry()
            odom.header.stamp = now
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.orientation.w = 1.0
            self.odom_publisher.publish(odom)

    def assert_no_motion_publishers(self):
        active = []
        for topic in MOTION_TOPICS:
            publishers = self.get_publishers_info_by_topic(topic)
            if publishers:
                active.append(f'{topic}:{len(publishers)}')
        if active:
            raise AssertionError(
                'motion publishers exist in isolated test domain: ' + ','.join(active))

    def evaluate(self) -> bool:
        self.assert_no_motion_publishers()
        if self.mode == 'planner':
            usable = [message for message in self.path_messages
                      if message.header.frame_id == 'odom'
                      and len(message.poses) >= 20]
            if usable:
                print(
                    'PASS_ARM64 planner integration: transformed odom polygon '
                    f'produced Path poses={len(usable[-1].poses)}; no Planner source change')
                return True
        else:
            usable = [message for message in self.polygon_messages
                      if message.header.frame_id == 'map'
                      and len(message.polygon.points) == 4]
            if len(usable) >= 3:
                centroids = []
                for message in usable[-5:]:
                    points = message.polygon.points
                    centroids.append((
                        sum(point.x for point in points) / len(points),
                        sum(point.y for point in points) / len(points),
                    ))
                center_x = sum(value[0] for value in centroids) / len(centroids)
                center_y = sum(value[1] for value in centroids) / len(centroids)
                jitter = max(math.hypot(x - center_x, y - center_y)
                             for x, y in centroids)
                if jitter <= 0.05:
                    print(
                        'PASS_ARM64 Mapping validation integration: camera metric '
                        f'Polygon -> map, samples={len(centroids)}, '
                        f'centroid_max_jitter={jitter:.6f}m')
                    return True
        return False


def main(args=None):
    rclpy.init(args=args)
    node = IntegrationProbe()
    result = False
    try:
        while rclpy.ok() and time.monotonic() - node.started < node.timeout_sec:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.evaluate():
                result = True
                break
        if not result:
            raise RuntimeError(
                f'{node.mode} integration timed out: '
                f'paths={len(node.path_messages)} '
                f'polygons={len(node.polygon_messages)}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
