#!/usr/bin/env python3
# Copyright 2026 WashBot contributors
# SPDX-License-Identifier: Apache-2.0

"""ROS interface smoke test for polygon -> Path and safe invalid input."""

import math
import os
import signal
import subprocess
import tempfile
import time

from geometry_msgs.msg import Point32, PolygonStamped
from nav_msgs.msg import Odometry, Path
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def _wait(node, predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def test_polygon_to_path_and_invalid_input():
    domain_id = str(100 + os.getpid() % 100)
    os.environ['ROS_DOMAIN_ID'] = domain_id
    log_directory = tempfile.TemporaryDirectory(
        prefix='washbot_planner_interface_', dir='/tmp')
    os.environ['ROS_LOG_DIR'] = log_directory.name
    rclpy.init()
    node = Node('planner_interface_test')
    process = subprocess.Popen(
        [
            'ros2', 'run', 'washbot_mapping', 'planner_node', '--ros-args',
            '-p', 'frame_id:=odom',
            '-p', 'wash_distance:=0.6',
            '-p', 'waypoint_spacing:=0.1',
            '-p', 'corner_radius:=0.3',
            '-p', 'path_direction:=clockwise',
        ],
        env=os.environ.copy(),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        polygon_publisher = node.create_publisher(
            PolygonStamped, '/washbot_planner/vehicle_polygon', 10)
        odom_publisher = node.create_publisher(Odometry, '/odom', 10)
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        received_paths = []
        statuses = []
        node.create_subscription(
            Path, '/washbot_planner/path', received_paths.append, latched_qos)
        node.create_subscription(
            String, '/washbot_planner/status',
            lambda message: statuses.append(message.data), latched_qos)

        assert _wait(
            node,
            lambda: polygon_publisher.get_subscription_count() == 1
            and odom_publisher.get_subscription_count() == 1,
        )

        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.pose.pose.position.x = -0.62
        odom.pose.pose.position.y = 0.25
        odom.pose.pose.orientation.w = 1.0
        polygon = PolygonStamped()
        polygon.header.frame_id = 'odom'
        polygon.polygon.points = [
            Point32(x=0.0, y=0.0),
            Point32(x=4.8, y=0.0),
            Point32(x=4.8, y=2.0),
            Point32(x=0.0, y=2.0),
        ]
        for _ in range(5):
            stamp = node.get_clock().now().to_msg()
            odom.header.stamp = stamp
            polygon.header.stamp = stamp
            odom_publisher.publish(odom)
            polygon_publisher.publish(polygon)
            rclpy.spin_once(node, timeout_sec=0.1)

        assert _wait(node, lambda: any(path.poses for path in received_paths))
        path = next(path for path in reversed(received_paths) if path.poses)
        assert path.header.frame_id == 'odom'
        assert len(path.poses) > 100
        first = path.poses[0].pose.position
        last = path.poses[-1].pose.position
        assert math.hypot(first.x - last.x, first.y - last.y) < 1.0e-8
        assert math.hypot(first.x + 0.62, first.y - 0.25) < 0.12
        for current, following in zip(path.poses, path.poses[1:]):
            distance = math.hypot(
                current.pose.position.x - following.pose.position.x,
                current.pose.position.y - following.pose.position.y,
            )
            assert distance <= 0.10001
            quaternion = current.pose.orientation
            quaternion_norm = (
                quaternion.z * quaternion.z
                + quaternion.w * quaternion.w
            )
            assert abs(quaternion_norm - 1.0) < 1.0e-6
        assert any(value.startswith('OK ') for value in statuses)

        invalid = PolygonStamped()
        invalid.header.frame_id = 'odom'
        invalid.polygon.points = [
            Point32(x=0.0, y=0.0),
            Point32(x=1.0, y=1.0),
            Point32(x=0.0, y=1.0),
            Point32(x=1.0, y=0.0),
        ]
        polygon_publisher.publish(invalid)
        assert _wait(
            node,
            lambda: any(value.startswith('ERROR ') for value in statuses),
        )
        assert _wait(
            node, lambda: received_paths and not received_paths[-1].poses)
        assert not node.get_publishers_info_by_topic('/cmd_vel')
        assert not node.get_publishers_info_by_topic('/cmd_vel_nav')
    finally:
        try:
            os.killpg(process.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=5)
        if process.returncode not in (0, -15):
            output = process.stdout.read() if process.stdout else ''
            pytest.fail(f'planner_node exited {process.returncode}: {output}')
        node.destroy_node()
        rclpy.shutdown()
        log_directory.cleanup()
