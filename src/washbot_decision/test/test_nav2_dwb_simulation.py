#!/usr/bin/env python3
# Copyright 2026 WashBot contributors
# SPDX-License-Identifier: Apache-2.0

"""Run polygon -> Path -> production DWB plugin in a kinematic simulation."""

import math
import os
from pathlib import Path as FilesystemPath
import signal
import subprocess
import tempfile
import time

from geometry_msgs.msg import PolygonStamped, TransformStamped, Twist
from geometry_msgs.msg import Point32
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry, Path
import pytest
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster


def _spin_until(node, predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if predicate():
            return True
    return False


def _quaternion_from_yaw(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class DifferentialDriveSimulation(Node):
    """Publish odom/TF/clear scan and integrate only Nav2's cmd_vel_nav."""

    def __init__(self):
        super().__init__('washbot_dwb_kinematic_sim')
        self.x = -0.23
        self.y = -0.10
        self.yaw = 0.0
        self.linear = 0.0
        self.angular = 0.0
        self.travel = 0.0
        self.command_count = 0
        self.last_update = time.monotonic()
        self.odom_publisher = self.create_publisher(Odometry, '/odom', 10)
        sensor_qos = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.scan_publisher = self.create_publisher(
            LaserScan, '/scan', sensor_qos)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_cmd, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.timer = self.create_timer(0.02, self._update)

    def _on_cmd(self, message):
        self.linear = message.linear.x
        self.angular = message.angular.z
        self.command_count += 1

    def set_pose_from_path(self, path):
        pose = path.poses[0].pose
        self.x = pose.position.x
        self.y = pose.position.y
        self.yaw = 2.0 * math.atan2(
            pose.orientation.z, pose.orientation.w)
        self.linear = 0.0
        self.angular = 0.0
        self.last_update = time.monotonic()

    def _update(self):
        now_monotonic = time.monotonic()
        dt = min(now_monotonic - self.last_update, 0.1)
        self.last_update = now_monotonic
        self.x += self.linear * math.cos(self.yaw) * dt
        self.y += self.linear * math.sin(self.yaw) * dt
        self.yaw += self.angular * dt
        self.travel += abs(self.linear) * dt

        now = self.get_clock().now().to_msg()
        quaternion_z, quaternion_w = _quaternion_from_yaw(self.yaw)
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = quaternion_z
        odom.pose.pose.orientation.w = quaternion_w
        odom.twist.twist.linear.x = self.linear
        odom.twist.twist.angular.z = self.angular
        self.odom_publisher.publish(odom)

        transform = TransformStamped()
        transform.header.stamp = now
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = quaternion_z
        transform.transform.rotation.w = quaternion_w
        self.tf_broadcaster.sendTransform(transform)

        # Match real C1 stitched /scan: ~±90° arrow FOV (see C1_LIDAR_ARROW_FOV.md).
        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = 'base_link'
        scan.angle_min = -math.pi / 2.0
        scan.angle_max = math.pi / 2.0
        count = 181
        scan.angle_increment = math.pi / float(count - 1)
        scan.time_increment = 0.0
        scan.scan_time = 0.02
        scan.range_min = 0.05
        scan.range_max = 10.0
        scan.ranges = [float('inf')] * count
        self.scan_publisher.publish(scan)


def _change_lifecycle_state(node, transition_id, timeout=15.0):
    client = node.create_client(
        ChangeState, '/controller_server/change_state')
    assert _spin_until(node, client.service_is_ready, timeout)
    request = ChangeState.Request()
    request.transition.id = transition_id
    future = client.call_async(request)
    assert _spin_until(node, future.done, timeout)
    assert future.result().success
    node.destroy_client(client)


def _terminate(process):
    # ros2 run may leave its executable child alive if only the CLI parent is
    # terminated. Each process gets a private group so cleanup reaches both.
    try:
        os.killpg(process.pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
    try:
        process.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait(timeout=5)


def test_polygon_path_executes_through_existing_dwb_controller():
    domain_id = str(120 + os.getpid() % 80)
    os.environ['ROS_DOMAIN_ID'] = domain_id
    log_directory = tempfile.TemporaryDirectory(
        prefix='washbot_dwb_sim_', dir='/tmp')
    os.environ['ROS_LOG_DIR'] = log_directory.name
    package_root = FilesystemPath(__file__).resolve().parents[1]
    config = package_root / 'planner' / 'config' / 'nav2_dwb_sim_test.yaml'

    rclpy.init()
    node = DifferentialDriveSimulation()
    common_env = os.environ.copy()
    processes = [
        subprocess.Popen(
            [
                'ros2', 'run', 'nav2_controller', 'controller_server',
                '--ros-args', '--params-file', str(config),
                '-r', 'cmd_vel:=/cmd_vel_nav',
            ],
            env=common_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        ),
        subprocess.Popen(
            [
                'ros2', 'run', 'washbot_decision', 'planner_node',
                '--ros-args', '-p', 'frame_id:=odom',
                '-p', 'wash_distance:=0.08',
                '-p', 'waypoint_spacing:=0.04',
                '-p', 'corner_radius:=0.06',
                '-p', 'path_direction:=clockwise',
            ],
            env=common_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        ),
        subprocess.Popen(
            [
                'ros2', 'run', 'washbot_decision',
                'path_follower_adapter', '--ros-args',
                '-p', 'execution_enabled:=true',
            ],
            env=common_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            start_new_session=True,
        ),
    ]
    try:
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        polygon_publisher = node.create_publisher(
            PolygonStamped, '/washbot_planner/vehicle_polygon', latched_qos)
        planned_paths = []
        execution_statuses = []
        node.create_subscription(
            Path, '/washbot_planner/path',
            lambda message: planned_paths.append(message), latched_qos)
        node.create_subscription(
            String, '/washbot_planner/execution_status',
            lambda message: execution_statuses.append(message.data),
            latched_qos)
        execute_client = node.create_client(
            Trigger, '/washbot_planner/execute_path')

        # Keep TF, odom and scan alive while discovery and lifecycle configure.
        assert _spin_until(
            node,
            lambda: polygon_publisher.get_subscription_count() == 1
            and execute_client.service_is_ready(),
            15.0,
        )
        polygon = PolygonStamped()
        polygon.header.stamp = node.get_clock().now().to_msg()
        polygon.header.frame_id = 'odom'
        polygon.polygon.points = [
            Point32(x=-0.15, y=-0.10),
            Point32(x=0.15, y=-0.10),
            Point32(x=0.15, y=0.10),
            Point32(x=-0.15, y=0.10),
        ]
        polygon_publisher.publish(polygon)
        assert _spin_until(node, lambda: bool(planned_paths), 10.0)
        path = planned_paths[-1]
        assert path.header.frame_id == 'odom'
        assert len(path.poses) > 20
        node.set_pose_from_path(path)
        assert _spin_until(node, lambda: False, 0.5) is False

        _change_lifecycle_state(
            node, Transition.TRANSITION_CONFIGURE, 20.0)
        _change_lifecycle_state(
            node, Transition.TRANSITION_ACTIVATE, 15.0)
        assert _spin_until(
            node,
            lambda: any('PATH_READY' in status
                        for status in execution_statuses),
            5.0,
        )
        # Allow action discovery after activation before the adapter's 500 ms
        # availability guard is exercised.
        assert _spin_until(node, lambda: False, 1.0) is False
        future = execute_client.call_async(Trigger.Request())
        assert _spin_until(node, future.done, 5.0)
        assert future.result().success, future.result().message
        assert _spin_until(
            node,
            lambda: 'SUCCEEDED segments=2' in execution_statuses,
            65.0,
        ), execution_statuses[-10:]

        assert node.command_count > 20
        assert node.travel > 0.7
        assert any('GOAL_ACCEPTED segment=1/2' in status
                   for status in execution_statuses)
        assert any('GOAL_ACCEPTED segment=2/2' in status
                   for status in execution_statuses)
        assert not node.get_publishers_info_by_topic('/cmd_vel')
        assert not node.get_publishers_info_by_topic('/cmd_vel_final')
        assert not node.get_publishers_info_by_topic('/cmd_vel_real_test')
    finally:
        for process in reversed(processes):
            _terminate(process)
        failures = []
        for process in processes:
            if process.returncode not in (0, -15):
                output = process.stdout.read() if process.stdout else ''
                failures.append(
                    f'{process.args[2:5]} exited {process.returncode}: {output}')
        node.destroy_node()
        rclpy.shutdown()
        log_directory.cleanup()
        if failures:
            pytest.fail('\n'.join(failures))
