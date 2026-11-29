#!/usr/bin/env python3
# Copyright 2026 WashBot contributors
# SPDX-License-Identifier: Apache-2.0

"""Verify that the adapter delivers the complete Path to FollowPath."""

import os
import signal
import subprocess
import tempfile
import time

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path
import pytest
import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def _spin_until(node, predicate, timeout=10.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return True
    return False


def test_adapter_sends_path_and_never_publishes_velocity():
    domain_id = str(100 + os.getpid() % 100)
    os.environ['ROS_DOMAIN_ID'] = domain_id
    log_directory = tempfile.TemporaryDirectory(
        prefix='washbot_follow_path_', dir='/tmp')
    os.environ['ROS_LOG_DIR'] = log_directory.name
    rclpy.init()
    node = Node('fake_follow_path_test')
    received_goals = []

    def execute_callback(goal_handle):
        received_goals.append(goal_handle.request)
        feedback = FollowPath.Feedback()
        feedback.distance_to_goal = 0.5
        feedback.speed = 0.1
        goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return FollowPath.Result()

    action_server = ActionServer(
        node, FollowPath, '/follow_path', execute_callback=execute_callback)
    process = subprocess.Popen(
        [
            'ros2', 'run', 'washbot_decision', 'path_follower_adapter',
            '--ros-args', '-p', 'execution_enabled:=true',
        ],
        env=os.environ.copy(),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        start_new_session=True,
    )
    try:
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        path_publisher = node.create_publisher(
            Path, '/washbot_planner/path', latched_qos)
        statuses = []
        node.create_subscription(
            String, '/washbot_planner/execution_status',
            lambda message: statuses.append(message.data), latched_qos)
        execute_client = node.create_client(
            Trigger, '/washbot_planner/execute_path')

        assert _spin_until(
            node,
            lambda: path_publisher.get_subscription_count() == 1
            and execute_client.service_is_ready(),
        )
        path = Path()
        path.header.frame_id = 'odom'
        for x in (0.0, 0.1, 0.2, 0.0):
            pose = PoseStamped()
            pose.header.frame_id = 'odom'
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        path_publisher.publish(path)
        assert _spin_until(
            node, lambda: any(s.startswith('PATH_READY') for s in statuses))

        future = execute_client.call_async(Trigger.Request())
        assert _spin_until(node, future.done)
        response = future.result()
        assert response.success, response.message
        assert _spin_until(node, lambda: len(received_goals) == 2)
        assert len(received_goals[0].path.poses) == 2
        assert len(received_goals[1].path.poses) == 3
        assert (
            received_goals[0].path.poses[-1].pose.position.x
            == received_goals[1].path.poses[0].pose.position.x
        )
        for goal in received_goals:
            assert goal.controller_id == 'FollowPath'
            assert goal.goal_checker_id == 'general_goal_checker'
        assert _spin_until(
            node, lambda: 'SUCCEEDED segments=2' in statuses)

        open_path = Path()
        open_path.header.frame_id = 'odom'
        for x in (0.0, 0.1, 0.2, 0.3):
            pose = PoseStamped()
            pose.header.frame_id = 'odom'
            pose.pose.position.x = x
            pose.pose.orientation.w = 1.0
            open_path.poses.append(pose)
        statuses.clear()
        path_publisher.publish(open_path)
        assert _spin_until(
            node,
            lambda: any('PATH_READY poses=4' in status for status in statuses),
        )
        future = execute_client.call_async(Trigger.Request())
        assert _spin_until(node, future.done)
        assert future.result().success, future.result().message
        assert _spin_until(node, lambda: len(received_goals) == 3)
        assert len(received_goals[2].path.poses) == 4
        assert _spin_until(
            node, lambda: 'SUCCEEDED segments=1' in statuses)

        assert not node.get_publishers_info_by_topic('/cmd_vel')
        assert not node.get_publishers_info_by_topic('/cmd_vel_nav')
        assert not node.get_publishers_info_by_topic('/cmd_vel_final')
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
            pytest.fail(
                f'path_follower_adapter exited {process.returncode}: {output}')
        action_server.destroy()
        node.destroy_node()
        rclpy.shutdown()
        log_directory.cleanup()
