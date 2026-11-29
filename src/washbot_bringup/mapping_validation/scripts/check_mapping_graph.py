#!/usr/bin/env python3

"""Inspect Mapping topics, endpoints, nodes, and direct TF owners."""

import argparse
import os
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node


TOPIC_TYPES = {
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/wheel/odom': 'nav_msgs/msg/Odometry',
    '/odom': 'nav_msgs/msg/Odometry',
    '/map': 'nav_msgs/msg/OccupancyGrid',
}
SPEED_TOPICS = (
    '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_selected', '/cmd_vel_smoothed',
    '/cmd_vel_collision_safe', '/cmd_vel_final', '/cmd_vel_real_test',
)
TF_EDGES = (
    ('map', 'odom'),
    ('odom', 'base_footprint'),
    ('base_footprint', 'base_link'),
    ('base_link', 'rplidar_link'),
)


def isolated_environment():
    """Return whether the required ROS isolation variables are valid."""
    value = os.environ.get('ROS_DOMAIN_ID', '')
    return (
        value.isdigit()
        and 1 <= int(value) <= 232
        and os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    )


def normalized_node_names(node):
    """Return fully qualified discovered node names."""
    result = []
    for name, namespace in node.get_node_names_and_namespaces():
        prefix = namespace.rstrip('/')
        result.append(f'{prefix}/{name}' if prefix else f'/{name}')
    return result


def discover(node, duration):
    """Spin one graph node for a bounded discovery interval."""
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    return dict(node.get_topic_names_and_types())


def wait_for_topic(node, topic, timeout):
    """Wait for one topic using a single persistent discovery participant."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
        topics = dict(node.get_topic_names_and_types())
        if topic in topics:
            expected = TOPIC_TYPES.get(topic)
            if expected is None or expected in topics[topic]:
                print(f'PASS_STATIC topic_ready={topic}')
                return 0
    print(f'FAIL topic_missing {topic}')
    return 1


def tf_edge_count(parent, child):
    """Run the repository's direct-edge owner probe."""
    try:
        result = subprocess.run(
            [
                'ros2', 'run', 'washbot_base_driver', 'tf_edge_probe',
                parent, child,
            ],
            check=False,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=12,
        )
    except (OSError, subprocess.TimeoutExpired) as error:
        return None, str(error)
    match = re.match(r'^(\d+)\|', result.stdout.strip())
    if result.returncode != 0 or not match:
        detail = result.stderr.strip() or result.stdout.strip()
        return None, detail
    return int(match.group(1)), result.stdout.strip()


def inspect_graph(node, args):
    """Run the requested live graph contract and print evidence."""
    topics = discover(node, args.discovery_seconds)
    nodes = normalized_node_names(node)
    failures = 0

    duplicates = sorted({name for name in nodes if nodes.count(name) > 1})
    if duplicates:
        print('FAIL duplicate_nodes=' + ','.join(duplicates))
        failures += 1
    else:
        print('PASS_STATIC duplicate_nodes=0')

    required = {
        '/scan': args.expect_scan,
        '/odom': args.expect_odom,
        '/map': args.expect_map,
    }
    for name, expected_type in TOPIC_TYPES.items():
        types = topics.get(name, [])
        is_required = required.get(name, False)
        if not types:
            label = 'FAIL' if is_required else 'NOT_TESTED'
            print(f'{label} topic_absent={name}')
            failures += int(is_required)
            continue
        if expected_type not in types:
            print(
                f'FAIL topic_type={name} actual={types} '
                f'expected={expected_type}'
            )
            failures += 1
            continue
        publishers = len(node.get_publishers_info_by_topic(name))
        if publishers != 1:
            print(f'FAIL topic_publishers={name} count={publishers}')
            failures += 1
        else:
            print(
                f'PASS_STATIC topic={name} type={expected_type} '
                'publishers=1'
            )

    for name in SPEED_TOPICS:
        publishers = len(node.get_publishers_info_by_topic(name))
        if publishers:
            print(f'FAIL speed_publishers topic={name} count={publishers}')
            failures += 1

    if args.expect_complete_tf:
        for parent, child in TF_EDGES:
            count, detail = tf_edge_count(parent, child)
            if count != 1:
                shown_count = count if count is not None else 'unknown'
                print(
                    f'FAIL tf_edge={parent}->{child} count={shown_count} '
                    f'detail={detail}'
                )
                failures += 1
            else:
                print(f'PASS_STATIC tf_edge={parent}->{child} count=1')

    if failures:
        print(f'MAPPING_STACK_STATUS=FAIL failures={failures}')
        return 1
    print('MAPPING_STACK_STATUS=PASS_STATIC')
    return 0


def parse_args():
    """Parse diagnostic expectations."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--expect-scan', action='store_true')
    parser.add_argument('--expect-odom', action='store_true')
    parser.add_argument('--expect-map', action='store_true')
    parser.add_argument('--expect-complete-tf', action='store_true')
    parser.add_argument('--discovery-seconds', type=float, default=5.0)
    parser.add_argument('--wait-topic')
    parser.add_argument('--wait-timeout', type=float, default=30.0)
    return parser.parse_args()


def main():
    """Create one graph participant and run the requested checks."""
    args = parse_args()
    if not isolated_environment():
        print(
            'FAIL: ROS_DOMAIN_ID must be 1..232 and '
            'ROS_LOCALHOST_ONLY must be 1',
            file=sys.stderr,
        )
        return 2
    rclpy.init()
    node = Node('mapping_validation_graph_inspector')
    try:
        if args.wait_topic:
            return wait_for_topic(node, args.wait_topic, args.wait_timeout)
        return inspect_graph(node, args)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
