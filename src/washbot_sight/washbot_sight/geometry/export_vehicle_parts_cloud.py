#!/usr/bin/env python3
"""Export /washbot/map/vehicle_parts_cloud to PLY/PCD (service or latched topic)."""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger

from washbot_sight.geometry.cloud_export import (
    export_tagged_cloud,
    parse_tagged_pointcloud2,
)


def _parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--mode',
        choices=('service', 'topic'),
        default='service',
        help='service=call /washbot/semantic/export_cloud; topic=snapshot latched cloud',
    )
    parser.add_argument(
        '--service',
        default='/washbot/semantic/export_cloud',
    )
    parser.add_argument(
        '--topic',
        default='/washbot/map/vehicle_parts_cloud',
    )
    parser.add_argument(
        '--output-dir',
        default=str(Path('~/ros2_ws/maps/semantic/exports').expanduser()),
    )
    parser.add_argument('--formats', default='ply,pcd')
    parser.add_argument('--timeout', type=float, default=10.0)
    parser.add_argument('--stem', default='')
    return parser.parse_args(argv)


def _export_via_service(args: argparse.Namespace) -> int:
    rclpy.init()
    node = Node('export_vehicle_parts_cloud_client')
    client = node.create_client(Trigger, args.service)
    if not client.wait_for_service(timeout_sec=args.timeout):
        node.get_logger().error(f'service unavailable: {args.service}')
        node.destroy_node()
        rclpy.shutdown()
        return 2
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
    if not future.done() or future.result() is None:
        node.get_logger().error('export service call timed out')
        node.destroy_node()
        rclpy.shutdown()
        return 3
    result = future.result()
    node.destroy_node()
    rclpy.shutdown()
    if not result.success:
        print(f'[FAIL] {result.message}', file=sys.stderr)
        return 1
    print(f'[OK] {result.message}')
    return 0


def _export_via_topic(args: argparse.Namespace) -> int:
    rclpy.init()
    node = Node('export_vehicle_parts_cloud_topic')
    qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    got: list[PointCloud2] = []

    def _callback(message: PointCloud2) -> None:
        got.append(message)

    node.create_subscription(PointCloud2, args.topic, _callback, qos)
    deadline = time.time() + args.timeout
    while time.time() < deadline and not got and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
    if not got:
        node.get_logger().error(f'no PointCloud2 on {args.topic} within {args.timeout}s')
        node.destroy_node()
        rclpy.shutdown()
        return 2
    message = got[0]
    points, colors, tags = parse_tagged_pointcloud2(message)
    if len(points) == 0:
        node.get_logger().error('received empty cloud')
        node.destroy_node()
        rclpy.shutdown()
        return 1
    stem = args.stem or (
        f'vehicle_parts_{datetime.now().strftime("%Y%m%d_%H%M%S")}'
    )
    formats = [item.strip() for item in args.formats.split(',') if item.strip()]
    written = export_tagged_cloud(
        output_dir=args.output_dir,
        stem=stem,
        points=points,
        colors=colors,
        tags=tags,
        formats=formats,
        frame_id=message.header.frame_id or 'map',
        extra_meta={'source': 'topic', 'topic': args.topic},
    )
    node.destroy_node()
    rclpy.shutdown()
    print(f'[OK] {json.dumps(written, ensure_ascii=False)}')
    return 0


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(sys.argv[1:] if argv is None else argv)
    if args.mode == 'service':
        return _export_via_service(args)
    return _export_via_topic(args)


if __name__ == '__main__':
    raise SystemExit(main())
