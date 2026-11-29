"""Report centroid, vertex, area, and orientation jitter for one polygon topic."""

from __future__ import annotations

import json
import math
import os
import statistics
import time

import rclpy
from geometry_msgs.msg import PolygonStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class PolygonStability(Node):
    def __init__(self):
        super().__init__('polygon_stability')
        self.topic = str(self.declare_parameter(
            'topic', '/washbot/perception/vehicle_polygon_transformed').value)
        self.sample_count = int(self.declare_parameter('sample_count', 30).value)
        self.timeout_sec = float(self.declare_parameter('timeout_sec', 30.0).value)
        if self.sample_count < 2:
            raise ValueError('sample_count must be >= 2')
        self.samples = []
        self.rejected_vertex_count = 0
        self.reference_point_count = None
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(PolygonStamped, self.topic, self._receive, qos)

    def _receive(self, message):
        points = [(float(p.x), float(p.y), float(p.z))
                  for p in message.polygon.points]
        if self.reference_point_count is None:
            self.reference_point_count = len(points)
        if len(points) != self.reference_point_count or len(points) < 3:
            self.rejected_vertex_count += 1
            return
        self.samples.append(points)

    def report(self):
        centroids = []
        areas = []
        orientations = []
        for points in self.samples:
            centroids.append((
                sum(p[0] for p in points) / len(points),
                sum(p[1] for p in points) / len(points),
            ))
            twice_area = 0.0
            for index, point in enumerate(points):
                following = points[(index + 1) % len(points)]
                twice_area += point[0] * following[1] - following[0] * point[1]
            areas.append(abs(twice_area) * 0.5)
            first = points[0]
            second = points[1]
            orientations.append(math.atan2(
                second[1] - first[1], second[0] - first[0]))

        mean_points = []
        for index in range(self.reference_point_count):
            mean_points.append(tuple(
                sum(sample[index][axis] for sample in self.samples)
                / len(self.samples)
                for axis in range(3)
            ))
        vertex_errors = []
        for sample in self.samples:
            for point, mean_point in zip(sample, mean_points):
                vertex_errors.append(math.sqrt(sum(
                    (point[axis] - mean_point[axis]) ** 2 for axis in range(3))))

        mean_sin = sum(math.sin(value) for value in orientations) / len(orientations)
        mean_cos = sum(math.cos(value) for value in orientations) / len(orientations)
        resultant = max(math.hypot(mean_sin, mean_cos), 1e-12)
        result = {
            'status': 'PASS_OFFLINE',
            'topic': self.topic,
            'samples': len(self.samples),
            'point_count': self.reference_point_count,
            'rejected_vertex_count': self.rejected_vertex_count,
            'centroid_x_std_m': statistics.pstdev(value[0] for value in centroids),
            'centroid_y_std_m': statistics.pstdev(value[1] for value in centroids),
            'vertex_rms_jitter_m': math.sqrt(
                sum(value * value for value in vertex_errors) / len(vertex_errors)),
            'area_std_m2': statistics.pstdev(areas),
            'orientation_circular_std_rad': math.sqrt(max(0.0, -2.0 * math.log(resultant))),
        }
        print(json.dumps(result, indent=2, sort_keys=True))


def main(args=None):
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise RuntimeError('stability probe refuses ROS_DOMAIN_ID=0')
    rclpy.init(args=args)
    node = PolygonStability()
    started = time.monotonic()
    try:
        while len(node.samples) < node.sample_count:
            if time.monotonic() - started > node.timeout_sec:
                raise RuntimeError(
                    f'timed out with {len(node.samples)}/{node.sample_count} samples')
            rclpy.spin_once(node, timeout_sec=0.1)
        node.report()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
