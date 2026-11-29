"""
Crop C1 useless FOV and stitch the useful 180 into one LaserScan.

Measured washbot mount (2026-08-14):
  - Useless half (arrow back / housing): |theta| <= pi/2 in driver frame
  - Useful half (arrow side):             |theta| >  pi/2

This node keeps the useful rays, remaps theta' = wrap(theta - pi) so the
useful half becomes a contiguous [-pi/2, +pi/2] scan with theta'=0 on the
arrow, then republishes. Pair with rplidar_link yaw = pi/2 so frame +X =
base_link +Y (left / arrow) matches LaserScan angle 0 (see
docs/C1_LIDAR_ARROW_FOV.md).
"""

from __future__ import annotations

import math
from typing import List, Sequence, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def wrap_to_pi(angle: float) -> float:
    """Wrap angle to (-pi, pi]."""
    while angle <= -math.pi:
        angle += 2.0 * math.pi
    while angle > math.pi:
        angle -= 2.0 * math.pi
    return angle


def stitch_arrow_fov(
    ranges: Sequence[float],
    intensities: Sequence[float],
    angle_min: float,
    angle_increment: float,
) -> Tuple[List[float], List[float], float, float, float]:
    """
    Drop |theta|<=pi/2, shift by -pi, return sorted contiguous FOV.

    Returns
    -------
        (ranges, intensities, angle_min, angle_max, angle_increment)

    """
    n = len(ranges)
    has_intensity = len(intensities) == n
    kept: List[Tuple[float, float, float]] = []
    half_pi = math.pi * 0.5
    for index in range(n):
        theta = angle_min + index * angle_increment
        if abs(theta) <= half_pi:
            continue
        theta_p = wrap_to_pi(theta - math.pi)
        intensity = float(intensities[index]) if has_intensity else 0.0
        kept.append((theta_p, float(ranges[index]), intensity))

    if len(kept) < 2:
        raise ValueError('arrow FOV stitch needs at least 2 kept samples')

    kept.sort(key=lambda item: item[0])
    out_ranges = [item[1] for item in kept]
    out_intensities = [item[2] for item in kept] if has_intensity else []
    out_min = kept[0][0]
    out_max = kept[-1][0]
    out_inc = (out_max - out_min) / float(len(kept) - 1)
    return out_ranges, out_intensities, out_min, out_max, out_inc


class ScanFovStitch(Node):
    """Subscribe full C1 scan, publish stitched useful 180 scan."""

    def __init__(self) -> None:
        super().__init__('scan_fov_stitch')
        self.input_topic = str(
            self.declare_parameter('input_topic', '/scan_raw').value
        )
        self.output_topic = str(
            self.declare_parameter('output_topic', '/scan').value
        )
        self._pub = self.create_publisher(
            LaserScan, self.output_topic, qos_profile_sensor_data
        )
        self.create_subscription(
            LaserScan,
            self.input_topic,
            self._on_scan,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            f'scan_fov_stitch: {self.input_topic} -> {self.output_topic} '
            "(keep |θ|>π/2, θ'=θ-π)"
        )

    def _on_scan(self, msg: LaserScan) -> None:
        try:
            ranges, intensities, amin, amax, ainc = stitch_arrow_fov(
                msg.ranges,
                msg.intensities,
                msg.angle_min,
                msg.angle_increment,
            )
        except ValueError as exc:
            self.get_logger().warn(f'drop scan: {exc}')
            return

        out = LaserScan()
        out.header = msg.header
        out.angle_min = amin
        out.angle_max = amax
        out.angle_increment = ainc
        n = len(ranges)
        if n > 1 and msg.scan_time > 0.0:
            out.scan_time = msg.scan_time
            out.time_increment = msg.scan_time / float(n - 1)
        else:
            out.scan_time = msg.scan_time
            out.time_increment = msg.time_increment
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = ranges
        out.intensities = intensities
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScanFovStitch()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
