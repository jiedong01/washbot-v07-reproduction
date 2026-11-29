#!/usr/bin/env python3

"""Publish stationary synthetic scan and odometry for offline tests."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class SyntheticMappingFixture(Node):
    """Publish a deterministic rectangular-room observation without motion."""

    def __init__(self):
        """Create fixture publishers and a 10 Hz timer."""
        super().__init__('synthetic_mapping_fixture')
        self.scan_publisher = self.create_publisher(
            LaserScan, '/scan', qos_profile_sensor_data
        )
        self.odom_publisher = self.create_publisher(
            Odometry, '/wheel/odom', 10
        )
        self.timer = self.create_timer(0.1, self.publish_fixture)

    @staticmethod
    def ranges():
        """Return ideal ranges for a 180° forward FOV in a 6 m by 4 m room."""
        values = []
        count = 180
        for index in range(count):
            # Stitched C1 FOV: angle in [-pi/2, +pi/2], 0 = arrow / +X
            angle = -math.pi / 2.0 + (math.pi * index / max(count - 1, 1))
            x_distance = 3.0 / max(abs(math.cos(angle)), 1e-6)
            y_distance = 2.0 / max(abs(math.sin(angle)), 1e-6)
            values.append(min(x_distance, y_distance))
        return values

    def publish_fixture(self):
        """Publish one time-aligned scan and zero-velocity odometry sample."""
        stamp = self.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'rplidar_link'
        scan.angle_min = -math.pi / 2.0
        scan.angle_max = math.pi / 2.0
        count = 180
        scan.angle_increment = math.pi / float(count - 1)
        scan.time_increment = 0.1 / float(count)
        scan.scan_time = 0.1
        scan.range_min = 0.05
        scan.range_max = 16.0
        scan.ranges = self.ranges()
        self.scan_publisher.publish(scan)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.orientation.w = 1.0
        odom.pose.covariance[0] = 0.05
        odom.pose.covariance[7] = 0.05
        odom.pose.covariance[35] = 0.10
        odom.twist.covariance[0] = 0.05
        odom.twist.covariance[35] = 0.10
        self.odom_publisher.publish(odom)


def main(args=None):
    """Run the fixture until interrupted by the validation harness."""
    rclpy.init(args=args)
    node = SyntheticMappingFixture()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
