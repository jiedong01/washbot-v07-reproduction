"""Publish a deterministic mask/aligned-depth/CameraInfo acquisition context."""

from __future__ import annotations

import os

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster


FRAME = 'test_camera_color_optical_frame'


class SyntheticGeometrySource(Node):
    def __init__(self):
        super().__init__('synthetic_geometry_source')
        if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
            raise RuntimeError('synthetic source refuses ROS_DOMAIN_ID=0')
        if os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('synthetic source requires ROS_LOCALHOST_ONLY=1')
        self.mask_topic = str(self.declare_parameter(
            'mask_topic', '/washbot/perception/test/vehicle_mask').value)
        self.depth_topic = str(self.declare_parameter(
            'depth_topic', '/washbot/perception/test/aligned_depth').value)
        self.camera_info_topic = str(self.declare_parameter(
            'camera_info_topic', '/washbot/perception/test/camera_info').value)
        self.inference_delay_ms = float(self.declare_parameter(
            'inference_delay_ms', 100.0).value)
        self.mask_publisher = self.create_publisher(
            Image, self.mask_topic, qos_profile_sensor_data)
        self.depth_publisher = self.create_publisher(
            Image, self.depth_topic, qos_profile_sensor_data)
        self.info_publisher = self.create_publisher(
            CameraInfo, self.camera_info_topic, qos_profile_sensor_data)
        self.odom_publisher = self.create_publisher(
            Odometry, '/odom', qos_profile_sensor_data)
        self.static_broadcaster = StaticTransformBroadcaster(self)
        self._publish_test_transform()
        self.timer = self.create_timer(0.25, self.publish_context)

    def _publish_test_transform(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = FRAME
        transform.transform.translation.x = 2.0
        transform.transform.translation.y = 1.0
        transform.transform.rotation.w = 1.0
        self.static_broadcaster.sendTransform(transform)

    def publish_context(self):
        acquisition = self.get_clock().now() - Duration(
            nanoseconds=int(self.inference_delay_ms * 1_000_000.0))
        stamp = acquisition.to_msg()
        width = 640
        height = 640
        mask = np.zeros((height, width), dtype=np.uint8)
        mask[310:331, 296:345] = 1
        # Small fragments must not beat the valid vehicle component.
        mask[30:35, 30:35] = 1
        mask[590:595, 500:505] = 1
        depth = np.zeros((height, width), dtype=np.uint16)
        depth[308:333, 294:347] = 10_000
        # One wrong center sample is suppressed by the 5x5 median.
        depth[320, 320] = 14_000

        mask_message = Image()
        mask_message.header.stamp = stamp
        mask_message.header.frame_id = FRAME
        mask_message.width = width
        mask_message.height = height
        mask_message.encoding = 'mono8'
        mask_message.step = width
        mask_message.data = mask.tobytes()

        depth_message = Image()
        depth_message.header = mask_message.header
        depth_message.width = width
        depth_message.height = height
        depth_message.encoding = '16UC1'
        depth_message.step = width * 2
        depth_message.data = depth.tobytes()

        info = CameraInfo()
        info.header = mask_message.header
        info.width = width
        info.height = height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [100.0, 0.0, 320.0, 0.0, 100.0, 320.0, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [100.0, 0.0, 320.0, 0.0,
                  0.0, 100.0, 320.0, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        self.mask_publisher.publish(mask_message)
        self.depth_publisher.publish(depth_message)
        self.info_publisher.publish(info)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.orientation.w = 1.0
        self.odom_publisher.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = SyntheticGeometrySource()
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
