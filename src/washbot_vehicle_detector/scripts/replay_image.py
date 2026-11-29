#!/usr/bin/env python3
"""Publish a static actual photo at 1 Hz. This is explicitly image replay."""
import argparse

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("image")
    parser.add_argument("--topic", default="/washbot/camera/color/image_raw")
    args, ros_args = parser.parse_known_args()
    image = cv2.imread(args.image)
    if image is None:
        raise ValueError("Cannot read image: " + args.image)
    rclpy.init(args=ros_args)
    node = Node("vehicle_photo_replay")
    publisher = node.create_publisher(Image, args.topic, qos_profile_sensor_data)
    message = CvBridge().cv2_to_imgmsg(image, encoding="bgr8")
    message.header.frame_id = "vehicle_test_image_replay"

    def publish():
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)

    node.create_timer(1.0, publish)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
