#!/usr/bin/env python3
"""Publish a fixed NFC tag for bench when hardware is unavailable."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class NfcTagSimNode(Node):
    def __init__(self) -> None:
        super().__init__('nfc_tag_sim')
        self.declare_parameter('topic', '/washbot/station/nfc_tag')
        self.declare_parameter('tag_id', 'bay_start')
        self.declare_parameter('publish_hz', 2.0)
        topic = str(self.get_parameter('topic').value)
        self.tag_id = str(self.get_parameter('tag_id').value)
        self.pub = self.create_publisher(String, topic, 10)
        rate = float(self.get_parameter('publish_hz').value)
        self.create_timer(max(1.0 / rate, 0.1), self._publish)
        self.get_logger().info('nfc_tag_sim publishing %s on %s' % (self.tag_id, topic))

    def _publish(self) -> None:
        message = String()
        message.data = self.tag_id
        self.pub.publish(message)


def main(args=None) -> int:
    rclpy.init(args=args)
    node = NfcTagSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
