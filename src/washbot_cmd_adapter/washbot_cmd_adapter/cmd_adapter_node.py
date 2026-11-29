#!/usr/bin/env python3
import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from washbot_msgs.msg import MotionCommand


class CmdAdapterNode(Node):
    def __init__(self):
        super().__init__('washbot_cmd_adapter')

        self.declare_parameter('holonomic', False)
        self.declare_parameter('timeout_ms', 500)
        self.declare_parameter('min_speed_hold_angle', 0.001)

        self.holonomic = bool(self.get_parameter('holonomic').value)
        self.timeout_ms = int(self.get_parameter('timeout_ms').value)
        self.min_speed_hold_angle = float(
            self.get_parameter('min_speed_hold_angle').value
        )

        self.seq = 0
        self.last_angle = 0.0

        self.sub_cmd_vel = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.pub_cmd_motion = self.create_publisher(
            MotionCommand,
            '/base/cmd_motion',
            10
        )

        self.get_logger().info(
            f'washbot_cmd_adapter started. '
            f'holonomic={self.holonomic}, timeout_ms={self.timeout_ms}'
        )

    def next_seq(self):
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def cmd_vel_callback(self, msg: Twist):
        vx = float(msg.linear.x)
        vy = float(msg.linear.y)
        out = MotionCommand()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.seq = self.next_seq()
        out.timeout_ms = self.timeout_ms
        out.flags = 0x01

        if self.holonomic:
            speed = math.hypot(vx, vy)

            if speed > self.min_speed_hold_angle:
                angle = math.atan2(vy, vx)
                self.last_angle = angle
            else:
                angle = self.last_angle

            out.cmd_mode = MotionCommand.MODE_POLAR_BASE_LINK
            out.speed_mps = float(speed)
            out.forward_angle_rad = float(angle)
            out.yaw_rate_radps = 0.0  # 上位机不再发送角速度，角速度由下位机回传
        else:
            out.cmd_mode = MotionCommand.MODE_POLAR_BASE_LINK
            out.speed_mps = float(vx)
            out.forward_angle_rad = 0.0
            out.yaw_rate_radps = 0.0  # 上位机不再发送角速度，角速度由下位机回传

        self.pub_cmd_motion.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdAdapterNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
