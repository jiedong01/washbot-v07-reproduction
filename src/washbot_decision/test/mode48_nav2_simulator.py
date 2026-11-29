"""Isolated 4 m x 2 m fixture. Never launches base_driver or opens hardware.

Use ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1. Commands must use an explicit
test topic. Real elapsed time; scan 10 Hz, odometry/TF 50 Hz.
"""
import argparse
import math
import os
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from washbot_msgs.msg import BaseLinkState, BaseState
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def isolated():
    if os.environ.get('ROS_DOMAIN_ID') != '219' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Test requires isolated ROS_DOMAIN_ID=219 and ROS_LOCALHOST_ONLY=1')


class Simulator(Node):
    def __init__(self, cmd_topic, lateral, start_x=1., start_yaw=0., start_y=None):
        super().__init__('mode48_isolated_base')
        if not cmd_topic.startswith('/mode48/'):
            raise ValueError('Test command topic must be /mode48/...')
        # Leave rear-surface support for a 33-degree initial adjust and its
        # interrupted/recomputed geometry; x=.2 intentionally loses that ROI.
        self.x, self.y, self.yaw = start_x, -(.1515+lateral) if start_y is None else start_y, start_yaw
        self.v = self.w = 0.
        self.command = Twist()
        self.command_time = 0.
        self.last = time.monotonic()
        self.allow = True
        self.estop = False
        self.stall = False
        self.fault_mode = ''
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.base_pub = self.create_publisher(BaseState, '/base/state', 10)
        self.link_pub = self.create_publisher(BaseLinkState, '/base/link_state', 10)
        self.allow_pub = self.create_publisher(Bool, '/washbot/follow/allow_motion', 10)
        self.nfc_pub = self.create_publisher(String, '/washbot/station/nfc_tag', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, cmd_topic, self.cmd, 1)
        self.create_subscription(String, '/mode48/test/fault', self.fault, 10)
        transforms = []
        for parent, child, y, yaw in [('map', 'odom', 0., 0.), ('base_link', 'rplidar_link', .1515, math.pi/2)]:
            t = TransformStamped(); t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.y = y
            t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
            transforms.append(t)
        self.static_tf.sendTransform(transforms)
        m = OccupancyGrid(); m.header.frame_id = 'map'; m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = .05; m.info.width = 280; m.info.height = 240
        m.info.origin.position.x, m.info.origin.position.y = -5., -5.
        m.info.origin.orientation.w = 1.
        m.data = [0]*(m.info.width*m.info.height)
        self.map_pub.publish(m)
        self.create_timer(.02, self.tick)
        self.create_timer(.1, self.scan)
        self.create_timer(.1, self.safety)
        self.create_timer(.5, lambda: self.nfc_pub.publish(String(data='bay_start')))

    def cmd(self, msg):
        self.command, self.command_time = msg, time.monotonic()

    def fault(self, msg):
        self.fault_mode = msg.data
        self.estop = msg.data == 'emergency'
        self.stall = msg.data == 'stall'
        self.allow = msg.data not in ('deny', 'emergency')

    def tick(self):
        now = time.monotonic(); dt = min(.05, now-self.last); self.last = now
        active = now-self.command_time <= .25 and self.allow and not self.estop and not self.stall
        self.v = self.command.linear.x if active else 0.
        self.w = self.command.angular.z if active else 0.
        self.x += self.v*math.cos(self.yaw)*dt; self.y += self.v*math.sin(self.yaw)*dt
        self.yaw += self.w*dt
        stamp = self.get_clock().now().to_msg()
        m = Odometry(); m.header.stamp = stamp; m.header.frame_id = 'odom'; m.child_frame_id = 'base_link'
        m.pose.pose.position.x, m.pose.pose.position.y = self.x, self.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
        m.twist.twist.linear.x, m.twist.twist.angular.z = self.v, self.w
        if self.fault_mode != 'odom_delayed':
            self.odom_pub.publish(m)
        base=BaseState();base.header.stamp=stamp;base.session_id_echo=base.boot_id=1
        base.vx_actual_mm_s=int(round(self.v*1000));base.wz_actual_mrad_s=int(round(self.w*1000))
        base.left_velocity_mm_s=int(round((self.v-self.w*.15)*1000));base.right_velocity_mm_s=int(round((self.v+self.w*.15)*1000))
        self.base_pub.publish(base)
        t = TransformStamped(); t.header=m.header; t.child_frame_id='base_link'
        t.transform.translation.x, t.transform.translation.y=self.x,self.y
        t.transform.rotation=m.pose.pose.orientation; self.tf.sendTransform(t)

    def safety(self):
        m=BaseLinkState(); m.header.stamp=self.get_clock().now().to_msg()
        m.transport_connected=m.base_state_fresh=m.ultrasonic_state_fresh=True
        m.session_ready=m.communication_ready=True
        m.motion_allowed=self.allow
        m.motion_inhibited=not self.allow
        m.safety_state=5 if self.estop else 0
        m.status_flags=8 if self.estop else 1
        m.session_id=m.boot_id=1; m.command_generation=1
        m.odom_availability=m.imu_availability=m.ultrasonic_availability=1
        self.link_pub.publish(m); self.allow_pub.publish(Bool(data=self.allow))

    def scan(self):
        m=LaserScan(); m.header.stamp=self.get_clock().now().to_msg(); m.header.frame_id='rplidar_link'
        m.angle_min=-math.pi/2; m.angle_max=math.pi/2; m.angle_increment=math.pi/720
        m.range_min=.02; m.range_max=20.; m.scan_time=.1
        angles=m.angle_min+np.arange(721)*m.angle_increment+self.yaw+math.pi/2
        vx,vy=np.cos(angles),np.sin(angles)
        ox,oy=self.x-.1515*math.sin(self.yaw),self.y+.1515*math.cos(self.yaw)
        ranges=np.full(721,20.)
        for x0,y0,x1,y1 in [(0,0,4,0),(4,0,4,2),(4,2,0,2),(0,2,0,0),
                              (-5,-5,9,-5),(9,-5,9,7),(9,7,-5,7),(-5,7,-5,-5)]:
            sx,sy=x1-x0,y1-y0
            denominator=vx*sy-vy*sx
            valid=np.abs(denominator)>1e-9
            distance=np.full(721,np.inf); position=np.full(721,np.inf)
            distance[valid]=((x0-ox)*sy-(y0-oy)*sx)/denominator[valid]
            position[valid]=((x0-ox)*vy[valid]-(y0-oy)*vx[valid])/denominator[valid]
            hits=valid & (distance>.02) & (position>=0) & (position<=1)
            ranges[hits]=np.minimum(ranges[hits],distance[hits])
        m.ranges=ranges.astype(float).tolist()
        if self.fault_mode == 'collision': m.ranges[360] = .05
        self.scan_pub.publish(m)


def main():
    isolated()
    parser=argparse.ArgumentParser(); parser.add_argument('--cmd-topic', default='/mode48/test/cmd'); parser.add_argument('--lateral', type=float, default=.304)
    parser.add_argument('--start-x',type=float,default=1.)
    parser.add_argument('--start-yaw',type=float,default=0.)
    parser.add_argument('--start-y',type=float,default=None)
    args=parser.parse_args()
    rclpy.init(); node=Simulator(args.cmd_topic,args.lateral,args.start_x,args.start_yaw,args.start_y)
    try: rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
