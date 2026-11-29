"""Explicit synthetic sensor inputs, only inside a fresh OS network namespace.

No cmd_vel, authorization, goal, map, TF or EKF output is published here.
Actual robot_state_publisher, EKF and SLAM Toolbox must produce those outputs.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from washbot_debug_tests.stack_preparation import assert_isolation


def main():
    assert_isolation()
    rclpy.init();node=Node('v2_core_sensor_fixture')
    wheel=node.create_publisher(Odometry,'/wheel/odom',10)
    imu=node.create_publisher(Imu,'/imu/data',qos_profile_sensor_data)
    scan=node.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    counter=[0]
    def publish():
        stamp=node.get_clock().now().to_msg()
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='odom';odom.child_frame_id='base_link'
        odom.pose.pose.orientation.w=1.
        for n in (0,7,14,21,28,35):odom.pose.covariance[n]=.01;odom.twist.covariance[n]=.01
        wheel.publish(odom)
        inertial=Imu();inertial.header.stamp=stamp;inertial.header.frame_id='base_link'
        inertial.orientation.w=1.;inertial.linear_acceleration.z=9.81
        for n in (0,4,8):
            inertial.orientation_covariance[n]=.01;inertial.angular_velocity_covariance[n]=.01;inertial.linear_acceleration_covariance[n]=.01
        imu.publish(inertial)
        counter[0]+=1
        if counter[0]%5==0:
            laser=LaserScan();laser.header.stamp=stamp;laser.header.frame_id='rplidar_link'
            laser.angle_min=-math.pi;laser.angle_increment=2*math.pi/720;laser.angle_max=math.pi-laser.angle_increment
            laser.range_min=.1;laser.range_max=16.;laser.scan_time=.1
            laser.ranges=[min(3./max(abs(math.cos(laser.angle_min+n*laser.angle_increment)),.001),
                              2./max(abs(math.sin(laser.angle_min+n*laser.angle_increment)),.001)) for n in range(720)]
            scan.publish(laser)
    node.create_timer(.02,publish)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
