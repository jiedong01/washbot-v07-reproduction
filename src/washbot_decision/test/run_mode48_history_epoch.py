"""A jump during scan geometry must invalidate that scan's frozen history view."""
import os,time,threading
assert os.environ.get('ROS_DOMAIN_ID')=='219' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from washbot_mode48_interfaces.msg import VehicleObservation
import washbot_decision.mode48_1_perception_node as m
rclpy.init();n=m.Perception();n.trigger_configure();n.trigger_activate();pub=Node('history_epoch_fixture');rows=[]
op=pub.create_publisher(Odometry,'/odom',10);sp=pub.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
pub.create_subscription(VehicleObservation,'/workbay_mapping/observation',lambda x:rows.append(x),qos_profile_sensor_data)
ex=m._SyncExecutor();ex.add_node(n);rx=SingleThreadedExecutor();rx.add_node(pub)
t=threading.Thread(target=ex.spin);tr=threading.Thread(target=rx.spin);t.start();tr.start()
entered=threading.Event();release=threading.Event();original=m.scan_points

def paused(*args):entered.set();assert release.wait(2);return original(*args)
def odom(x):
 o=Odometry();o.header.stamp=pub.get_clock().now().to_msg();o.header.frame_id='odom';o.child_frame_id='base_link';o.pose.pose.position.x=x;o.pose.pose.orientation.w=1.;op.publish(o)
def scan():
 s=LaserScan();s.header.stamp=pub.get_clock().now().to_msg();s.header.frame_id='rplidar_link';s.angle_min=-1.57;s.angle_increment=.0087;s.range_min=.05;s.range_max=16.;s.ranges=[.5]*361;sp.publish(s)
try:
 time.sleep(.3)
 for _ in range(8):odom(0.);time.sleep(.02)
 assert n.history_snapshot();m.scan_points=paused;scan();assert entered.wait(2)
 initial=n._history_epoch;odom(1.)
 deadline=time.monotonic()+.2
 while n._history_epoch==initial and time.monotonic()<deadline:time.sleep(.002)
 assert n._history_epoch>initial,'odom ingestion was blocked by geometry'
 odom(1.);release.set();deadline=time.monotonic()+2
 while not rows and time.monotonic()<deadline:time.sleep(.01)
 assert rows and not rows[0].synchronized and not rows[0].scan_valid
 m.scan_points=original
 for _ in range(5):odom(1.);time.sleep(.02)
 scan();deadline=time.monotonic()+2
 while len(rows)<2 and time.monotonic()<deadline:time.sleep(.01)
 assert rows[-1].synchronized and rows[-1].scan_valid and rows[-1].scan_pose.x==1.
 print('history jump during geometry: PASS')
finally:
 release.set();m.scan_points=original;ex.shutdown();rx.shutdown();t.join();tr.join();n.destroy_node();pub.destroy_node();rclpy.shutdown()
