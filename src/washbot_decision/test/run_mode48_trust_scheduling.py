"""Scheduler concurrent IMU work must not delay wheel publication or alter data."""
import os,time,threading,json
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='219' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from washbot_mapping.odom_trust_scheduler import OdomTrustSchedulerNode,_SyncExecutor
class SlowImu(OdomTrustSchedulerNode):
    def _on_imu(self,m):time.sleep(.3);return super()._on_imu(m)
rclpy.init();n=SlowImu();pub=Node('trust_scheduling_fixture');rows=[]
op=pub.create_publisher(Odometry,'/wheel/odom',20);ip=pub.create_publisher(Imu,'/imu/data',qos_profile_sensor_data)
pub.create_subscription(Odometry,'/wheel/odom_ekf',lambda m:rows.append((time.time_ns(),m)),20)
ex=_SyncExecutor();ex.add_node(n);rx=SingleThreadedExecutor();rx.add_node(pub)
t=threading.Thread(target=ex.spin);tr=threading.Thread(target=rx.spin);t.start();tr.start();i=0;start=time.monotonic()
try:
    while time.monotonic()-start<6:
        stamp=pub.get_clock().now().to_msg();o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link';o.pose.pose.orientation.w=1.;o.twist.covariance=[1.]*36;op.publish(o)
        m=Imu();m.header.stamp=stamp;m.linear_acceleration.z=9.81;ip.publish(m)
        i+=1;time.sleep(max(0,start+i*.02-time.monotonic()))
finally:
    ex.shutdown();rx.shutdown();t.join();tr.join();n.destroy_node();pub.destroy_node();rclpy.shutdown()
lat=[(at-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))*1e-6 for at,m in rows]
report={'sent':i,'received':len(rows),'max_latency_ms':max(lat),'covariance_unchanged':all(m.twist.covariance[0]==1 and m.twist.covariance[35]==1 and m.header.frame_id=='odom' for _,m in rows)}
report['passed']=len(rows)>=i*.95 and max(lat)<200 and report['covariance_unchanged']
Path('/tmp/mode48_trust_scheduling.json').write_text(json.dumps(report,indent=2));print(report);assert report['passed']
