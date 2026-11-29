"""Synthetic U-shaped field replay. All outputs are explicitly test fixtures.

Consumes the real ROS driver's P6 feedback, not cmd_vel, to raycast sensors.
The field includes observations OUTSIDE the open entrance for rejection tests.
"""
import json
import math
import sys
import time
import threading
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from washbot_msgs.msg import SystemState


class Scene(Node):
    def __init__(self):
        super().__init__('oak_usb2_rgbd')
        self.pose=(0.,0.,0.);self.camera=1;self.vehicle=False;self.watch_at=None;self.measured=None
        self.received_odometry=0;self.sent_scans=0;self.sent_images=0;self.last_diagnostic=0.
        self.scenario=__import__('os').environ.get('DUAL_BAY_SIM_SCENARIO','success');self.block=None
        if self.scenario=='turn_replay':self.vehicle=True
        self.odom=self.create_publisher(Odometry,'/odom',10)
        self.scan=self.create_publisher(LaserScan,'/scan',10)
        self.rgb=self.create_publisher(Image,'/washbot/camera/color/image_raw',10)
        self.depth=self.create_publisher(Image,'/washbot/camera/aligned_depth_to_color/image_raw',10)
        self.info=self.create_publisher(CameraInfo,'/washbot/camera/color/camera_info',10)
        self.obs=self.create_publisher(String,'/dual_bay/fixture_observation',10)
        self.tf=TransformBroadcaster(self)
        # Sensor fixture needs the newest sample, not reliable retransmission
        # backlog. A reliable native writer also matches this best-effort reader.
        self.create_subscription(Odometry,'/wheel/odom',self.odometry,
            QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(SystemState,'/base/system_state',lambda m:setattr(self,'camera',m.camera_target or 1),10)
        self.create_subscription(String,'/dual_bay/state',self.state,10)
        # Keep feedback/TF reception separate from synthetic rendering.
        self.stop_event=threading.Event();self.workers=[]
        for callback,period in [(self.sensors,.1),(self.images,.25),(self.observations,.25)]:
            def work(callback=callback,period=period):
                deadline=time.monotonic()
                while True:
                    deadline=max(deadline+period,time.monotonic())
                    if self.stop_event.wait(max(0.,deadline-time.monotonic())):break
                    try:callback()
                    except Exception as error:
                        self.get_logger().error('simulation_sensor_worker_failed:'+repr(error));break
            thread=threading.Thread(target=work,daemon=True);thread.start();self.workers.append(thread)

    def state(self,msg):
        data=json.loads(msg.data)
        if data.get('phase')=='WATCH' and self.watch_at is None:self.watch_at=time.monotonic()
        if self.scenario=='blocked_point' and data.get('navigation_name')=='inner_end':self.block=data['navigation_target'][:2]

    def odometry(self,msg):
        self.received_odometry+=1
        q=msg.pose.pose.orientation;p=msg.pose.pose.position
        self.pose=(p.x,p.y,2*math.atan2(q.z,q.w));self.measured=(self.pose,msg.header.stamp)
        self.odom.publish(msg)
        t=TransformStamped();t.header=msg.header;t.child_frame_id='base_footprint'
        t.transform.translation.x=p.x;t.transform.translation.y=p.y;t.transform.rotation=q
        self.tf.sendTransform(t)

    def ray(self,x,y,yaw):
        dx,dy=math.cos(yaw),math.sin(yaw);hits=[6.]
        # No wall at x=6.4 (entrance). Outside wall at x=9 is intentionally visible.
        for wallx in (-.6,9.):
            if abs(dx)>1e-6:
                t=(wallx-x)/dx
                yy=y+t*dy
                if t>.03 and -4.02<yy<4.02:hits.append(t)
        for wally in (-4.,4.):
            if abs(dy)>1e-6:
                t=(wally-y)/dy;xx=x+t*dx
                if t>.03 and -.6<=xx<=6.4:hits.append(t)
        if self.vehicle:
            for wallx in (.7,5.1):
                if abs(dx)>1e-6:
                    t=(wallx-x)/dx;yy=y+t*dy
                    if t>.03 and -2.9<=yy<=-1.1:hits.append(t)
            for wally in (-2.9,-1.1):
                if abs(dy)>1e-6:
                    t=(wally-y)/dy;xx=x+t*dx
                    if t>.03 and .7<=xx<=5.1:hits.append(t)
        if self.block:
            bx,by=self.block;proj=(bx-x)*dx+(by-y)*dy
            lateral=(bx-x)**2+(by-y)**2-proj**2
            if proj>0 and lateral<.45**2:hits.append(max(.03,proj-math.sqrt(max(0,.45**2-lateral))))
        return min(hits)

    def sensors(self):
        measured=self.measured
        if measured is None:return
        pose,stamp=measured
        if self.get_clock().now().nanoseconds-(stamp.sec*10**9+stamp.nanosec)>150_000_000:return
        x,y,yaw=pose
        # rplidar_link on left side, pointing left; matches existing static TF.
        x-=.1515*math.sin(yaw);y+=.1515*math.cos(yaw)
        msg=LaserScan();msg.header.stamp=stamp;msg.header.frame_id='rplidar_link'
        msg.angle_min=-math.pi/2;msg.angle_max=math.pi/2;msg.angle_increment=math.pi/360
        msg.range_min=.03;msg.range_max=6.;msg.scan_time=.1
        msg.ranges=[float(self.ray(x,y,yaw+math.pi/2+msg.angle_min+i*msg.angle_increment)) for i in range(361)]
        self.scan.publish(msg)
        self.sent_scans+=1

    def render_rgbd(self,h,w,pose):
        # Consistent analytic field geometry, never a model-inference image.
        # Depth is optical Z; ray parameters are chosen with optical ray Z=1.
        from .dual_bay import simulation_calibration
        from .dual_bay_core import quaternion_matrix
        ext=simulation_calibration({})['camera_poses']['LEVEL' if self.camera==1 else 'DOWN']
        x,y,yaw=pose;c,s=math.cos(yaw),math.sin(yaw)
        body=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
        origin=body@ext['translation']+[x,y,0.]
        yy,xx=np.indices((h,w));optical=np.stack([(xx-w/2)/(w*.75),(yy-h/2)/(w*.75),np.ones((h,w))],axis=-1)
        ray=optical@quaternion_matrix(ext['quaternion']).T@body.T
        depth=np.full((h,w),7.,float)
        def plane(axis,value,valid):
            divisor=ray[:,:,axis]
            distance=np.divide(value-origin[axis],divisor,out=np.full((h,w),np.inf),where=np.abs(divisor)>1e-8)
            hit=origin+ray*distance[:,:,None]
            good=(distance>.05)&(distance<7.)&valid(hit)
            depth[good]=np.minimum(depth[good],distance[good])
        plane(2,0.,lambda q:np.ones((h,w),bool))
        for wx in (-.6,9.):plane(0,wx,lambda q:(np.abs(q[:,:,1])<=4.)&(q[:,:,2]>=0)&(q[:,:,2]<=2.5))
        for wy in (-4.,4.):plane(1,wy,lambda q:(q[:,:,0]>=-.6)&(q[:,:,0]<=6.4)&(q[:,:,2]>=0)&(q[:,:,2]<=2.5))
        if self.vehicle:
            for wx in (.7,5.1):plane(0,wx,lambda q:(q[:,:,1]>=-2.9)&(q[:,:,1]<=-1.1)&(q[:,:,2]>=0)&(q[:,:,2]<=1.6))
            for wy in (-2.9,-1.1):plane(1,wy,lambda q:(q[:,:,0]>=.7)&(q[:,:,0]<=5.1)&(q[:,:,2]>=0)&(q[:,:,2]<=1.6))
            plane(2,1.6,lambda q:(q[:,:,0]>=.7)&(q[:,:,0]<=5.1)&(q[:,:,1]>=-2.9)&(q[:,:,1]<=-1.1))
        hit=origin+ray*depth[:,:,None]
        texture=(np.floor(hit[:,:,0]*8)+np.floor(hit[:,:,1]*8)+np.floor(hit[:,:,2]*8)).astype(int)%2
        image=np.stack([150+texture*80,65+texture*35,35+texture*45],axis=-1).astype(np.uint8)
        # Zero marks out-of-range, rather than a fictitious wall at max depth.
        return image,np.where(depth<6.95,np.round(depth*1000),0).astype(np.uint16)

    def images(self):
        measured=self.measured
        if measured is None:return
        pose,stamp=measured
        if self.get_clock().now().nanoseconds-(stamp.sec*10**9+stamp.nanosec)>150_000_000:return
        x,y,yaw=pose
        h,w=60,80  # Lower-resolution geometry fixture; real OAK/BPU input is unchanged.
        image,depth=self.render_rgbd(h,w,pose)
        for pub,arr,encoding in [(self.rgb,image,'bgr8'),(self.depth,depth,'16UC1')]:
            msg=Image();msg.header.stamp=stamp;msg.header.frame_id='oak_rgb_camera_optical_frame'
            msg.height=h;msg.width=w;msg.encoding=encoding;msg.is_bigendian=0
            msg.step=w*(3 if encoding=='bgr8' else 2);msg.data=arr.tobytes();pub.publish(msg)
        info=CameraInfo();info.header.stamp=stamp;info.header.frame_id='oak_rgb_camera_optical_frame'
        info.width=w;info.height=h;info.k=[w*.75,0.,w/2,0.,w*.75,h/2,0.,0.,1.]
        info.p=[w*.75,0.,w/2,0.,0.,w*.75,h/2,0.,0.,0.,1.,0.];info.distortion_model='plumb_bob';info.d=[0.]*5
        self.info.publish(info)
        self.sent_images+=1

    def observations(self):
        # A test detector-output stream, not image inference. Use the measured
        # acquisition stamp, independently of expensive analytic RGB-D rendering.
        measured=self.measured
        if time.monotonic()-self.last_diagnostic>=5.:
            self.last_diagnostic=time.monotonic()
            stamp=measured[1] if measured is not None else None
            age=(self.get_clock().now().nanoseconds-(stamp.sec*10**9+stamp.nanosec))/1e9 if stamp is not None else None
            self.get_logger().info('fixture_sources '+json.dumps(dict(odometry_received=self.received_odometry,
                scans_sent=self.sent_scans,images_sent=self.sent_images,odometry_acquisition_age_s=age)))
        if measured is None:return
        _,stamp=measured
        if self.get_clock().now().nanoseconds-(stamp.sec*10**9+stamp.nanosec)>150_000_000:return
        if self.watch_at is not None and time.monotonic()-self.watch_at>=45.:self.vehicle=True
        if self.vehicle:
            if self.scenario=='detector_gap' and 60.<time.monotonic()-self.watch_at<62.:return
            ns=stamp.sec*10**9+stamp.nanosec
            self.obs.publish(String(data=json.dumps(dict(stamp_ns=ns,bay='A',identity='fixture_car_1',confidence=.98,
                position=[2.9,-2.],yaw=0.,length=4.4,width=1.8,valid=True,
                source='synthetic_geometry_and_detection_fixture_NOT_MODEL'))))


def main():
    if int(__import__('os').environ.get('ROS_DOMAIN_ID','0'))==0 or __import__('os').environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise SystemExit('Fixture requires isolated ROS domain and localhost-only discovery')
    rclpy.init();node=Scene()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.stop_event.set()
        for thread in node.workers:thread.join(timeout=2.)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
