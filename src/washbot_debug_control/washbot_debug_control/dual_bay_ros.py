"""Sensor/TF/Nav2 adapter for the single dual-bay SessionRunner.

Only /cmd_vel_task feeds primitives into the existing arbiter. Navigation uses
Nav2GoalClient and its normal planner/controller/BT. This adapter never touches
MCU transport, water/foam topics or model weights.
"""
import copy
import json
import math
import threading
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor,SingleThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Image, CameraInfo, LaserScan, PointCloud2
from std_msgs.msg import Bool, String, UInt8
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformBroadcaster
from tf2_msgs.msg import TFMessage
from washbot_msgs.msg import BaseState, BaseLinkState, SystemState, HeadingState
from washbot_msgs.srv import SetBaseControlMode
from washbot_decision.nav2_goal_client import Nav2GoalClient
from washbot_mapping.online_coverage import CoverageService, inside
from .dual_bay_core import (CameraFrames, FullTurn, VehicleConfirmation, Observation,
                            Dwell, transform, inverse, wrap)
from .model import ControlError


def ns(stamp):return stamp.sec*10**9+stamp.nanosec

def pose2(p):return (p.position.x,p.position.y,2*math.atan2(p.orientation.z,p.orientation.w))

def tf2(t):return (t.translation.x,t.translation.y,2*math.atan2(t.rotation.z,t.rotation.w))


class Runtime(Node):
    def __init__(self, config, folder, supervisor, simulation):
        super().__init__('dual_bay_runtime')
        self.config,self.folder,self.supervisor,self.simulation=config,Path(folder),supervisor,simulation
        self.events=(self.folder/'events.jsonl').open('w',buffering=1)
        self.lock=threading.RLock();self.image_lock=threading.RLock();self.scan_queue_lock=threading.Lock();self.events_lock=threading.Lock();self.completed_points=[];self.phase='INIT';self.base=None;self.link=None;self.system=None
        self.feedback_node=Node('dual_bay_feedback')
        self.feedback_group=MutuallyExclusiveCallbackGroup()
        self.service_clients={}
        self.base_at=0.;self.p6_at=0.;self.p6={};self.odom=None;self.home_odom=None
        self.home_anchor=None;self.anchor_id=None;self.anchor_offset=None
        self.camera=CameraFrames(config['camera_poses'],config['camera_settle_s'])
        self.coverage=CoverageService(radius=config['footprint_radius_m'],clearance=config['clearance_m'])
        self.confirmation=VehicleConfirmation(config['confirm_stationary_s'],config['confidence'])
        self.bays={};self.last_fixture={};self.vehicle_geometry={};self.frames={};self.last_triplet=-1
        from .dual_bay_observations import GroundPaint
        self.ground_paint=GroundPaint();self.wheel_cloud=None
        self.create_subscription(PointCloud2,'/washbot/map/vehicle_parts_cloud',lambda m:setattr(self,'wheel_cloud',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.scan_points=[];self.scan_observers=[];self.scans=0;self.last_map=None;self.scan_queue=[];self.scan_error="";self.nav_occupied=set();self.map_queue=None;self.camera_rejections=0;self.camera_accepted=0;self.observed_stamps={}
        self.map_authors={};self.map_seen=False;self.static_map_odom=False;self.create_subscription(TFMessage,'/tf',self.tf_ownership,20)
        self.create_subscription(TFMessage,'/tf_static',self.tf_static_ownership,QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf=Buffer();self.listener=TransformListener(self.tf,self,qos=QoSProfile(depth=10));self.broadcaster=TransformBroadcaster(self)
        self.rgb=self.create_publisher(Image,'/dual_bay/rgb',10)
        self.depth=self.create_publisher(Image,'/dual_bay/depth',10)
        self.info=self.create_publisher(CameraInfo,'/dual_bay/info',10)
        self.navigation_map=self.create_publisher(OccupancyGrid,'/dual_bay/navigation_map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd=self.create_publisher(Twist,'/cmd_vel_task',10)
        self.cam=self.create_publisher(UInt8,'/base/camera_command',10)
        self.mode=self.create_publisher(UInt8,'/base/mode_command',10)
        self.state=self.create_publisher(String,'/dual_bay/state',10)
        self.inhibit=self.create_publisher(Bool,'/motion_gate/external_inhibit',10)
        self.state_group=MutuallyExclusiveCallbackGroup()
        self.create_subscription(BaseLinkState,'/base/link_state',lambda m:setattr(self,'link',m),1,callback_group=self.state_group)
        self.create_subscription(SystemState,'/base/system_state',lambda m:setattr(self,'system',m),1,callback_group=self.state_group)
        self.create_subscription(LaserScan,'/scan',self.scan_feedback,qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',lambda m:setattr(self,'map_queue',m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.images_group=MutuallyExclusiveCallbackGroup()
        for typ,topic,key in [(Image,'/washbot/camera/color/image_raw','rgb'),
                              (Image,'/washbot/camera/aligned_depth_to_color/image_raw','depth'),
                              (CameraInfo,'/washbot/camera/color/camera_info','info')]:
            self.create_subscription(typ,topic,lambda m,k=key:self.image_feedback(k,m),qos_profile_sensor_data,callback_group=self.images_group)
        if simulation:
            self.semantic_group=MutuallyExclusiveCallbackGroup()
            self.create_subscription(String,'/dual_bay/fixture_observation',self.fixture_observation,1,callback_group=self.semantic_group)
        self.create_service(Trigger,'/dual_bay/coverage_status',self.coverage_status)
        self.nav=Nav2GoalClient(self,path_safety_checker=self.path_safe)
        try:
            from rtabmap_msgs.msg import MapGraph
            # HOME only needs optimized poses. MapData also carries sensor and
            # feature payloads whose Python conversion competes with feedback.
            self.create_subscription(MapGraph,'/rtabmap/mapGraph',self.map_graph,1)
            self.create_subscription(MapGraph,'/mapGraph',self.map_graph,1)
        except ImportError:pass
        self.worker_executor=MultiThreadedExecutor(num_threads=3);self.worker_executor.add_node(self)
        self.thread=threading.Thread(target=self.worker_executor.spin,daemon=True);self.thread.start()
        self.feedback_executor=SingleThreadedExecutor();self.feedback_executor.add_node(self.feedback_node)
        self.feedback_thread=threading.Thread(target=self.feedback_executor.spin,daemon=True);self.feedback_thread.start()
        self.geometry_stop=threading.Event();self.geometry_thread=threading.Thread(target=self.geometry_loop,daemon=True);self.geometry_thread.start()
        self.event('data_sources',simulation=simulation,observations='synthetic_fixture_NOT_MODEL' if simulation else 'C1/OAK/MCU + VehicleDetector BPU',camera_arrival='NO_ENCODER_FEEDBACK')
        from .dual_bay_feedback import Snapshot
        import os,sys
        from .dual_bay import critical_command
        self.feedback_cache=Snapshot();self.feedback_generation=0;self.feedback_received={}
        try:
            supervisor.start('feedback_reader',critical_command([sys.executable,'-m','washbot_debug_control.dual_bay_feedback',str(self.feedback_cache.path)],config),os.environ.copy())
        except Exception:
            self.feedback_cache.close();raise

    def event(self,event_type,**values):
        with self.events_lock:
            self.events.write(json.dumps(dict(event=event_type,t=time.monotonic(),ros_ns=self.get_clock().now().nanoseconds,**values),ensure_ascii=False,default=lambda x:x.tolist() if isinstance(x,np.ndarray) else str(x))+'\n')
        if event_type not in ('camera_frame_accepted','camera_frame_rejected','vehicle_observation'):
            print('[dual_bay] '+event_type+' '+json.dumps(values,ensure_ascii=False,default=str)[:240],flush=True)

    def geometry_loop(self):
        last_publish=0.
        while not self.geometry_stop.wait(.02):
            try:
                self.drain_scans()
                msg=self.map_queue;self.map_queue=None
                if msg is not None:self.map_feedback(msg)
                if time.monotonic()-last_publish>.5:
                    self.publish_navigation_map();last_publish=time.monotonic()
            except Exception as error:self.event('geometry_worker_error',reason=str(error))

    def tf_ownership(self,message):
        for t in message.transforms:
            if t.header.frame_id.lstrip('/')=='map' and t.child_frame_id.lstrip('/')=='odom':self.map_seen=True

    def tf_static_ownership(self,message):
        if any(t.header.frame_id.lstrip('/')=='map' and t.child_frame_id.lstrip('/')=='odom' for t in message.transforms):
            self.static_map_odom=True;self.map_seen=True

    def check_tf_owners(self):
        # Installed Humble rclpy subscriptions provide msg only (no MessageInfo).
        # Fail closed on unknown/duplicate TF publishers. Only the one owned
        # RTAB instance may publish map->odom; other owned nodes have fixed roles.
        if self.static_map_odom:raise RuntimeError('conflicting_static_map_to_odom')
        allowed={'dual_bay_runtime','rtabmap','robot_state_publisher','oak_usb2_rgbd','ekf_filter_node'}
        rows=self.get_publishers_info_by_topic('/tf');names=[p.node_name for p in rows]
        if any(n not in allowed or names.count(n)>1 for n in names):
            raise RuntimeError('unknown_or_duplicate_TF_publisher:'+str(names))
        rtab=[p for p in rows if p.node_name=='rtabmap']
        if len(rtab)!=1 or not self.map_seen:raise RuntimeError('map_to_odom_owner_not_unique_or_missing')
        self.map_authors={bytes(p.endpoint_gid).hex():time.monotonic() for p in rtab}

    def set_phase(self,phase):
        self.phase=phase;self.state.publish(String(data=json.dumps(dict(phase=phase))))
        self.event('phase',phase=phase)

    def base_feedback(self,msg):
        self.base,self.base_at=msg,time.monotonic()

    def heading_feedback(self,msg):
        age=(self.get_clock().now().nanoseconds-ns(msg.header.stamp))/1e9
        self.p6=dict(profile=6,identity_admitted=msg.identity_admitted,fresh=-.02<=age<=.2,
            zero_valid=msg.host_zero_valid and msg.mcu_zero_valid,epoch=msg.epoch_echo,
            boot=msg.boot_id,session=msg.session_id_echo,local_yaw=msg.actual_heading_mrad/1000.,
            tracking=msg.tracking_active,stopped_frames=msg.stopped_frames,stamp_ms=msg.stamp_ms,
            acquisition_ns=ns(msg.header.stamp),frame_seq=msg.frame_seq)
        self.p6_at=time.monotonic()

    def refresh_feedback(self):
        from rclpy.serialization import deserialize_message
        snapshot=self.feedback_cache.read()
        if snapshot is None or snapshot[0]==self.feedback_generation:return
        self.feedback_generation,rows=snapshot
        for key,typ in [('base',BaseState),('heading',HeadingState),('odom',Odometry),('link',BaseLinkState),('system',SystemState)]:
            row=rows.get(key)
            if row is None or row['received_monotonic_ns']==self.feedback_received.get(key):continue
            message=deserialize_message(bytes.fromhex(row['cdr']),typ)
            received=row['received_monotonic_ns']/1e9
            self.feedback_received[key]=row['received_monotonic_ns']
            if key=='base':self.base=message;self.base_at=received
            elif key=='heading':self.heading_feedback(message);self.p6_at=received
            else:setattr(self,key,message)

    def health(self,motion=True):
        if hasattr(self,'feedback_cache'):self.refresh_feedback()
        if self.phase=='COVERAGE':self.observe_ground_paint()
        if not self.thread.is_alive() or not self.feedback_thread.is_alive():raise RuntimeError("ROS_executor_thread_failed")
        for p in self.supervisor.status():
            if p['returncode'] is not None:
                raise RuntimeError('owned_process_exited:'+p['component']+':'+str(p['returncode']))
        # Optional projection/status inspection can take time. Assess the actual
        # newest received source sample, not a copy taken before that work.
        if hasattr(self,'feedback_cache'):self.refresh_feedback()
        source_age=(self.get_clock().now().nanoseconds-self.p6.get('acquisition_ns',0))/1e9
        if motion and hasattr(self,'feedback_cache') and (time.monotonic()-self.base_at>.2 or time.monotonic()-self.p6_at>.2 or not -.02<=source_age<=.2):
            # A large ROS callback can preempt CDR decoding after the RAM read.
            # Re-read once, without waiting or extending any source/lease age.
            self.refresh_feedback()
            source_age=(self.get_clock().now().nanoseconds-self.p6.get('acquisition_ns',0))/1e9
        if motion and (time.monotonic()-self.base_at>.2 or time.monotonic()-self.p6_at>.2 or not self.p6.get('zero_valid') or not -.02<=source_age<=.2):
            self.event('P6_health_failure',base_age_s=time.monotonic()-self.base_at,p6_receive_age_s=time.monotonic()-self.p6_at,p6_source_age_s=source_age,p6=self.p6)
            raise RuntimeError('P6_feedback_or_HOME_zero_lost')
        if motion and self.link and (not self.link.communication_ready or self.link.communication_rearm_required):
            raise RuntimeError('communication_safety_gate_closed:'+self.link.reason)
        # There must be one effective MCU input owner and one map->odom source.
        if motion:
            ends=self.get_publishers_info_by_topic('/cmd_vel_dual_final')
            if len(ends)!=1 or ends[0].node_name!='motion_gate':raise RuntimeError('motion_output_owner_not_unique')
            self.check_tf_owners()
        if self.odom is None and motion:raise RuntimeError('missing_odometry')

    def wait(self,predicate,timeout,reason,motion=True,step=.03):
        deadline=time.monotonic()+timeout
        while not predicate():
            self.health(motion)
            if time.monotonic()>deadline:raise TimeoutError(reason)
            time.sleep(step)

    def service_client(self,topic,typ):
        key=(topic,typ)
        if key not in self.service_clients:
            self.service_clients[key]=self.feedback_node.create_client(typ,topic,callback_group=self.feedback_group)
        return self.service_clients[key]

    def call(self,topic,typ=Trigger,request=None,timeout=5.):
        client=self.service_client(topic,typ)
        if not client.wait_for_service(timeout_sec=timeout):raise RuntimeError('service_unavailable:'+topic)
        fut=client.call_async(request or typ.Request())
        deadline=time.monotonic()+timeout
        while not fut.done():
            if not self.feedback_thread.is_alive() or time.monotonic()>deadline:
                fut.cancel();raise TimeoutError('service_timeout:'+topic)
            time.sleep(.02)
        return fut.result()

    def wait_motion_chain(self,timeout=20.):
        return Runtime.activate_lifecycle(self,'/dual_motion_lifecycle',
            ('velocity_smoother','collision_monitor'),'motion_chain',timeout)

    def activate_navigation(self):
        """Use Nav2's existing manager after its clients have discovered servers."""
        return Runtime.activate_lifecycle(self,'/lifecycle_manager_navigation',
            ('controller_server','planner_server','behavior_server','bt_navigator','waypoint_follower'),'Nav2',35.)

    def activate_lifecycle(self,manager,names,label,startup_timeout):
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.srv import ManageLifecycleNodes
        # Let both directions of the manager's DDS service discover each other
        # while querying nodes. Never retry a mutating STARTUP request.
        self.service_client(manager+'/manage_nodes',ManageLifecycleNodes)
        def read_state(name):
            for attempt in range(3):
                # This is cold-start discovery only, before motion permission.
                try:return self.call('/'+name+'/get_state',GetState,timeout=15.).current_state.id
                except TimeoutError:
                    self.event(label+'_readonly_query_timeout',name=name,attempt=attempt)
                    if attempt==2:raise
        for round_index in range(2):
            self.health(motion=False)
            states={name:read_state(name) for name in names}
            if any(state!=1 for state in states.values()):
                raise RuntimeError(label+'_expected_UNCONFIGURED_before_startup:'+str(states))
            self.event(label+'_services_discovered',round=round_index,states=states)
            if round_index==0:time.sleep(3.)
        request=ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.STARTUP)
        if not self.call(manager+'/manage_nodes',ManageLifecycleNodes,request,timeout=startup_timeout).success:
            raise RuntimeError(label+'_lifecycle_manager_startup_rejected')
        states={name:read_state(name) for name in names}
        if any(state!=3 for state in states.values()):
            raise RuntimeError(label+'_not_ACTIVE_before_motion:'+str(states))
        self.event(label+'_ACTIVE',states=states)
        return states

    def map_home(self):
        if self.home_anchor is not None:return self.home_anchor
        if self.home_odom is None:raise RuntimeError('HOME_not_set')
        t=self.tf.lookup_transform('map','odom',Time()).transform
        return transform(self.home_odom,tf2(t))

    def local_pose(self):
        if self.odom is None or self.home_odom is None:raise RuntimeError('pose_not_ready')
        # All persistent decisions are in HOME frame; resolve into current map
        # at each Nav2 dispatch, including after an RTAB loop closure.
        # Nav2 resolves this same chain at its latest common TF time. Mixing a
        # freshly received odometry pose with the newest map correction can
        # straddle an RTAB optimization and falsely disagree at HOME.
        map_base=tf2(self.tf.lookup_transform('map','base_footprint',Time()).transform)
        return transform(map_base,inverse(self.map_home()))

    def acquisition_pose(self,frame,stamp_ns):
        # Preserve the measured acquisition pose in odom. map->odom is an
        # optimization correction, resolved at its latest graph revision; it
        # must not require a future RTAB result at the sensor timestamp.
        measured=tf2(self.tf.lookup_transform('odom',frame,Time(nanoseconds=stamp_ns),timeout=Duration(seconds=.12)).transform)
        correction=tf2(self.tf.lookup_transform('map','odom',Time()).transform)
        return transform(transform(measured,correction),inverse(self.map_home()))

    def map_graph(self,msg):
        if self.home_odom is None:return
        try:
            rows=dict(zip(msg.poses_id,msg.poses))
            if not rows:return
            if self.anchor_id is None:
                home=self.map_home();self.anchor_id=min(rows,key=lambda k:math.dist(pose2(rows[k])[:2],home[:2]))
                self.anchor_offset=transform(home,inverse(pose2(rows[self.anchor_id])))
                self.event('HOME_keyframe_anchor',node_id=self.anchor_id,offset=self.anchor_offset)
            if self.anchor_id in rows:self.home_anchor=transform(self.anchor_offset,pose2(rows[self.anchor_id]))
        except Exception as e:self.event('anchor_update_error',reason=str(e))

    def image_feedback(self,key,msg):
        with self.image_lock:
            self.frames.setdefault(ns(msg.header.stamp),{})[key]=msg
            for stamp in sorted(self.frames)[:-4]:self.frames.pop(stamp,None)
            stamp=ns(msg.header.stamp);group=self.frames.get(stamp,{})
            if len(group)!=3 or stamp<=self.last_triplet:return
            generation=self.camera.generation;now=self.get_clock().now().nanoseconds
            if not self.camera.accept([stamp]*3,generation,now):
                self.camera_rejections+=1
                self.event('camera_frame_rejected',stamp_ns=stamp,resume_ns=self.camera.resume_ns,generation=generation,reason=self.camera.reason)
                return
            self.camera_accepted+=1
            self.event('camera_frame_accepted',stamp_ns=stamp,resume_ns=self.camera.resume_ns,generation=generation,pose=self.camera.pose)
            ext=self.config['camera_poses'][self.camera.pose]
            t=TransformStamped();t.header.stamp=msg.header.stamp;t.header.frame_id='base_footprint';t.child_frame_id='dual_bay_optical'
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=ext['translation']
            t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=ext['quaternion']
            self.broadcaster.sendTransform(t)
            for k,pub in [('rgb',self.rgb),('depth',self.depth),('info',self.info)]:
                out=copy.deepcopy(group[k]);out.header.frame_id='dual_bay_optical';pub.publish(out)
            self.last_triplet=stamp;self.latest_images=(stamp,copy.deepcopy(group),ext)

    def switch_camera(self,pose):
        with self.image_lock:
            self.camera.request(pose,self.get_clock().now().nanoseconds)
            self.frames.clear();self.cam.publish(UInt8(data=1 if pose=='LEVEL' else 2))
        self.event('camera_transition',pose=pose,generation=self.camera.generation,cutoff_ns=self.camera.request_ns)
        def ready():
            target= ('LEVEL' if self.system.camera_target==1 else 'DOWN') if self.system else None
            state={2:'READY',4:'ACCEPTED_UNVERIFIED'}.get(self.system.camera_state if self.system else 0,'UNKNOWN')
            return self.camera.stable(self.get_clock().now().nanoseconds,target,state)
        self.wait(ready,10,'camera_echo_or_calibration_missing',motion=False)
        self.event('camera_resumed',pose=pose,cutoff_ns=self.camera.resume_ns,reason=self.camera.reason,extrinsics=self.config['camera_poses'][pose])

    def scan_feedback(self,msg):
        with self.scan_queue_lock:
            self.scan_queue.append(msg)
            self.scan_queue=self.scan_queue[-10:]

    def drain_scans(self):
        if self.home_odom is None:return
        with self.scan_queue_lock:
            pending=self.scan_queue;self.scan_queue=[]
        retry=[]
        for msg in pending:
            if self.get_clock().now().nanoseconds-ns(msg.header.stamp)>300_000_000:
                continue
            if not self.scan_project(msg):retry.append(msg)
        with self.scan_queue_lock:self.scan_queue=(retry+self.scan_queue)[-10:]

    def scan_project(self,msg):
        try:
            # Odom is stamped at scan acquisition; apply latest RTAB graph correction.
            frame=self.tf.lookup_transform('odom',msg.header.frame_id,Time.from_msg(msg.header.stamp)).transform
            correction=tf2(self.tf.lookup_transform('map','odom',Time()).transform)
            local=transform(transform(tf2(frame),correction),inverse(self.map_home()))
            angles=msg.angle_min+np.arange(len(msg.ranges))*msg.angle_increment+local[2]
            ranges=np.array(msg.ranges);valid=np.isfinite(ranges)&(ranges>msg.range_min)&(ranges<msg.range_max-.05)
            points=np.column_stack([local[0]+ranges[valid]*np.cos(angles[valid]),local[1]+ranges[valid]*np.sin(angles[valid])])
            # Preserve *actual* finite scan ray observations, including finite
            # range_max no-hit returns, as the online coverage layer. Unknown
            # NaN/Inf returns are NOT guessed free. The RTAB DB/map stays intact.
            ray_valid=np.isfinite(ranges)&(ranges>=msg.range_min)&(ranges<=msg.range_max)
            rr=ranges[ray_valid][::3];aa=angles[ray_valid][::3]
            steps=np.arange(.10,msg.range_max+.001,.10)
            t=np.broadcast_to(steps,(len(rr),len(steps)))
            keep=t<rr[:,None]-.10
            free=np.stack([local[0]+t*np.cos(aa[:,None]),local[1]+t*np.sin(aa[:,None])],axis=-1)[keep]
            fine_free={tuple(k) for k in np.floor(free/.05).astype(int)}
            fine_occupied={tuple(k) for k in np.floor(points/.05).astype(int)}
            with self.lock:
                self.coverage.observe(free,points)
                self.nav_occupied.difference_update(fine_free);self.nav_occupied.update(fine_occupied)
            self.scan_points.append(points[::2]);self.scan_observers.append(local[:2]);self.scans+=1
            self.scan_points=self.scan_points[-800:];self.scan_observers=self.scan_observers[-800:]
            return True
        except Exception as e:self.scan_error=str(e);return False

    def map_feedback(self,msg):
        self.last_map=msg
        if self.home_odom is None:return
        try:
            home=self.map_home();grid=np.asarray(msg.data,dtype=np.int8).reshape(msg.info.height,msg.info.width)
            # Resample at 10cm to the stable HOME observation cells.
            ys,xs=np.indices(grid.shape);step=max(1,int(.1/msg.info.resolution))
            grid=grid[::step,::step];xs=xs[::step,::step];ys=ys[::step,::step]
            origin=pose2(msg.info.origin);yaw=origin[2]-home[2]
            x=(xs+.5)*msg.info.resolution;y=(ys+.5)*msg.info.resolution
            offset=transform(origin,inverse(home));c,s=math.cos(yaw),math.sin(yaw)
            points=np.stack([offset[0]+c*x-s*y,offset[1]+s*x+c*y],axis=-1)
            with self.lock:self.coverage.observe(points[(grid>=0)&(grid<20)],points[grid>=50])
        except Exception:pass

    def publish_navigation_map(self):
        if not self.coverage.boundary or self.home_odom is None:return
        try:
            home=self.map_home()
            with self.lock:
                polygon=list(self.coverage.boundary);observed=set(self.coverage.observed);occupied=set(self.nav_occupied)
                obstacles=list(self.coverage.semantic_obstacles)
            world=np.array([transform((*p,0),home)[:2] for p in polygon])
            resolution=.05
            lo=np.floor((world.min(axis=0)-.6)/resolution)*resolution
            hi=np.ceil((world.max(axis=0)+.6)/resolution)*resolution
            width,height=(np.ceil((hi-lo)/resolution).astype(int)).tolist()
            yy,xx=np.indices((height,width))
            mx=lo[0]+(xx+.5)*resolution;my=lo[1]+(yy+.5)*resolution
            c,s=math.cos(home[2]),math.sin(home[2])
            lx=c*(mx-home[0])+s*(my-home[1]);ly=-s*(mx-home[0])+c*(my-home[1])
            keys=np.stack([np.floor(lx/self.coverage.resolution).astype(int),np.floor(ly/self.coverage.resolution).astype(int)],axis=-1)
            def mask_polygon(poly):
                result=np.zeros((height,width),dtype=bool)
                for a,b in zip(poly,poly[1:]+poly[:1]):
                    cross=(a[1]>ly)!=(b[1]>ly)
                    if abs(b[1]-a[1])>1e-12:result^=cross&(lx<(b[0]-a[0])*(ly-a[1])/(b[1]-a[1])+a[0])
                return result
            values=np.full((height,width),-1,dtype=np.int8)
            flat=keys.reshape(-1,2)
            known=np.array([tuple(k) in observed for k in flat]).reshape(height,width)
            fine=np.stack([np.floor(lx/.05).astype(int),np.floor(ly/.05).astype(int)],axis=-1).reshape(-1,2)
            occ=np.array([tuple(k) in occupied for k in fine]).reshape(height,width)
            values[known]=0;values[occ]=100;values[~mask_polygon(polygon)]=100
            for poly in obstacles:values[mask_polygon(poly)]=100
            # Both Nav2 costmaps use the SAME conservative 45cm circular
            # footprint. A second hard pad here would double count clearance
            # and disagree with local collision checking.
            msg=OccupancyGrid();msg.header.frame_id='map';msg.header.stamp=self.get_clock().now().to_msg()
            msg.info.resolution=resolution;msg.info.width=width;msg.info.height=height
            msg.info.origin.position.x=float(lo[0]);msg.info.origin.position.y=float(lo[1]);msg.info.origin.orientation.w=1.
            msg.data=values.ravel().tolist();self.navigation_map.publish(msg)
            self.last_navigation_map=msg
        except Exception as error:self.event('navigation_map_error',reason=str(error))

    def update_geometry(self):
        from washbot_decision.workbay_geometry import detect_workbay, GeometryConfig, ObservationPoint, provisional_geometry_is_usable
        stride=max(1,len(self.scan_points)//80)
        points=list(self.scan_points)[::stride];observers=list(self.scan_observers)[::stride]
        rows=[ObservationPoint(float(p[0]),float(p[1]),i,float(ob[0]),float(ob[1]))
              for i,(frame,ob) in enumerate(zip(points,observers)) for p in frame]
        cfg=GeometryConfig(minimum_observer_position_count=1,ransac_iterations=100,maximum_candidate_lines=6)
        result=detect_workbay(rows,cfg)
        if result.geometry is None or not provisional_geometry_is_usable(result,cfg):
            self.event('boundary_insufficient',reason=result.reason,diagnostics=result.diagnostics,scans=self.scans,scan_error=self.scan_error);return False
        g=result.geometry;poly=list(g.bay_polygon)
        # An 8x7 prior caps, but never expands, measured side extents.
        lengths=[math.dist(g.rear_left_corner,g.entrance_left),math.dist(g.rear_right_corner,g.entrance_right)]
        if max(lengths)>self.config['prior_length_m']+1.0:
            self.event('boundary_rejected',reason='outside_open_entrance_or_prior_extent');return False
        if len(poly)==4 and all(math.isfinite(float(v)) for p in poly for v in p):
            previous=self.coverage.boundary
            if previous and max(math.dist(a,b) for a,b in zip(previous,poly))<.05:
                self.entrance_verified=all(min(math.dist(ob,e) for ob in observers)<5.4 for e in self.entrance)
                return True
            with self.lock:self.coverage.update_boundary(poly,evidence='C1_three_walls_endpoints; '+result.reason,stamp=time.monotonic())
            self.entrance=[tuple(g.entrance_left),tuple(g.entrance_right)]
            self.entrance_verified=all(min(math.dist(ob,e) for ob in observers)<5.4 for e in self.entrance)
            self.event('boundary_update',polygon=poly,entrance=self.entrance,accepted=result.accepted,entrance_range_evidence=self.entrance_verified)
            return True
        return False

    def coverage_status(self,request,response):
        with self.lock:report=self.coverage.report(self.local_pose())
        response.success=True;response.message=json.dumps(report);return response

    def path_safe(self,poses):
        try:
            home=self.map_home()
            points=[transform(pose2(p.pose),inverse(home)) for p in poses]
            if not points:return False
            # Densify segments; footprint radius encloses the production 0.4m square.
            samples=[]
            for a,b in zip(points,points[1:]):
                n=max(1,int(math.dist(a[:2],b[:2])/.05)+1)
                samples.extend(tuple(a[j]+(b[j]-a[j])*i/n for j in range(3)) for i in range(n))
            samples.append(points[-1])
            with self.lock:bad=[p for p in samples if not self.coverage.safe(p)]
            if bad:
                self.event('path_rejected',unsafe_samples=bad[:4],path_points=len(points),required_centre_clearance=self.coverage.margin)
                return False
            return True
        except Exception as error:self.event('path_check_error',reason=str(error));return False

    def goto(self,target,name,timeout=180.):
        if self.simulation:
            self.state.publish(String(data=json.dumps(dict(phase=self.phase,navigation_name=name,navigation_target=target))))
            if __import__('os').environ.get('DUAL_BAY_SIM_SCENARIO')=='blocked_point' and name=='inner_end':time.sleep(1.5)
        for attempt in range(self.config['max_replans']):
            self.resume();self.health()
            map_goal=transform(target,self.map_home());done=[]
            self.event('navigation_goal',name=name,local=target,map=map_goal,attempt=attempt)
            self.nav.goto(*map_goal,on_done=lambda ok,reason:done.append((ok,reason)))
            try:self.wait(lambda:bool(done),timeout,'navigation_timeout:'+name)
            except TimeoutError:done.append((False,'navigation_timeout'));self.nav.cancel()
            if done[0][0]:
                self.stop();self.wait_stopped()
                actual=self.local_pose()
                settle_deadline=time.monotonic()+1.
                while math.dist(actual[:2],target[:2])>.08 and time.monotonic()<settle_deadline:
                    self.health();time.sleep(.03);actual=self.local_pose()
                if math.dist(actual[:2],target[:2])<=.08 and abs(wrap(actual[2]-target[2]))>.012:
                    # Nav2 owns travel. The same bounded, measured turn used at
                    # HOME aligns final heading inside its circular safe footprint.
                    self.event('dock_heading_alignment',name=name,target_yaw=target[2],before=actual)
                    self.turn(target[2],name+'_heading');actual=self.local_pose()
                if math.dist(actual[:2],target[:2])>.08 or abs(wrap(actual[2]-target[2]))>.06:
                    done[0]=(False,'actual_pose_not_at_current_HOME_relative_goal')
                    self.event('navigation_blocked',name=name,reason=done[0][1],attempt=attempt,actual=actual,target=target,map_home=self.map_home());continue
                self.event('navigation_arrived',name=name,target=target,actual=self.local_pose(),map_home=self.map_home())
                self.coverage.visits.append(tuple(target));return
            self.stop();self.event('navigation_blocked',name=name,reason=done[0][1],attempt=attempt)
            self.wait_stopped()
            deadline=time.monotonic()+self.config['blocked_wait_s']
            while time.monotonic()<deadline:self.health();time.sleep(.05)
        raise RuntimeError('PAUSED_POINT_UNREACHABLE:'+name+'; completed='+str(self.completed_points)+'; last_failure='+done[0][1])

    def stop(self,quick=False):
        self.stop_at=time.monotonic();self.stop_base_stamp=self.base.stamp_ms if self.base else None
        self.nav.cancel();self.cmd.publish(Twist())
        request=SetBaseControlMode.Request();request.mode=2 if quick else 0
        result=self.call('/base/set_control_mode',SetBaseControlMode,request)
        if not result.accepted:raise RuntimeError('explicit_STOP_rejected:'+result.message)
        if result.requested_mode!=request.mode:raise RuntimeError('STOP_response_mode_mismatch')
        self.event('motion_control_requested',mode=request.mode,echo=result.requested_mode)

    def resume(self):
        request=SetBaseControlMode.Request();request.mode=1
        result=self.call('/base/set_control_mode',SetBaseControlMode,request)
        if not result.accepted:raise RuntimeError('motion_mode_rejected:'+result.message)
        if result.requested_mode!=1:raise RuntimeError('VELOCITY_response_mode_mismatch')
        self.event('motion_control_requested',mode=1,echo=result.requested_mode)

    def wait_stopped(self):
        self.wait(lambda:self.base is not None and time.monotonic()-getattr(self,'stop_at',0.)>=.06 and
                  self.base_at>getattr(self,'stop_at',0.) and self.p6_at>getattr(self,'stop_at',0.) and
                  time.monotonic()-self.p6_at<=.2 and -.02<=(self.get_clock().now().nanoseconds-self.p6.get('acquisition_ns',0))/1e9<=.2 and
                  (getattr(self,'stop_base_stamp',None) is None or 60<=((self.base.stamp_ms-self.stop_base_stamp)&0xffffffff)<0x80000000) and
                  time.monotonic()-self.base_at<=.2 and
                  abs(self.base.vx_actual_mm_s)<=10 and abs(self.base.wz_actual_mrad_s)<=15 and
                  not self.p6.get('tracking',True) and self.p6.get('stopped_frames',0)>=3,
                  5.,'MCU_stop_unconfirmed',motion=False)

    def turn(self,target,name):
        # All turn primitives feed the same arbiter/smoother/collision/final gate.
        self.resume();deadline=time.monotonic()+90
        while True:
            self.health();error=wrap(target-self.local_pose()[2])
            if abs(error)<.012:break
            cmd=Twist();cmd.angular.z=max(-self.turn_speed,min(self.turn_speed,1.5*error));self.cmd.publish(cmd)
            if time.monotonic()>deadline:raise TimeoutError('turn_timeout:'+name)
            time.sleep(.03)
        self.stop();self.wait_stopped();self.event('turn_complete',name=name,pose=self.local_pose())

    def fixture_observation(self,msg):
        if not self.simulation:return
        data=json.loads(msg.data);self.last_fixture[data['bay']]=data

    def observe_vehicles(self):
        now_ns=self.get_clock().now().nanoseconds
        if self.simulation:
            data=list(self.last_fixture.values())
        else:
            data=self.detect_vehicles()
        fresh_candidates=[d for d in data if d.get('valid') and -.02<=(now_ns-d['stamp_ns'])/1e9<=.5]
        self.candidate_present=bool(fresh_candidates)
        seen=set()
        for d in data:
            if sum(other['bay']==d['bay'] for other in data)>1:
                self.confirmation.reset(d['bay'],'ambiguous_multiple_vehicles');continue
            seen.add(d['bay']);self.vehicle_geometry[d['bay']]=d
            self.confirmation.update(Observation(**{k:d[k] for k in ('stamp_ns','bay','identity','confidence','position','yaw','valid','source')}),now_ns)
            if self.observed_stamps.get(d['bay'])!=d['stamp_ns']:
                self.observed_stamps[d['bay']]=d['stamp_ns']
                self.event('vehicle_observation',observation=d,age_s=(now_ns-d['stamp_ns'])/1e9,history=self.confirmation.histories.get(d['bay']),reset_reason=self.confirmation.last_reset.get(d['bay']))
        for bay in set(self.bays)-seen:
            if bay in self.confirmation.histories:self.event('vehicle_confirmation_reset',bay=bay,reason='missing_detection')
            self.confirmation.reset(bay,'missing_detection')
            proof=getattr(self,'departure_proofs',{}).get(bay)
            if proof and bay in self.confirmation.served:
                self.confirmation.departure(bay,proof['stamp_ns'],fresh=(now_ns-proof['stamp_ns'])/1e9<=.5,
                    visible=proof['visible'],geometry_empty=proof['geometry_empty'])
        self.confirmation.tick(now_ns)
        return self.confirmation.next_bay(now_ns)

    def observe_ground_paint(self):
        if not hasattr(self,'latest_images') or self.camera.pose!='DOWN':return
        stamp,group,ext=self.latest_images
        if stamp<=self.camera.resume_ns:return
        if stamp<=self.ground_paint.last_stamp or self.get_clock().now().nanoseconds-stamp>500_000_000:return
        from washbot_sight.geometry.image_codec import image_to_array
        from washbot_sight.geometry.camera_geometry import depth_scale_for_encoding
        try:
            base=self.acquisition_pose('base_footprint',stamp)
            self.ground_paint.observe(image_to_array(group['rgb']),image_to_array(group['depth'])*depth_scale_for_encoding(group['depth'].encoding),group['info'].k,ext,base,stamp)
        except ControlError:raise  # Preserve SessionRunner's STOP-first interruption.
        except Exception as error:self.event('ground_paint_unavailable',reason=str(error))

    def measured_wheels(self,vehicle,since_ns):
        msg=self.wheel_cloud
        if msg is None:return {},'no_fresh_tagged_wheel_cloud; estimates retained'
        stamp=ns(msg.header.stamp)
        if stamp<since_ns or not 0<=(self.get_clock().now().nanoseconds-stamp)/1e9<1.:
            return {},'tagged_wheel_cloud_old_or_other_vehicle_epoch'
        return {},'delivered vehicle_parts_cloud is accumulated history without per-point acquisition/identity; current wheels remain estimated'
    def detect_vehicles(self):
        if not hasattr(self,'latest_images'):return []
        stamp,group,ext=self.latest_images
        if stamp<=self.camera.resume_ns:return []
        from washbot_vehicle_detector.detector import VehicleDetector
        if not hasattr(self,'detector'):self.detector=VehicleDetector(confidence_threshold=.40)
        if stamp==getattr(self,'detected_stamp',None):return getattr(self,'detected_result',[])
        self.detected_stamp=stamp
        self.detected_result=[]
        if self.get_clock().now().nanoseconds-stamp>500_000_000:return []
        rgb=group['rgb'];depth=group['depth'];info=group['info']
        if rgb.encoding not in ('bgr8','rgb8') or depth.encoding not in ('16UC1','32FC1'):
            raise RuntimeError('unsupported_camera_image_encoding')
        image=np.ndarray((rgb.height,rgb.width,3),np.uint8,buffer=bytes(rgb.data),strides=(rgb.step,3,1))
        if rgb.encoding=='rgb8':image=image[...,::-1].copy()
        result=self.detector.detect(image)
        # Real API has no timestamp or track id. Attach the source acquisition
        # timestamp, project aligned depth, associate by geometry within a bay.
        self.event('model_inference',stamp_ns=stamp,result=result,runtime=self.detector.runtime)
        dtype=np.uint16 if depth.encoding=='16UC1' else np.float32
        z=np.ndarray((depth.height,depth.width),dtype,buffer=bytes(depth.data),strides=(depth.step,np.dtype(dtype).itemsize))
        z=z.astype(float)*(.001 if dtype==np.uint16 else 1.)
        from .dual_bay_core import quaternion_matrix
        rot=quaternion_matrix(ext['quaternion'])
        try:base=self.acquisition_pose('base_footprint',stamp)
        except ControlError:raise
        except Exception:return []
        self.departure_proofs={}
        # Independent geometric absence evidence is usable only when the whole
        # bay template is in calibrated view and >=80% depth is valid.
        from .dual_bay_core import view_visibility
        visibility=view_visibility(self.bays,base,ext,info.k,info.width,info.height)
        yy,xx=np.indices(z.shape);valid=(z>.3)&(z<7.)
        all_opt=np.stack([(xx-info.k[2])*z/info.k[0],(yy-info.k[5])*z/info.k[4],z],axis=-1)[valid][::4]
        all_base=all_opt@rot.T+ext['translation']
        objects=all_base[(all_base[:,2]>.15)&(all_base[:,2]<2.5)]
        floor_objects=np.array([transform((p[0],p[1],0),base)[:2] for p in objects])
        floor=all_base[np.abs(all_base[:,2])<.06]
        floor_home=np.array([transform((p[0],p[1],0),base)[:2] for p in floor])
        for bay,layout in self.bays.items():
            lo=np.min(layout['polygon'],axis=0);hi=np.max(layout['polygon'],axis=0)
            cells=[(x,y) for x in np.arange(lo[0]+.25,hi[0],.5) for y in np.arange(lo[1]+.25,hi[1],.5) if inside((x,y),layout['polygon'])]
            floor_proven=bool(cells) and len(floor_home)>0 and all(np.min(np.linalg.norm(floor_home-p,axis=1))<.32 for p in cells)
            self.departure_proofs[bay]=dict(stamp_ns=stamp,visible=visibility[bay]['full_template_visible'] and floor_proven,
                geometry_empty=sum(inside(p,layout['polygon']) for p in floor_objects)<5)

        out=[]
        for item in result['detections']:
            box=item['bbox'];x1,y1,x2,y2=map(int,box)
            yy,xx=np.mgrid[max(0,y1):min(z.shape[0],y2):3,max(0,x1):min(z.shape[1],x2):3]
            zz=z[yy,xx];valid=(zz>.3)&(zz<7)
            if valid.sum()<30:continue
            points=np.column_stack([(xx[valid]-info.k[2])*zz[valid]/info.k[0],(yy[valid]-info.k[5])*zz[valid]/info.k[4],zz[valid]])
            body=points@rot.T+ext['translation'];body=body[(body[:,2]>.15)&(body[:,2]<2.5)]
            if len(body)<30:continue
            points=np.array([transform((p[0],p[1],0),base)[:2] for p in body])
            center=np.median(points,axis=0)
            matches=[b for b,v in self.bays.items() if inside(center,v['polygon'])]
            if len(matches)!=1:continue
            bay=matches[0];cov=np.cov(points.T);_,vec=np.linalg.eigh(cov);axis=vec[:,-1]
            yaw=math.atan2(axis[1],axis[0]);expected=self.bays[bay]['yaw']
            if abs(wrap(yaw-expected))>math.pi/2:yaw=wrap(yaw+math.pi)
            projected=points@np.array([[math.cos(yaw),-math.sin(yaw)],[math.sin(yaw),math.cos(yaw)]])
            length,width=np.percentile(projected,95,axis=0)-np.percentile(projected,5,axis=0)
            old=self.vehicle_geometry.get(bay)
            identity=old['identity'] if old and math.dist(center,old['position'])<.3 else bay+'_'+str(stamp)
            out.append(dict(stamp_ns=stamp,bay=bay,identity=identity,confidence=item['score'],position=list(center),yaw=yaw,
                            length=float(length),width=float(width),valid=True,source='BPU_detect+aligned_depth_geometry'))
        self.detected_result=out
        return out

    def close(self):
        self.geometry_stop.set();self.geometry_thread.join(timeout=3.)
        self.events.flush();self.worker_executor.shutdown(timeout_sec=2.);self.thread.join(timeout=2.)
        self.feedback_executor.shutdown(timeout_sec=2.);self.feedback_thread.join(timeout=2.);self.feedback_node.destroy_node()
        self.feedback_cache.close()
        self.destroy_node();self.events.close()
