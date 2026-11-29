"""Native runner + gate, deterministic ROS Action servers, domain 219 only.

Servers model terminal Result latency and failure, not the Nav2 controller.
The separate native Follow / integration tests exercise the actual plugins.
"""
import copy
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String, UInt64
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import GetState, ChangeState
from nav2_msgs.action import Spin, DriveOnHeading, FollowPath
from washbot_msgs.msg import BaseLinkState, BaseState
from washbot_mode48_interfaces.msg import VehicleObservation
from washbot_mode48_interfaces.action import FollowVehicleSide
from mode48_nav2_simulator import isolated


def wait(predicate,timeout,label):
    until=time.monotonic()+timeout
    while time.monotonic()<until:
        if predicate():return
        time.sleep(.02)
    raise AssertionError('Timeout: '+label)


class Fixture(Node):
    def __init__(self,scenario):
        super().__init__('mode48_atomic_fixture')
        self.scenario=scenario;self.group=ReentrantCallbackGroup()
        self.generation=0;self.obs=None;self.status={};self.phases=[];self.events=[]
        self.commands=[];self.active=0;self.max_active=0;self.cancel_count={};self.paths=[]
        self.fault='';self.shutdown_test=False;self.lock=threading.Lock();self.triggered=False
        self.pub_obs=self.create_publisher(VehicleObservation,'/workbay_mapping/observation',qos_profile_sensor_data)
        self.pub_odom=self.create_publisher(Odometry,'/odom',10)
        self.pub_base=self.create_publisher(BaseState,'/base/state',10)
        self.pub_link=self.create_publisher(BaseLinkState,'/base/link_state',10)
        self.pub_allow=self.create_publisher(Bool,'/washbot/follow/allow_motion',10)
        self.pub_nfc=self.create_publisher(String,'/washbot/station/nfc_tag',10)
        self.pub_cmd=self.create_publisher(Twist,'/mode48/nav2/cmd_vel',1)
        self.create_subscription(UInt64,'/workbay_mapping/observation_generation',self.on_generation,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String,'/workbay_mapping/geometry_status',self.on_status,10)
        self.create_subscription(Twist,'/cmd_vel_real_test',lambda m:self.commands.append((time.monotonic(),m.linear.x,m.angular.z)),10)
        self.lifecycle_services=[]
        for n in ('controller_server','behavior_server','bt_navigator','mode48_1_perception'):
            self.lifecycle_services.append(self.create_service(GetState,'/'+n+'/get_state',self.lifecycle,callback_group=self.group))
        self.servers=[]
        for typ,name in ((FollowVehicleSide,'follow_vehicle_side'),(Spin,'spin'),(DriveOnHeading,'drive_on_heading'),(FollowPath,'follow_path')):
            self.servers.append(ActionServer(self,typ,'/'+name,
                execute_callback=lambda h,typ=typ,name=name:self.execute(h,typ,name),
                goal_callback=lambda g,name=name:self.goal(g,name),
                cancel_callback=lambda h,name=name:self.cancel(h,name),callback_group=self.group))
        self.create_timer(.02,self.sensors)

    def record(self,event,**fields):
        with self.lock:self.events.append(dict(time=time.monotonic(),event=event,**fields))

    def on_generation(self,m):self.generation=m.data;self.triggered=False
    def on_status(self,m):
        self.status=json.loads(m.data);self.phases.append(self.status.get('phase'))
    def lifecycle(self,request,response):response.current_state.id=3;return response
    def goal(self,g,name):
        self.record('goal',action=name)
        if name=='follow_path':
            self.paths.append(copy.deepcopy(g.path))
            if self.scenario=='reject':return GoalResponse.REJECT
        return GoalResponse.ACCEPT
    def cancel(self,h,name):
        self.cancel_count[name]=self.cancel_count.get(name,0)+1;self.record('cancel',action=name)
        return CancelResponse.ACCEPT
    def sensors(self):
        stamp=self.get_clock().now().to_msg()
        if self.fault!='odom':
            o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link'
            o.pose.pose.position.y=-.3515;o.pose.pose.orientation.w=1.;self.pub_odom.publish(o)
        base=BaseState();base.header.stamp=stamp;base.session_id_echo=base.boot_id=1;self.pub_base.publish(base)
        m=BaseLinkState();m.header.stamp=stamp
        m.transport_connected=m.base_state_fresh=m.ultrasonic_state_fresh=True
        m.session_ready=m.communication_ready=m.motion_allowed=True
        m.odom_availability=m.imu_availability=m.ultrasonic_availability=1
        m.session_id=m.boot_id=m.command_generation=1;m.status_flags=1
        self.pub_link.publish(m);self.pub_allow.publish(Bool(data=True));self.pub_nfc.publish(String(data='bay_start'))
        obs=VehicleObservation();obs.header.stamp=stamp;obs.header.frame_id='odom';obs.generation=self.generation
        obs.lateral=.200;obs.lateral_valid=obs.heading_valid=obs.synchronized=obs.scan_valid=True
        obs.scan_pose.y=-.3515;obs.segment_span=.5;obs.new_face_valid=True
        obs.endpoint.x=99. if self.triggered else .8;obs.endpoint_valid=not self.triggered
        obs.collision=self.fault=='collision';self.obs=obs;self.pub_obs.publish(obs)

    def execute(self,h,typ,name):
        with self.lock:self.active+=1;self.max_active=max(self.max_active,self.active)
        self.record('active',action=name)
        result=typ.Result();started=time.monotonic();pending=None;zero_at=None
        hold=120. if self.scenario=='history120' else .6
        delay=2. if self.scenario in ('delay2000','history120') else .5 if self.scenario=='delay500' else .1
        try:
            while not self.shutdown_test:
                if h.is_cancel_requested:
                    self.pub_cmd.publish(Twist());h.canceled();self.record('terminal',action=name,code=5);return result
                if name=='follow_vehicle_side':
                    if self.scenario!='follow_collision' and time.monotonic()-started>hold and pending is None:
                        pending=copy.deepcopy(self.obs);pending.edge_confirmed=True;pending.endpoint_valid=True;pending.endpoint.x=.8
                        self.pub_obs.publish(pending);self.triggered=True
                        self.pub_cmd.publish(Twist());zero_at=time.monotonic();self.record('event_zero',action=name)
                    if pending is not None:
                        self.pub_cmd.publish(Twist())
                        if time.monotonic()-zero_at>=delay:
                            result.exit_reason=FollowVehicleSide.Result.CORNER
                            s=result.corner_snapshot;s.endpoint=pending.endpoint;s.endpoint_heading=0.;s.lateral=pending.lateral
                            s.scan_stamp=pending.header.stamp;s.observation_generation=pending.generation
                            s.edge_generation=pending.generation;s.scan_pose=pending.scan_pose
                            h.succeed();self.record('terminal',action=name,code=4);return result
                    else:
                        cmd=Twist();cmd.linear.x=.025;self.pub_cmd.publish(cmd)
                elif name=='follow_path':
                    if self.scenario=='aborted' and time.monotonic()-started>.3:
                        self.pub_cmd.publish(Twist());h.abort();self.record('terminal',action=name,code=6);return result
                    cmd=Twist();cmd.linear.x=.02;self.pub_cmd.publish(cmd)
                else:
                    self.pub_cmd.publish(Twist());h.succeed();self.record('terminal',action=name,code=4);return result
                time.sleep(.02)
            h.abort();return result
        finally:
            with self.lock:self.active-=1

    def call(self,typ,name,request):
        client=self.create_client(typ,name,callback_group=self.group)
        wait(client.service_is_ready,20,name+' service')
        f=client.call_async(request);wait(f.done,20,name+' response');return f.result()


def run(scenario):
    isolated();out=Path('/tmp/mode48_atomic_equivalent');out.mkdir(exist_ok=True)
    log=[];processes=[];rclpy.init();fixture=Fixture(scenario)
    executor=MultiThreadedExecutor(num_threads=6);executor.add_node(fixture)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    report={'scenario':scenario,'passed':False}
    sessions_before=set(Path('/tmp').glob('mode48_1_session_*.jsonl'))
    try:
        from ament_index_python.packages import get_package_share_directory
        xml=str(Path(get_package_share_directory('washbot_decision'))/'config/bt/mode48_1.xml')
        for exe,args in [('mode48_safety_gate',[]),('mode48_1_bt_runner',['--ros-args','-p','tree_file:='+xml])]:
            h=open(out/(scenario+'-'+exe+'.log'),'w');log.append(h)
            processes.append(subprocess.Popen(['ros2','run','washbot_decision',exe]+args,stdout=h,stderr=subprocess.STDOUT,start_new_session=True))
        for transition in (1,3):
            request=ChangeState.Request();request.transition.id=transition
            assert fixture.call(ChangeState,'/mode48_1_bt_runner/change_state',request).success
        wait(lambda:fixture.status.get('ready'),30,'runner ready')
        assert fixture.call(Trigger,'/workbay_mapping/start',Trigger.Request()).success
        if scenario=='follow_collision':
            wait(lambda:fixture.status.get('action_status')=='RUNNING',10,'follow running')
            generation=fixture.generation;fixture.fault='collision'
            wait(lambda:fixture.status.get('execution_state')=='PAUSED_SAFETY',8,'collision safety pause')
            wait(lambda:fixture.cancel_count.get('follow_vehicle_side')==1,5,'follow cancel')
            wait(lambda:fixture.status.get('last_result')=='CANCELED',5,'canceled last_result')
        else:
            wait(lambda:len(fixture.paths)>0,140 if scenario=='history120' else 15,'corner path from frozen result')
            assert fixture.cancel_count.get('follow_vehicle_side',0)==0
            assert max(p.pose.position.x for p in fixture.paths[0].poses)<2.,'new endpoint overwrote snapshot'
            if scenario in ('reject','aborted'):
                wait(lambda:fixture.status.get('phase')=='RECOVERY',5,'native failure recovery')
                assert fixture.status.get('last_result')==('REJECTED' if scenario=='reject' else 'ABORTED'),fixture.status
            elif scenario in ('corner_odom','corner_odom_long'):
                wait(lambda:fixture.status.get('action_status')=='RUNNING',5,'path active')
                generation=fixture.generation;fixture.fault='odom'
                wait(lambda:fixture.status.get('execution_state')=='PAUSED_DATA',8,'odom data pause')
                wait(lambda:fixture.cancel_count.get('follow_path')==1,5,'path canceled')
                wait(lambda:fixture.status.get('last_result')=='CANCELED',5,'path canceled last_result')
                if scenario=='corner_odom_long':time.sleep(8.)
        if scenario in ('follow_collision','corner_odom','corner_odom_long'):
            wait(lambda:len(fixture.commands)>3 and all(v==0 and w==0 for _,v,w in fixture.commands[-3:]),3,'gate zero')
            fixture.fault=''
            if scenario=='follow_collision':
                time.sleep(.8)
                assert fixture.status.get('execution_state')=='PAUSED_SAFETY'
                assert fixture.call(Trigger,'/workbay_mapping/resume',Trigger.Request()).success
                wait(lambda:fixture.status.get('execution_state')=='RUNNING',10,'manual safety resume')
            else:
                wait(lambda:len(fixture.paths)>=2,15,'replanned corner transaction')
                assert fixture.generation==generation,'trusted frozen intent must retain its generation'
                assert fixture.status.get('corner_count')==0
                assert max(p.pose.position.x for p in fixture.paths[1].poses)<2.,'fresh endpoint overwrote immutable intent' 
        owners=fixture.get_publishers_info_by_topic('/cmd_vel_real_test')
        report['observed_owner_names']=[o.node_name for o in owners]
        assert len(owners)==1 and owners[0].node_name=='mode48_safety_gate'
        assert fixture.max_active==1,fixture.events
        assert None not in fixture.phases and 'NONE' not in fixture.phases
        # Ordering is checked against server callbacks, not independent DDS
        # status arrival order, which can legitimately be reordered.
        for i,event in enumerate(fixture.events):
            if event['event']=='goal' and event['action']=='follow_path':
                prior=fixture.events[:i]
                terminal=max(e['time'] for e in prior if e['event']=='terminal' and e['action']=='follow_vehicle_side')
                zero=max(e['time'] for e in prior if e['event']=='event_zero')
                assert zero<terminal<=event['time']
        report.update(passed=True,owner=owners[0].node_name,publisher_count=len(owners),normal_follow_cancel=fixture.cancel_count.get('follow_vehicle_side',0) if scenario!='follow_collision' else None)
    except Exception as e:report['error']=repr(e);raise
    finally:
        report.update(events=fixture.events,phases=fixture.phases,max_active=fixture.max_active,cancels=fixture.cancel_count,status=fixture.status)
        try:
            fixture.call(Trigger,'/workbay_mapping/abort',Trigger.Request())
            wait(lambda:fixture.status.get('phase')=='ABORTED',5,'cleanup abort')
        except Exception:pass
        fixture.shutdown_test=True
        for p in reversed(processes):
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        for h in log:h.close()
        for p in set(Path('/tmp').glob('mode48_1_session_*.jsonl'))-sessions_before:
            (out/(scenario+'-'+p.name)).write_bytes(p.read_bytes())
        executor.shutdown();fixture.destroy_node();rclpy.shutdown();thread.join(timeout=2)
        (out/(scenario+'.json')).write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':
    for scenario in sys.argv[1:] or ['one_scan','delay500','delay2000','reject','aborted','follow_collision','corner_odom','corner_odom_long','history120']:
        run(scenario)
