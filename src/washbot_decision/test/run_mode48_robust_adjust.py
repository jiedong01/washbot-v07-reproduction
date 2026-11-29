"""Actual BT runner: residual-speed handoff, timeout, overshoot and convergence bounds."""
import json, math, os, signal, subprocess, sys, threading, time
from pathlib import Path
import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import ChangeState
from washbot_msgs.msg import BaseState, BaseLinkState
from washbot_mode48_interfaces.msg import VehicleObservation
from washbot_mode48_interfaces.action import FollowVehicleSide
from run_mode48_atomic_faults import Fixture, wait
from mode48_nav2_simulator import isolated


class PhysicalFixture(Fixture):
    def __init__(self, scenario):
        self.lateral=.40 if scenario=='multi' else .285
        self.yaw=0.;self.residual_until=0.;self.follow_count=0;self.drive_count=0
        self.residual_v=0.;self.residual_w=0.;self.last_terminal=0.
        super().__init__(scenario)

    def sensors(self):
        stamp=self.get_clock().now().to_msg();now=time.monotonic()
        residual=now<self.residual_until
        v=self.residual_v if residual else 0.;w=self.residual_w if residual else 0.
        o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link'
        o.pose.pose.position.y=-.3865
        o.pose.pose.orientation.z=math.sin(self.yaw/2);o.pose.pose.orientation.w=math.cos(self.yaw/2)
        o.twist.twist.linear.x=v;o.twist.twist.angular.z=w;self.pub_odom.publish(o)
        b=BaseState();b.header.stamp=stamp;b.session_id_echo=b.boot_id=1
        b.vx_actual_mm_s=round(v*1000);b.wz_actual_mrad_s=round(w*1000)
        b.left_velocity_mm_s=round((v-.15*w)*1000);b.right_velocity_mm_s=round((v+.15*w)*1000);self.pub_base.publish(b)
        m=BaseLinkState();m.header.stamp=stamp
        m.transport_connected=m.base_state_fresh=m.ultrasonic_state_fresh=True
        m.session_ready=m.communication_ready=m.motion_allowed=True
        m.odom_availability=m.imu_availability=m.ultrasonic_availability=1
        m.session_id=m.boot_id=m.command_generation=1;m.status_flags=1
        self.pub_link.publish(m);self.pub_allow.publish(Bool(data=True));self.pub_nfc.publish(String(data='bay_start'))
        obs=VehicleObservation();obs.header.stamp=stamp;obs.header.frame_id='odom';obs.generation=self.generation
        obs.lateral=self.lateral;obs.lateral_valid=obs.heading_valid=obs.scan_valid=obs.synchronized=True
        obs.surface_heading=-self.yaw;obs.scan_pose.theta=self.yaw;obs.scan_pose.y=o.pose.pose.position.y
        self.obs=obs;self.pub_obs.publish(obs)

    def execute(self,h,typ,name):
        with self.lock:self.active+=1;self.max_active=max(self.max_active,self.active)
        result=typ.Result()
        try:
            if name=='follow_vehicle_side':
                self.follow_count+=1
                if self.follow_count>1:
                    while not h.is_cancel_requested and not self.shutdown_test:time.sleep(.01)
                    h.canceled();return result
                wait(lambda:self.obs is not None,2,'observation')
                result.exit_reason=FollowVehicleSide.Result.ADJUST;result.adjust_trigger=self.obs
            else:
                if name=='spin':
                    count=max(1,math.ceil(abs(h.request.target_yaw)/.01))
                    for _ in range(count):self.yaw+=h.request.target_yaw/count;time.sleep(.02)
                else:time.sleep(.1)
                self.residual_until=time.monotonic()+(.3 if self.scenario!='settle_timeout' else 30.)
                self.residual_v=.015 if name=='drive_on_heading' else 0.
                self.residual_w=.10 if name=='spin' else 0.
                if name=='drive_on_heading':
                    self.drive_count+=1
                    if self.scenario=='overshoot':self.lateral=.14 if self.drive_count==1 else .200
                    elif self.scenario=='multi':self.lateral-=.035
                    elif self.scenario!='nonconvergent':self.lateral=.195
            self.pub_cmd.publish(Twist());h.succeed();self.last_terminal=time.monotonic()
            self.record('terminal',action=name,code=4);return result
        finally:
            with self.lock:self.active-=1


def run(scenario):
    isolated();out=Path('/tmp/mode48_robust_adjust');out.mkdir(exist_ok=True)
    rclpy.init();fixture=PhysicalFixture(scenario);executor=MultiThreadedExecutor(num_threads=6);executor.add_node(fixture)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start();procs=[];logs=[]
    before=set(Path('/tmp').glob('mode48_1_session_*.jsonl'));report=dict(scenario=scenario,passed=False)
    try:
        from ament_index_python.packages import get_package_share_directory
        xml=str(Path(get_package_share_directory('washbot_decision'))/'config/bt/mode48_1.xml')
        for exe,args in [('mode48_safety_gate',[]),('mode48_1_bt_runner',['--ros-args','-p','tree_file:='+xml])]:
            f=open(out/(scenario+'-'+exe+'.log'),'w');logs.append(f)
            procs.append(subprocess.Popen(['ros2','run','washbot_decision',exe]+args,stdout=f,stderr=subprocess.STDOUT,start_new_session=True))
        for transition in [1,3]:
            req=ChangeState.Request();req.transition.id=transition
            assert fixture.call(ChangeState,'/mode48_1_bt_runner/change_state',req).success
        wait(lambda:fixture.status.get('ready'),30,'ready')
        assert fixture.call(Trigger,'/workbay_mapping/start',Trigger.Request()).success
        if scenario in ['settle_timeout','nonconvergent']:
            wait(lambda:fixture.status.get('phase')=='RECOVERY',45,'bounded recovery')
            expected='settle_timeout' if scenario=='settle_timeout' else 'adjust_convergence_failed'
            assert fixture.status.get('recovery_reason')==expected,fixture.status
            if scenario=='settle_timeout':assert fixture.drive_count==0
        else:
            wait(lambda:fixture.follow_count>=2,45,'converged back to Follow')
            if scenario=='overshoot':assert fixture.status['overshoot_count']==1
            if scenario=='multi':assert fixture.drive_count==5
        assert fixture.max_active<=1,fixture.events
        files=set(Path('/tmp').glob('mode48_1_session_*.jsonl'))-before
        assert len(files)==1
        events=[json.loads(x) for x in next(iter(files)).read_text().splitlines()]
        for e in events:
            if e['event']=='Physical settle' and e['settled']:
                assert abs(e['actual_vx'])<.007 and abs(e['actual_wz'])<.015
                assert abs(e['wheel_left'])<.007 and abs(e['wheel_right'])<.007
        for i,e in enumerate(events):
            if e['event']=='Action goal sent' and e['node'] in ['Nav2DriveOnHeading','Nav2SpinBack']:
                settles=[x for x in events[:i] if x['event']=='Physical settle' and x['settled']]
                assert settles and settles[-1]['settle_duration_ms']>=600,settles
        for i,e in enumerate(fixture.events):
            if e['event']=='goal':
                previous=[x for x in fixture.events[:i] if x['event']=='terminal']
                if previous and previous[-1]['action'] in ['spin','drive_on_heading']:
                    assert e['time']-previous[-1]['time']>=.65,(e,previous[-1])
        if scenario=='overshoot':
            plans=[e for e in events if e['event']=='Adjust plan']
            assert plans[1]['step_delta']<0 and abs(plans[1]['step_delta'])<=.0175
        report.update(passed=True,events=fixture.events,status=fixture.status,max_active=fixture.max_active)
        (out/(scenario+'-session.jsonl')).write_text(next(iter(files)).read_text())
    except Exception as e:report.update(error=repr(e),status=fixture.status,events=fixture.events);raise
    finally:
        try:fixture.call(Trigger,'/workbay_mapping/abort',Trigger.Request());wait(lambda:fixture.status.get('phase')=='ABORTED',5,'abort')
        except Exception:pass
        fixture.shutdown_test=True
        for p in procs:
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in procs:
            try:p.wait(8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        executor.shutdown();fixture.destroy_node();rclpy.shutdown();thread.join(2)
        for f in logs:f.close()
        (out/(scenario+'.json')).write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)

if __name__=='__main__':
    for scenario in sys.argv[1:] or ['residual','settle_timeout','overshoot','multi','nonconvergent']:run(scenario)

