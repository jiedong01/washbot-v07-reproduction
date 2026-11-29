"""Actual production BT + gate, deterministic actions, isolated domain only."""
import json,math,os,signal,subprocess,sys,threading,time
from pathlib import Path
import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import ChangeState
from washbot_mode48_interfaces.action import FollowVehicleSide
from run_mode48_robust_adjust import PhysicalFixture
from run_mode48_atomic_faults import wait
from mode48_nav2_simulator import isolated

class Observer:
    def __init__(self,pub,fixture):self.pub=pub;self.f=fixture
    def publish(self,o):
        f=self.f
        near=f.scenario in ('safe_near','bounded','candidate_lost') or f.edge_on
        if near:
            o.edge_candidate=o.endpoint_valid=True
            o.endpoint.x=.20 if f.scenario=='bounded' else .10
            o.endpoint.y=-.3865+o.lateral+.1515
            o.edge_confirmed=f.confirmed
        if f.scenario=='candidate_lost' and time.monotonic()-f.began>2:o.edge_candidate=o.endpoint_valid=False
        if f.missing:o.heading_valid=False
        self.pub.publish(o)

class PreFixture(PhysicalFixture):
    def __init__(self,scenario):
        self.edge_on=False;self.confirmed=False;self.missing=False;self.began=time.monotonic()
        super().__init__(scenario)
        self.lateral=.13 if scenario=='bounded' else .17 if scenario in ('safe_near','candidate_lost') else .28
        self.pub_obs=Observer(self.pub_obs,self)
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
                result.exit_reason=FollowVehicleSide.Result.PRE_CORNER if self.scenario in ('safe_near','bounded','candidate_lost') else FollowVehicleSide.Result.ADJUST
                result.adjust_trigger=self.obs
            elif name=='follow_path':
                while not h.is_cancel_requested and not self.shutdown_test:time.sleep(.01)
                h.canceled();self.record('terminal',action=name,code=5);return result
            else:
                start=time.monotonic();initial_yaw=self.yaw
                duration=max(.5,abs(h.request.target_yaw)/.10) if name=='spin' else .5
                if name=='drive_on_heading' and self.scenario=='edge_during_drive':self.edge_on=True
                while time.monotonic()-start<duration:
                    if h.is_cancel_requested:
                        time.sleep(.15);self.pub_cmd.publish(Twist());h.canceled();self.record('terminal',action=name,code=5);return result
                    if name=='spin':self.yaw=initial_yaw+h.request.target_yaw*min(1.,(time.monotonic()-start)/duration)
                    time.sleep(.01)
                if name=='spin':self.yaw=initial_yaw+h.request.target_yaw
                else:
                    self.drive_count+=1
                    self.lateral-=h.request.target.x*math.sin(self.yaw)
                    if self.scenario!='candidate_lost':self.confirmed=True
                if self.scenario=='heading_missing' and name=='spin' and self.drive_count:
                    self.edge_on=True;self.missing=True
            self.pub_cmd.publish(Twist());h.succeed();self.record('terminal',action=name,code=4);return result
        finally:
            with self.lock:self.active-=1

def run(scenario):
    isolated();out=Path('/tmp/mode48_pre_corner');out.mkdir(exist_ok=True)
    rclpy.init();f=PreFixture(scenario);ex=MultiThreadedExecutor(num_threads=6);ex.add_node(f)
    th=threading.Thread(target=ex.spin,daemon=True);th.start();procs=[];logs=[];before=set(Path('/tmp').glob('mode48_1_session_*.jsonl'));report=dict(scenario=scenario,passed=False)
    try:
        from ament_index_python.packages import get_package_share_directory
        xml=str(Path(get_package_share_directory('washbot_decision'))/'config/bt/mode48_1.xml')
        for exe,args in [('mode48_safety_gate',[]),('mode48_1_bt_runner',['--ros-args','-p','tree_file:='+xml])]:
            log=(out/(scenario+'-'+exe+'.log')).open('w');logs.append(log)
            procs.append(subprocess.Popen(['ros2','run','washbot_decision',exe]+args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        for i in (1,3):
            req=ChangeState.Request();req.transition.id=i;assert f.call(ChangeState,'/mode48_1_bt_runner/change_state',req).success
        wait(lambda:f.status.get('ready'),30,'ready');assert f.call(Trigger,'/workbay_mapping/start',Trigger.Request()).success
        wait(lambda:'PRE_CORNER' in f.phases,25,'PRE_CORNER reached')
        if scenario in ('safe_near','bounded'):wait(lambda:len(f.paths)>0,25,'corner after fresh bounded plan')
        elif scenario=='edge_during_drive':wait(lambda:f.cancel_count.get('drive_on_heading',0)==1,10,'old drive canceled')
        elif scenario=='heading_missing':
            wait(lambda:f.status.get('phase')=='RECOVERY',12,'bounded reacquire ends explicitly')
            assert f.status['recovery_reason']=='pre_corner_reacquire_timeout',f.status
        else:wait(lambda:f.follow_count>=2,25,'false candidate returns Follow')
        assert f.max_active<=1
        events=[json.loads(l) for p in set(Path('/tmp').glob('mode48_1_session_*.jsonl'))-before for l in p.read_text().splitlines()]
        plans=[e for e in events if e['event']=='Pre-corner plan']
        if scenario=='safe_near':assert all(e['step_delta']==0 for e in plans)
        if scenario=='bounded':assert plans and plans[0]['drive_distance']<.20
        report.update(passed=True,max_active=f.max_active,cancels=f.cancel_count,status=f.status,plans=plans,events=f.events)
        (out/(scenario+'-session.jsonl')).write_text('\n'.join(json.dumps(e) for e in events)+'\n')
    except Exception as e:report.update(error=repr(e),status=f.status,events=f.events);raise
    finally:
        try:f.call(Trigger,'/workbay_mapping/abort',Trigger.Request())
        except Exception:pass
        f.shutdown_test=True
        for p in procs:
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in procs:
            try:p.wait(8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        ex.shutdown();f.destroy_node();rclpy.shutdown();th.join(2)
        for h in logs:h.close()
        (out/(scenario+'.json')).write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)
if __name__=='__main__':
    for s in sys.argv[1:] or ['safe_near','bounded','edge_during_drive','heading_missing','candidate_lost']:run(s)
