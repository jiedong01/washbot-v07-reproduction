"""Actual runner/gate with cancellable Actions and timed input fault injection."""
import copy,json,os,signal,subprocess,threading,time,math
from pathlib import Path
from types import SimpleNamespace
import rclpy
from rclpy.executors import MultiThreadedExecutor
from geometry_msgs.msg import Twist
from nav2_msgs.action import Spin
from std_srvs.srv import Trigger
from lifecycle_msgs.srv import ChangeState
from washbot_mode48_interfaces.action import FollowVehicleSide
from run_mode48_robust_adjust import PhysicalFixture
from run_mode48_atomic_faults import wait
from mode48_nav2_simulator import isolated

class PauseFixture(PhysicalFixture):
    def __init__(self):
        self.interruptions=1
        self.finish_spontaneously=False
        self.drop_odom=False;self.bad_scan=False;self.collision=False;self.spin_targets=[];self.status_history=[]
        super().__init__('residual')
        self.old_goal_id=None
        self.old_feedback=self.create_publisher(Spin.Impl.FeedbackMessage,'/spin/_action/feedback',10)
        self.create_timer(.02,self.publish_old_feedback)
        odom=self.pub_odom;obs=self.pub_obs
        self.pub_odom=SimpleNamespace(publish=lambda m:None if self.drop_odom else odom.publish(m))
        def observation(m):
            m=copy.deepcopy(m);m.synchronized=not self.bad_scan;m.collision=self.collision;obs.publish(m)
        self.pub_obs=SimpleNamespace(publish=observation)
    def publish_old_feedback(self):
        if self.old_goal_id is not None and not os.environ.get('MODE48_TEST_NO_OLD_FEEDBACK'):
            msg=Spin.Impl.FeedbackMessage();msg.goal_id=self.old_goal_id
            msg.feedback.angular_distance_traveled=999.
            self.old_feedback.publish(msg)
    def on_status(self,m):
        super().on_status(m);self.status_history.append((time.monotonic(),copy.deepcopy(self.status)))
    def execute(self,h,typ,name):
        with self.lock:self.active+=1;self.max_active=max(self.max_active,self.active)
        result=typ.Result();self.record('active',action=name)
        try:
            if name=='follow_vehicle_side':
                self.follow_count+=1
                if self.follow_count==1:
                    wait(lambda:self.obs is not None,2,'obs');result.exit_reason=FollowVehicleSide.Result.ADJUST;result.adjust_trigger=self.obs
                else:
                    while not h.is_cancel_requested and not self.shutdown_test:time.sleep(.01)
                    h.canceled();return result
            elif name=='spin':
                self.spin_targets.append(h.request.target_yaw)
                if len(self.spin_targets)<=self.interruptions:
                    # Partial execution, then wait until the controller cancels.
                    for _ in range(5):self.yaw+=h.request.target_yaw/20;time.sleep(.03)
                    until=time.monotonic()+10
                    while not h.is_cancel_requested and not self.finish_spontaneously and not self.shutdown_test and time.monotonic()<until:time.sleep(.01)
                    if self.finish_spontaneously:
                        self.old_goal_id=h.goal_id;h.abort();self.record('terminal',action=name,code=6);return result
                    assert h.is_cancel_requested,'pause did not cancel active Spin'
                    self.old_goal_id=h.goal_id;time.sleep(.3);h.canceled();self.record('terminal',action=name,code=5);return result
                count=max(1,math.ceil(abs(h.request.target_yaw)/.01))
                for _ in range(count):
                    if h.is_cancel_requested:h.canceled();return result
                    self.yaw+=h.request.target_yaw/count;time.sleep(.03)
            elif name=='drive_on_heading':
                self.drive_count+=1;self.lateral=.19
            self.pub_cmd.publish(Twist());h.succeed();self.record('terminal',action=name,code=4);return result
        finally:
            with self.lock:self.active-=1

def run(scenario):
    isolated();out=Path('/tmp/mode48_paused_data');out.mkdir(exist_ok=True)
    rclpy.init();f=PauseFixture();f.interruptions=6 if scenario=='repeated' else 1;ex=MultiThreadedExecutor(num_threads=6);ex.add_node(f)
    thread=threading.Thread(target=ex.spin,daemon=True);thread.start();procs=[];logs=[]
    before=set(Path('/tmp').glob('mode48_1_session_*.jsonl'));report={'scenario':scenario,'passed':False};stopped_pid=None
    try:
        from ament_index_python.packages import get_package_share_directory
        xml=str(Path(get_package_share_directory('washbot_decision'))/'config/bt/mode48_1.xml')
        for name,args in [('mode48_safety_gate',[]),('mode48_1_bt_runner',['--ros-args','-p','tree_file:='+xml])]:
            log=open(out/(scenario+'-'+name+'.log'),'w');logs.append(log)
            procs.append(subprocess.Popen(['ros2','run','washbot_decision',name]+args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        for transition in (1,3):
            req=ChangeState.Request();req.transition.id=transition;assert f.call(ChangeState,'/mode48_1_bt_runner/change_state',req).success
        wait(lambda:f.status.get('ready'),30,'ready');assert f.call(Trigger,'/workbay_mapping/start',Trigger.Request()).success
        wait(lambda:len(f.spin_targets)==1,12,'initial Spin');time.sleep(.2)
        original=f.spin_targets[0]
        if scenario=='terminal_race':
            candidates=[]
            for p in Path('/proc').iterdir():
                if not p.name.isdigit():continue
                try:
                    if b'ROS_DOMAIN_ID=219' in (p/'environ').read_bytes().split(b'\0') and any(a.endswith(b'/mode48_1_bt_runner') for a in (p/'cmdline').read_bytes().split(b'\0')):candidates.append(int(p.name))
                except OSError:pass
            assert len(candidates)==1,candidates
            stopped_pid=candidates[0];os.kill(stopped_pid,signal.SIGSTOP)
            f.drop_odom=True;f.bad_scan=True;f.finish_spontaneously=True
            # Keep the terminal queued without also expiring the 250ms safety link lease.
            # Data faults remain injected after SIGCONT, independently causing PAUSED_DATA.
            wait(lambda:f.active==0,3,'Result queued before halt');time.sleep(.08)
            os.kill(stopped_pid,signal.SIGCONT);stopped_pid=None
        else:f.drop_odom=True;f.bad_scan=True
        wait(lambda:f.status.get('execution_state')=='PAUSED_DATA',5,'data pause')
        assert f.status['phase']=='ADJUST' and f.status['corner_count']==0
        wait(lambda:{'odom_delayed','scan_odom_unsynchronized'}<=set(f.status.get('blocking_reasons',[])),2,'both independent data blockers after odom lease expires')
        expected_cancels=0 if scenario=='terminal_race' else f.interruptions
        wait(lambda:f.cancel_count.get('spin',0)==(0 if scenario=='terminal_race' else 1),5,'cancel only when still active');wait(lambda:f.active==0,5,'terminal')
        wait(lambda:len(f.commands)>3 and all(v==0 and w==0 for _,v,w in f.commands[-3:]),3,'zero')
        if scenario=='repeated':
            for cycle in range(1,6):
                f.drop_odom=False;f.bad_scan=False
                wait(lambda:len(f.spin_targets)==cycle+1,10,'repeated fresh Spin')
                time.sleep(.2);f.drop_odom=True;f.bad_scan=True
                wait(lambda:f.status.get('execution_state')=='PAUSED_DATA',5,'repeated pause')
                wait(lambda:f.cancel_count.get('spin')==cycle+1 and f.active==0,5,'repeated cancel terminal')
                assert f.status['phase']=='ADJUST' and f.status['adjust_iteration']==0,'data gaps consumed convergence budget'
        f.lateral=.19 # New in-band geometry requires opposite heading correction.
        if scenario=='flap':
            for _ in range(5):
                f.drop_odom=False;f.bad_scan=False;time.sleep(.08)
                f.bad_scan=True;time.sleep(.10)
                assert len(f.spin_targets)==1 and f.active==0
        if scenario=='safety':
            f.collision=True
            wait(lambda:f.status.get('execution_state')=='PAUSED_SAFETY',3,'safety upgrade')
            f.drop_odom=False;f.bad_scan=False;time.sleep(.8)
            assert f.status['execution_state']=='PAUSED_SAFETY' and len(f.spin_targets)==1
            assert not f.call(Trigger,'/workbay_mapping/resume',Trigger.Request()).success
            f.collision=False;time.sleep(.8)
            assert f.status['execution_state']=='PAUSED_SAFETY' and len(f.spin_targets)==1
            assert f.call(Trigger,'/workbay_mapping/resume',Trigger.Request()).success
        else:f.drop_odom=False;f.bad_scan=False
        healthy=time.monotonic()
        wait(lambda:len(f.spin_targets)>=f.interruptions+1,15,'fresh replan')
        assert time.monotonic()-healthy>=.2
        assert original>0 and f.spin_targets[-1]<0,'old Spin remainder resumed instead of fresh geometry'
        wait(lambda:f.follow_count>=2,15,'Verify and return to Follow')
        assert f.max_active==1 and f.cancel_count.get('spin',0)==expected_cancels
        assert all(state.get('feedback',0)!=999 for _,state in f.status_history),'retired Action feedback reached business state'
        owners=f.get_publishers_info_by_topic('/cmd_vel_real_test');assert len(owners)==1 and owners[0].node_name=='mode48_safety_gate'
        sessions=set(Path('/tmp').glob('mode48_1_session_*.jsonl'))-before;assert len(sessions)==1
        session=next(iter(sessions));events=[json.loads(x) for x in session.read_text().splitlines()]
        assert sum(e['event']=='Pause entered' for e in events)==f.interruptions
        assert sum(e['event']=='Data recovery replan' for e in events)==f.interruptions
        assert any(e['event']=='Verify adjust' and e['verify']=='IN_BAND' for e in events)
        assert not any(e['event']=='Transaction invalidated' for e in events)
        (out/(scenario+'-session.jsonl')).write_text(session.read_text())
        report.update(passed=True,spin_targets=f.spin_targets,max_active=f.max_active,cancels=f.cancel_count,owner=owners[0].node_name)
    except Exception as e:report['error']=repr(e);raise
    finally:
        if stopped_pid:os.kill(stopped_pid,signal.SIGCONT)
        report.update(status=f.status,history=f.status_history,events=f.events)
        try:f.call(Trigger,'/workbay_mapping/abort',Trigger.Request());wait(lambda:f.status.get('phase')=='ABORTED',5,'abort')
        except Exception:pass
        f.shutdown_test=True
        for p in procs:
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in procs:
            try:p.wait(8)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        ex.shutdown();thread.join();f.destroy_node();rclpy.shutdown()
        for log in logs:log.close()
        (out/(scenario+'.json')).write_text(json.dumps(report,indent=2));print(scenario,report['passed'],report.get('error',''),flush=True)

if __name__=='__main__':
    import sys
    for scenario in sys.argv[1:] or ['gap','flap','safety','repeated','terminal_race']:run(scenario)
