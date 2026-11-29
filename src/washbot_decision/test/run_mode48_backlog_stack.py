"""Production launch/runner/gate in domain 219, 500ms consumer process pause."""
import os,time,signal,subprocess,json,sys
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='219' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
import rclpy
from run_mode48_nav2_integration import Test
root=Path('/tmp/mode48_backlog_stack')/str(time.time_ns());root.mkdir(parents=True)
deep='--deep-control' in sys.argv
env=os.environ.copy();env['MODE48_SYNC_TRACE_DIR']=str(root);env['MODE48_TIMING_DIR']=str(root)
procs=[];logs=[];node=None;paused=False;pid=None;report={'passed':False,'transport_policy':'DEEP_CONTROL' if deep else 'LATEST_STATE'}
def spawn(args,label):
 f=(root/(label+'.log')).open('w');logs.append(f);procs.append(subprocess.Popen(args,env=env,stdout=f,stderr=f,start_new_session=True))
try:
 launch=['ros2','launch','washbot_bringup','washbot_navigation.launch.py']
 if deep:
  # Isolated control only: load the installed production launch verbatim except
  # for a prefix that overrides perception transport constants in this process.
  from ament_index_python.packages import get_package_share_directory
  wrapper=root/'deep_control.py'
  wrapper.write_text("import runpy,sys\nimport washbot_decision.mode48_1_perception_node as m\nm.ODOM_TRANSPORT_DEPTH=20;m.SCAN_TRANSPORT_DEPTH=20\nsys.argv=sys.argv[1:]\nrunpy.run_path(sys.argv[0],run_name='__main__')\n")
  original=(Path(get_package_share_directory('washbot_bringup'))/'launch/washbot_navigation.launch.py').read_text()
  needle="Node(package='washbot_decision', executable='mode48_1_perception',"
  assert original.count(needle)==1
  control=root/'deep_control.launch.py'
  control.write_text(original.replace(needle,needle+" prefix='python3 "+str(wrapper)+"',"))
  launch=['ros2','launch',str(control)]
 spawn(['python3',str(Path(__file__).with_name('mode48_nav2_simulator.py')),'--cmd-topic','/mode48/test/cmd','--lateral','.172'],'simulator')
 spawn(launch+['protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_nav2:=true','autostart:=true','mode48_1_nav2:=true','mode48_output_topic:=/mode48/test/cmd','max_nav_linear_speed:=0.025','max_nav_angular_speed:=0.12','start_robot_state_publisher:=false','start_ekf:=false','rviz:=false'],'navigation')
 rclpy.init();node=Test('/mode48/test/cmd');node.wait(lambda:node.status.get('ready'),75,'ready')
 ready=subprocess.run([sys.executable,'-m','washbot_decision.mode48_1_readiness','--ros-args','-p','output_topic:=/mode48/test/cmd'],capture_output=True,text=True,timeout=60)
 report['production_readiness']=ready.stdout;assert ready.returncode==0,ready.stdout+ready.stderr
 node.service('start');node.wait(lambda:node.status.get('action')=='follow_vehicle_side' and node.status.get('action_status')=='RUNNING',30,'FOLLOW')
 until=time.monotonic()+.5;node.wait(lambda:time.monotonic()>until,2,'stable')
 candidates=[]
 for p in Path('/proc').iterdir():
  if not p.name.isdigit():continue
  try:
   args=(p/'cmdline').read_bytes().split(b'\0');environment=(p/'environ').read_bytes().split(b'\0')
   if b'ROS_DOMAIN_ID=219' in environment and any(a.endswith(b'/mode48_1_perception') for a in args):candidates.append(int(p.name))
  except OSError:pass
 assert len(candidates)==1,candidates;pid=candidates[0]
 report['qos']={}
 for topic in ['/odom','/scan','/workbay_mapping/observation']:
  report['qos'][topic]={'publishers':[(x.node_name,x.qos_profile.depth) for x in node.get_publishers_info_by_topic(topic)],'subscriptions':[(x.node_name,x.qos_profile.depth) for x in node.get_subscriptions_info_by_topic(topic)]}
 report['block_begin']=time.monotonic();os.kill(pid,signal.SIGSTOP);paused=True
 node.wait(lambda:node.status.get('execution_state')=='PAUSED_DATA',.49,'PAUSED_DATA while publishers continue')
 report['pause_status']=dict(node.status);assert node.status['phase']=='FOLLOW'
 node.wait(lambda:time.monotonic()-report['block_begin']>=.5,1,'500ms pause')
 report['release_mono_ns']=time.monotonic_ns();report['release_wall_ns']=time.time_ns();os.kill(pid,signal.SIGCONT);paused=False
 node.wait(lambda:node.status.get('execution_state')=='RUNNING' and node.status.get('action')=='follow_vehicle_side' and node.status.get('action_status')=='RUNNING',8,'latest-state recovery')
 report['resume_latency_ms']=(time.monotonic_ns()-report['release_mono_ns'])*1e-6
 epoch=node.status['pause_generation'];before=len(node.seen);until=time.monotonic()+2
 node.wait(lambda:time.monotonic()>until,3,'no second backlog loop')
 assert all(e['status'].get('execution_state')=='RUNNING' for e in node.seen[before:]),node.seen[before:]
 assert node.status['pause_generation']==epoch and epoch==report['pause_status']['pause_generation']
 assert not node.overlap and node.max_owners<=1,node.overlap
 assert len(node.get_publishers_info_by_topic('/mode48/test/cmd'))==1
 report.update(passed=True,status=node.status,max_active_actions=node.max_owners,second_backlog_loop=False)
finally:
 if paused and pid:os.kill(pid,signal.SIGCONT)
 if node:
  try:node.service('abort');node.wait(lambda:node.status.get('phase')=='ABORTED',8,'cleanup abort')
  except Exception:pass
 for p in reversed(procs):
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
 for p in procs:
  try:p.wait(10)
  except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
 if node:node.destroy_node()
 if rclpy.ok():rclpy.shutdown()
 for f in logs:f.close()
 rows=[]
 for p in root.glob('perception-*.jsonl'):
  for line in p.read_text().splitlines():
   try:rows.append(json.loads(line))
   except ValueError:pass
 if 'release_mono_ns' in report:
  od=[r for r in rows if r['kind']=='odom' and r.get('accepted') and r['enter_mono_ns']>=report['release_mono_ns'] and r['stamp']>=report['release_wall_ns']-40000000]
  report['time_to_latest_ms']=(od[0]['enter_mono_ns']-report['release_mono_ns'])*1e-6 if od else None
  report['stale_rejects_after_release']=sum(r.get('fast_reject',False) and r.get('reject_reason')=='STALE' for r in rows if r['enter_mono_ns']>=report['release_mono_ns'])
  report['latest_state_target_met']=bool(od) and report['time_to_latest_ms']<200
  report['passed']=report['passed'] and bool(od) and (deep or report['latest_state_target_met'])
 (root/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
assert report['passed'],root
