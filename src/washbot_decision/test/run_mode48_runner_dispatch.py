"""Isolated runner dispatch regression; never runs on a hardware ROS domain.

Run after sourcing the workspace with ROS_DOMAIN_ID=219 ROS_LOCALHOST_ONLY=1.
Optional MODE48_RUNNER_BEFORE_BINARY supplies the preserved pre-fix runner for
causal A/B. Otherwise only the installed fixed runner is checked. The test stops
only its isolated runner for 280ms while sensor messages keep arriving, asserts
Gate ZERO during the stall, and checks that resume does not create odom_delayed.
"""
from pathlib import Path
import os,sys,time,signal,subprocess,json,struct,shutil
assert os.environ.get('ROS_DOMAIN_ID')=='219' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
ws=Path(__file__).resolve().parents[3];root=Path(os.environ.get('MODE48_DISPATCH_RESULTS','/tmp/mode48_runner_dispatch'));root.mkdir(parents=True,exist_ok=True);before_binary=os.environ.get('MODE48_RUNNER_BEFORE_BINARY');testdir=ws/'src/washbot_decision/test';sys.path.insert(0,str(testdir))
from run_mode48_nav2_integration import Test
import rclpy
results=[]
for label in (['before','after'] if before_binary else ['after']):
 out=root/(label+'-'+str(time.time_ns()));out.mkdir();env=os.environ.copy();env['MODE48_TIMING_DIR']=str(out)
 source=(ws/'src/washbot_bringup/launch/washbot_navigation.launch.py').read_text()
 if label=='before':source=source.replace("executable='mode48_1_bt_runner'","executable='"+before_binary+"'")
 launch=out/'navigation.launch.py';launch.write_text(source)
 processes=[];logs=[];node=None;pid=None;paused=False;report={'label':label}
 def spawn(args,name):
  f=(out/(name+'.log')).open('w');logs.append(f);p=subprocess.Popen(args,env=env,stdout=f,stderr=f,start_new_session=True);processes.append(p)
 try:
  spawn(['python3',str(testdir/'mode48_nav2_simulator.py'),'--cmd-topic','/mode48/test/cmd','--lateral','.172'],'simulator')
  spawn(['ros2','launch',str(launch),'protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_nav2:=true','autostart:=true','mode48_1_nav2:=true','mode48_output_topic:=/mode48/test/cmd','max_nav_linear_speed:=0.025','max_nav_angular_speed:=0.12','start_robot_state_publisher:=false','start_ekf:=false','rviz:=false'],'navigation')
  rclpy.init();node=Test('/mode48/test/cmd');node.wait(lambda:node.status.get('ready'),75,'readiness')
  node.service('start');node.wait(lambda:node.status.get('action')=='follow_vehicle_side' and node.status.get('action_status')=='RUNNING',30,'FOLLOW')
  until=time.monotonic()+.5;node.wait(lambda:time.monotonic()>=until,2,'stable FOLLOW')
  candidates=[]
  for d in Path('/proc').iterdir():
   if not d.name.isdigit():continue
   try:
    cmd=(d/'cmdline').read_bytes().split(b'\0')[0];environ=(d/'environ').read_bytes().split(b'\0')
    if b'ROS_DOMAIN_ID=219' in environ and (cmd.endswith(b'/mode48_1_bt_runner') or (before_binary and cmd==os.fsencode(before_binary))):candidates.append(int(d.name))
   except OSError:pass
  assert len(candidates)==1,candidates;pid=candidates[0];before=len(node.seen)
  report['pause_start_mono_ns']=time.monotonic_ns();os.kill(pid,signal.SIGSTOP);paused=True
  until=time.monotonic()+.28;node.wait(lambda:time.monotonic()>=until,1,'isolated dispatch stall')
  report['zero_during_stall']=any(t>=report['pause_start_mono_ns']*1e-9+.16 and v==0 and w==0 for t,v,w in node.commands)
  os.kill(pid,signal.SIGCONT);paused=False;report['resume_mono_ns']=time.monotonic_ns()
  until=time.monotonic()+2;node.wait(lambda:time.monotonic()>=until,4,'post-resume observe')
  report['events']=node.seen[before:];report['delayed']=any(e['status'].get('recovery_reason')=='odom_delayed' for e in report['events'])
  report['state']=node.status;report['odom_observed_during_pause']=sum(report['pause_start_mono_ns']<=t*1e9<=report['resume_mono_ns'] for t,age in node.samples['odom'])
  assert report['zero_during_stall'] and report['odom_observed_during_pause']>=5,report
  assert report['delayed']==(label=='before'),report
  report['passed']=True
 finally:
  if paused:os.kill(pid,signal.SIGCONT)
  if node:
   try:node.service('abort');node.wait(lambda:node.status.get('phase')=='ABORTED',8,'abort')
   except Exception as e:report['cleanup_note']=repr(e)
  for p in reversed(processes):
   if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
  for p in processes:
   try:p.wait(timeout=10)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  for f in logs:f.close()
  if node:node.destroy_node();rclpy.shutdown()
  (out/'result.json').write_text(json.dumps(report,indent=2));results.append(report);(root/'dispatch-ab.json').write_text(json.dumps(results,indent=2));print(json.dumps(report),flush=True)
