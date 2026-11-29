#!/usr/bin/env python3
"""One bounded ROS bench pulse through the existing P5 driver. Default: observe only."""
import argparse,json,time,math,signal,os
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from geometry_msgs.msg import Twist
from washbot_msgs.msg import BaseState,UltrasonicState,BaseLinkState,SystemState,DeviceInfo
p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--bench',action='store_true')
p.add_argument('--ending',choices=['normal','input-loss','host-loss'],default='normal')
p.add_argument('--driver-pid',type=int)
p.add_argument('--axis',choices=['forward','reverse','left','right'],default='forward')
p.add_argument('--seconds',type=float,default=.7)
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
if not math.isfinite(a.seconds) or not 0<a.seconds<=1: p.error('duration must be (0,1] seconds')
rclpy.init(); n=rclpy.create_node('washbot_bounded_bench_input')
a.output.parent.mkdir(parents=True,exist_ok=True)
f=a.output.open('w'); latest={}; times={}; records=[]
def log(kind,data):
 f.write(json.dumps({'monotonic_ns':time.monotonic_ns(),'wall_ns':time.time_ns(),'topic':kind,'data':data})+'\n'); f.flush()
def receive(t,m):
 latest[t]=m;times[t]=time.monotonic();log(t,message_to_ordereddict(m))
subs=[n.create_subscription(ty,t,lambda m,t=t:receive(t,m),qos_profile_sensor_data) for t,ty in [('/base/state',BaseState),('/base/ultrasonic_state',UltrasonicState),('/base/link_state',BaseLinkState),('/base/system_state',SystemState),('/base/device_info',DeviceInfo)]]
pub=n.create_publisher(Twist,'/cmd_vel_final',1) if a.bench else None
stop=False
def stopped(signum,frame):
 global stop
 stop=True
signal.signal(signal.SIGINT,stopped);signal.signal(signal.SIGTERM,stopped)
def spin_for(sec):
 end=time.monotonic()+sec
 while time.monotonic()<end and not stop: rclpy.spin_once(n,timeout_sec=.02)
def send(v=0.,w=0.):
 m=Twist();m.linear.x=v;m.angular.z=w;pub.publish(m);log('input',{'vx':v,'wz':w})
def zero(sec=1.):
 end=time.monotonic()+sec
 while time.monotonic()<end:
  send();spin_for(.02)
def check(identity=None,moving=False):
 for t in ['/base/state','/base/ultrasonic_state','/base/link_state','/base/system_state']:
  if time.monotonic()-times.get(t,0)>.2: raise RuntimeError('stale '+t)
 l=latest['/base/link_state'];b=latest['/base/state'];u=latest['/base/ultrasonic_state'];s=latest['/base/system_state']
 if not l.communication_ready or l.communication_rearm_required or l.motion_inhibited: raise RuntimeError('runtime inhibited '+l.reason)
 if (l.odom_availability,l.ultrasonic_availability,l.imu_availability)!=(1,1,1): raise RuntimeError('sensor unavailable')
 if s.mode!=2 or s.state!=2 or s.fault_code or s.session_id_echo!=l.session_id or b.session_id_echo!=l.session_id: raise RuntimeError('mode/session/fault gate')
 if b.safety_state not in (0,1) or u.safety_state not in (0,1) or u.valid_mask!=15 or u.fault_mask: raise RuntimeError('safety/ultrasonic gate')
 d=latest.get('/base/device_info')
 if d is None or time.monotonic()-times['/base/device_info']>2 or d.build_id!=0x202609A4 or (d.capability_bits & 9)!=9: raise RuntimeError('firmware/capability identity')
 ident=(l.boot_id,l.session_id,l.command_generation)
 if identity and ident!=identity: raise RuntimeError('runtime generation changed; fresh deliberate command required')
 if a.bench and n.count_publishers('/cmd_vel_final')!=1: raise RuntimeError('another velocity publisher detected')
 if moving and not l.motion_allowed: raise RuntimeError('motion admission closed')
 return ident
status='OBSERVED_ONLY'; error=None;paused=False
if a.ending=='host-loss':
 expected='/home/sunrise/ros2_ws/build/washbot_base_driver/base_driver_node'
 if not a.bench or not a.driver_pid or os.path.realpath('/proc/%d/exe'%a.driver_pid)!=expected:
  raise SystemExit('host-loss requires the verified current driver PID and --bench')
try:
 spin_for(3)
 if a.bench:
  check();zero(1);identity=check(moving=True)
  b=latest['/base/state']
  if max(abs(b.left_velocity_mm_s),abs(b.right_velocity_mm_s))>5: raise RuntimeError('not stopped before pulse')
  u=latest['/base/ultrasonic_state']
  v,w={'forward':(.03,0.),'reverse':(-.03,0.),'left':(0.,.08),'right':(0.,-.08)}[a.axis]
  lim=u.forward_limit_mm_s if v>0 else u.reverse_limit_mm_s if v<0 else u.rotation_limit_mrad_s
  if lim<1000*max(abs(v),abs(w)): raise RuntimeError('direction limit does not permit requested pulse')
  log('pulse_begin',{'axis':a.axis,'seconds':a.seconds,'identity':identity})
  begin=time.monotonic()
  while not stop and time.monotonic()-begin<a.seconds:
   check(identity,moving=True);send(v,w);spin_for(.02)
  if a.ending=='normal':
   zero(1);spin_for(2)
  elif a.ending=='input-loss':
   log('input_loss_begin',{});spin_for(2)
  else:
   os.kill(a.driver_pid,signal.SIGSTOP);paused=True;log('host_loss_begin',{'pid':a.driver_pid})
   spin_for(.8)
   os.kill(a.driver_pid,signal.SIGCONT);paused=False;log('host_resumed_no_new_motion',{})
   spin_for(2)
  status='PULSE_RECORDED_REQUIRES_FEEDBACK_REVIEW'
 else:
  spin_for(57);check();status='READINESS_CONFIRMED_NO_MOTION_TESTED'
except Exception as e:
 status='ABORTED';error=str(e)
finally:
 if paused: os.kill(a.driver_pid,signal.SIGCONT)
 if pub is not None: zero(1)
 log('result',{'status':status,'error':error});print(json.dumps({'status':status,'error':error}),flush=True)
 n.destroy_node();rclpy.shutdown();f.close()
if error: raise SystemExit(2)
