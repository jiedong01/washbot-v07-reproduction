import time,json
import rclpy
from washbot_msgs.msg import BaseLinkState,SystemState
from std_msgs.msg import UInt64,UInt8
rclpy.init(); n=rclpy.create_node('washbot_joint_zero_prepare')
s={}
n.create_subscription(BaseLinkState,'/base/link_state',lambda m:s.update(link=m),20)
n.create_subscription(SystemState,'/base/system_state',lambda m:s.update(system=m),20)
ack=n.create_publisher(UInt64,'/base/communication_rearm_ack',10)
mode=n.create_publisher(UInt8,'/base/mode_command',10)
start=time.monotonic(); sent=0
while time.monotonic()-start<15:
 rclpy.spin_once(n,timeout_sec=.05)
 l=s.get('link')
 if l is None or not l.communication_ready: continue
 if time.monotonic()-sent<.5: continue
 sent=time.monotonic()
 if l.communication_rearm_required:
  ack.publish(UInt64(data=l.command_generation)); print('Explicit zero-speed rearm',l.command_generation,flush=True)
 else:
  mode.publish(UInt8(data=2)); print('Mode 2 request (no Twist)',flush=True)
  sy=s.get('system')
  if time.monotonic()-start>7 and sy and sy.mode==2 and sy.state==2 and not l.motion_inhibited: break
l=s.get('link');sy=s.get('system')
ok=bool(l and sy and l.communication_ready and not l.communication_rearm_required and not l.motion_inhibited and sy.mode==2 and sy.state==2 and sy.session_id_echo==l.session_id)
print(json.dumps({'zero_prepare_ready':ok,'reason':l.reason if l else 'no link feedback'}),flush=True)
n.destroy_node();rclpy.shutdown()
if not ok: raise SystemExit(2)
