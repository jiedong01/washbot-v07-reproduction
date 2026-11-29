"""Actual SafetyGate binary regression, isolated domain only; no hardware."""
import json, os, signal, subprocess, sys, time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from washbot_msgs.msg import BaseLinkState
from washbot_mode48_interfaces.msg import VehicleObservation

assert os.environ.get('ROS_DOMAIN_ID') == '219'
assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
root = Path('/tmp/mode48_zero_loop'); root.mkdir(exist_ok=True)
old = Path((root/'rollback-path').read_text())/'mode48_safety_gate.before'
new = Path('/home/sunrise/ros2_ws/install/washbot_decision/lib/washbot_decision/mode48_safety_gate')

def run(binary, label):
    rclpy.init(); n = rclpy.create_node('gate_feedback_test')
    pubs = {name:n.create_publisher(typ, topic, 1) for name,typ,topic in [
        ('link',BaseLinkState,'/base/link_state'), ('odom',Odometry,'/odom'),
        ('obs',VehicleObservation,'/workbay_mapping/observation'),
        ('permit',Bool,'/mode48/safety/permit'), ('allow',Bool,'/washbot/follow/allow_motion'),
        ('cmd',Twist,'/mode48/nav2/cmd_vel')]}
    state = dict(echo=False, permit=False, collision=False, cmd=False, sensors=False, link_count=0, reason='')
    outputs=[]; reasons=[]
    def link():
        m=BaseLinkState();m.header.stamp=n.get_clock().now().to_msg()
        m.transport_connected=m.base_state_fresh=m.ultrasonic_state_fresh=True
        m.session_ready=m.communication_ready=m.motion_allowed=True
        m.odom_availability=m.imu_availability=m.ultrasonic_availability=1
        m.session_id=m.boot_id=m.command_generation=1;m.status_flags=1
        pubs['link'].publish(m);state['link_count']+=1
    def receive(m):
        outputs.append((time.monotonic_ns(),time.time_ns(),m.linear.x,m.angular.z))
        if state['echo']:link()
    def status(m):
        state['reason']=m.data;reasons.append((time.time_ns(),m.data))
    n.create_subscription(Twist,'/cmd_vel_real_test',receive,qos_profile_sensor_data)
    n.create_subscription(String,'/mode48/safety/status',status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    def sensors():
        if not state['sensors']:return
        stamp=n.get_clock().now().to_msg();link()
        o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.pose.pose.orientation.w=1.;pubs['odom'].publish(o)
        o=VehicleObservation();o.header.stamp=stamp;o.scan_valid=o.synchronized=True;o.collision=state['collision'];pubs['obs'].publish(o)
        pubs['allow'].publish(Bool(data=True));pubs['permit'].publish(Bool(data=state['permit']))
        if state['cmd']:
            cmd=Twist();cmd.linear.x=.01;pubs['cmd'].publish(cmd)
    n.create_timer(.02,sensors)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.001)
    def cpu():
        fields=Path('/proc/'+str(p.pid)+'/stat').read_text().split()
        return (int(fields[13])+int(fields[14]))/os.sysconf('SC_CLK_TCK')
    traces=set(Path('/tmp').glob('mode48_gate_trace_*.jsonl'))
    log=(root/(label+'-gate.log')).open('w');p=subprocess.Popen([str(binary)],stdout=log,stderr=log)
    report={'label':label,'phases':[]}
    try:
        spin(2)
        for echo, seconds in [(False,3),(True,5),(False,3)]:
            state['echo']=echo;start=time.monotonic();c=cpu();count=len(outputs);links=state['link_count'];spin(seconds);dt=time.monotonic()-start
            rows=outputs[count:];assert rows and all(x[2:]==(0.,0.) for x in rows)
            report['phases'].append(dict(echo=echo,seconds=dt,zero_hz=len(rows)/dt,link_hz=(state['link_count']-links)/dt,cpu_percent=100*(cpu()-c)/dt,max_zero_gap_ms=max((b[0]-a[0])*1e-6 for a,b in zip(rows,rows[1:]))))
        report['amplification']=report['phases'][1]['zero_hz']/report['phases'][0]['zero_hz']
        if label=='after':
            assert all(45<r['zero_hz']<55 for r in report['phases']),report
            assert report['amplification']<1.15,report
            state.update(echo=True,permit=True,cmd=True,sensors=True);spin(.3)
            assert state['reason']=='PASS' and outputs[-1][2]==.01
            faults=[]
            for i in range(10):
                spin(.003+i*.001)
                state['permit']=False;count=len(outputs);event=time.time_ns();mono=time.monotonic_ns()
                pubs['permit'].publish(Bool(data=False));spin(.04)
                first=next(x for x in outputs[count:] if x[2:]==(0.,0.))
                faults.append(dict(event_ns=event,first_zero_ns=first[1],latency_ms=(first[0]-mono)*1e-6))
                state['permit']=True;spin(.1);assert state['reason']=='PASS'
            report['first_faults']=faults
            assert sorted(x['latency_ms'] for x in faults)[5]<10, faults
            state.update(permit=False);spin(.1)
            state.update(collision=True,permit=True);spin(.15);assert state['reason']=='collision',state
            count=len(outputs);spin(1);report['reason_change_zero_hz']=len(outputs)-count
            assert 45<=report['reason_change_zero_hz']<=55
            state['collision']=False;spin(.2);assert state['reason']=='PASS' and outputs[-1][2]==.01
            report['recovery_pass']=True;report['reason_changes']=reasons
        report['passed']=True
    finally:
        p.send_signal(signal.SIGINT);p.wait(timeout=10);log.close()
        n.destroy_node();rclpy.shutdown()
        found=set(Path('/tmp').glob('mode48_gate_trace_*.jsonl'))-traces
        if len(found)==1:
            trace=found.pop();(root/(label+'-trace.jsonl')).write_bytes(trace.read_bytes())
            if label=='after' and 'first_faults' in report:
                events=[json.loads(s) for s in trace.read_text().splitlines()]
                for fault in report['first_faults']:
                    match=[e for e in events if e.get('event')=='unsafe' and e.get('reason')=='permit_unavailable' and fault['event_ns']<=e['timestamp_ns']<=fault['event_ns']+40_000_000]
                    assert match and match[0]['immediate_zero'],(fault,match)
                report['immediate_callback_emission_verified']=True
        (root/(label+'-feedback.json')).write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
    return report

if __name__=='__main__':
    reports=[run(old,'before'),run(new,'after')]
    (root/'feedback-results.json').write_text(json.dumps(reports,indent=2))
