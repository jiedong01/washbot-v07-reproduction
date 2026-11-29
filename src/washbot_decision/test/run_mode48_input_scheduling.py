"""Real rclpy wait sets: slow scan/backlog must not starve admitted odometry."""
import os,json,time,threading,math
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='219' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from washbot_decision.mode48_1_perception_node import Perception,_SyncExecutor


def run(label,delay,backlog=False):
    out=Path('/tmp/mode48_input_scheduling')/(label+'-'+str(time.time_ns()));out.mkdir(parents=True,exist_ok=True)
    os.environ['MODE48_SYNC_TRACE_DIR']=str(out)
    class SlowScan(Perception):
        def __init__(self):self.scan_times=[];self.concurrent_updates=[];self.shutdown_boundary_updates=[];self.publishing_until=float('inf');self.injected=False;super().__init__()
        def scan(self,msg):
            begin=time.monotonic_ns();before=self.history_snapshot()
            if delay:time.sleep(delay)
            after=self.history_snapshot()
            if before and delay:
                updates=sum(t>before[-1][0] for t,_ in after)
                # A callback completing after the publisher's bounded run ends
                # has no ongoing upstream stream. Keep it as boundary evidence,
                # but apply the concurrency requirement to full publishing windows.
                target=self.concurrent_updates if time.monotonic()<=self.publishing_until else self.shutdown_boundary_updates
                target.append(updates)
            result=super().scan(msg);self.scan_times.append((time.monotonic_ns()-begin)*1e-6);return result
        def odom(self,msg):
            if backlog and not self.injected:
                self.injected=True;time.sleep(.16)
            return super().odom(msg)
    rclpy.init();n=SlowScan();n.trigger_configure();n.trigger_activate()
    pub=Node('input_scheduling_fixture');op=pub.create_publisher(Odometry,'/odom',10);sp=pub.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    ex=_SyncExecutor();ex.add_node(n);thread=threading.Thread(target=ex.spin);thread.start()
    start=time.monotonic();cpu=time.process_time();i=0
    n.publishing_until=start+10
    try:
        while time.monotonic()-start<10:
            stamp=pub.get_clock().now().to_msg();o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link';o.pose.pose.orientation.w=1.;op.publish(o)
            if i%5==0:
                s=LaserScan();s.header.stamp=stamp;s.header.frame_id='rplidar_link';s.angle_min=-math.pi/2;s.angle_increment=math.pi/360;s.angle_max=math.pi/2;s.range_min=.05;s.range_max=16.;s.ranges=[.5]*361;sp.publish(s)
            i+=1;time.sleep(max(0,start+i*.02-time.monotonic()))
        report=dict(sent=i,cpu_s=time.process_time()-cpu,scan_callback_ms=n.scan_times,concurrent_updates=n.concurrent_updates,shutdown_boundary_updates=n.shutdown_boundary_updates)
    finally:
        ex.shutdown();thread.join();n.destroy_node();pub.destroy_node();rclpy.shutdown()
    rows=[]
    for p in out.glob('perception-*.jsonl'):rows += [json.loads(line) for line in p.read_text().splitlines()]
    od=[r for r in rows if r['kind']=='odom'];accepted=[r['stamp'] for r in od if r['accepted']]
    gaps=[(b-a)*1e-6 for a,b in zip(accepted,accepted[1:])]
    report.update(accepted=len(accepted),received=len(od),max_gap_ms=max(gaps),passed=False)
    try:
        assert len(accepted)>=i*.95,report
        assert max(gaps)<200,report
        assert all(a<b for a,b in zip(accepted,accepted[1:]))
        if delay:assert min(n.concurrent_updates)>=5,n.concurrent_updates
        report['passed']=True
    finally:(out/'report.json').write_text(json.dumps(report,indent=2))
    print(label,'PASS',len(accepted),'maxgap',max(gaps),flush=True)

if __name__=='__main__':
    for args in [('normal',0,False),('slow_scan',.3,False),('backlog',.3,True)]:run(*args)
