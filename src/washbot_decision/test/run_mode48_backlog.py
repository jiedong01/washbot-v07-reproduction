"""Real DDS KEEP_LAST A/B with publishers continuing through blocked callbacks."""
import os,time,threading,json,math
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='219' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
import washbot_decision.mode48_1_perception_node as m


def run(label,odom_depth,scan_depth,delay):
    out=Path('/tmp/mode48_backlog')/(label+'-'+str(time.time_ns()));out.mkdir(parents=True)
    os.environ['MODE48_SYNC_TRACE_DIR']=str(out);m.ODOM_TRANSPORT_DEPTH=odom_depth;m.SCAN_TRANSPORT_DEPTH=scan_depth
    release=threading.Event();odom_enter=threading.Event();scan_enter=threading.Event();stop=threading.Event()
    class Blocked(m.Perception):
        def __init__(self):self.enabled_block=False;self.odom_rows=[];self.scan_rows=[];self.geometry=[];super().__init__()
        def odom(self,msg):
            blocked=self.enabled_block and not odom_enter.is_set()
            if blocked:odom_enter.set();assert release.wait(3)
            begin=time.monotonic();stamp=m.stamp_ns(msg);age=(time.time_ns()-stamp)*1e-6
            result=super().odom(msg)
            self.odom_rows.append(dict(at=begin,stamp=stamp,age_ms=age,blocked=blocked,accepted=self.last_odom==stamp));return result
        def scan(self,msg):
            blocked=self.enabled_block and not scan_enter.is_set()
            if blocked:scan_enter.set();assert release.wait(3)
            begin=time.monotonic();stamp=m.stamp_ns(msg);age=(time.time_ns()-stamp)*1e-6
            result=super().scan(msg)
            self.scan_rows.append(dict(at=begin,stamp=stamp,age_ms=age,blocked=blocked));return result
    rclpy.init();n=Blocked();n.trigger_configure();n.trigger_activate();p=Node('latest_backlog_fixture')
    op=p.create_publisher(Odometry,'/odom',50);sp=p.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    status=p.create_publisher(String,'/workbay_mapping/geometry_status',1)
    ex=m._SyncExecutor();ex.add_node(n);worker=threading.Thread(target=ex.spin);worker.start()
    original=m.scan_points
    def points(*a):
        d=n._sync_trace.current;n.geometry.append(dict(at=time.monotonic(),stamp=d['stamp']));return original(*a)
    m.scan_points=points;sent=[]
    def publish():
        i=0;start=time.monotonic()
        while not stop.is_set():
            stamp=p.get_clock().now().to_msg();o=Odometry();o.header.stamp=stamp;o.header.frame_id='odom';o.child_frame_id='base_link';o.pose.pose.orientation.w=1.;op.publish(o)
            if i%5==0:
                s=LaserScan();s.header.stamp=stamp;s.header.frame_id='rplidar_link';s.angle_min=-1.57;s.angle_increment=.0087;s.range_min=.05;s.range_max=16.;s.ranges=[.5]*361;sp.publish(s)
            sent.append(time.monotonic());i+=1;time.sleep(max(0,start+i*.02-time.monotonic()))
    tx=threading.Thread(target=publish);tx.start()
    try:
        time.sleep(.6);status.publish(String(data=json.dumps(dict(execution_state='PAUSED_DATA',pause_generation=1))))
        time.sleep(.05);n.enabled_block=True
        assert odom_enter.wait(2) and scan_enter.wait(2)
        pause_begin=time.monotonic();time.sleep(delay);release_wall=time.time_ns();released=time.monotonic();release.set()
        time.sleep(1.2)
        od=[r for r in n.odom_rows if r['at']>=released];sc=[r for r in n.scan_rows if r['at']>=released]
        newest=[r for r in od if r['accepted'] and r['stamp']>=release_wall-40000000]
        geometry=[r for r in n.geometry if r['at']>=released]
        latest_scans=[r for r in geometry if r['stamp']>=release_wall-100000000]
        queue_ages=[r['age_ms'] for r in od if not r['blocked']]
        report=dict(label=label,odom_depth=odom_depth,scan_depth=scan_depth,callback_block_s=delay,
            published_odom_during_pause=sum(pause_begin<=t<=released for t in sent),
            time_to_latest_ms=(newest[0]['at']-released)*1000 if newest else None,
            time_to_latest_scan_ms=(latest_scans[0]['at']-released)*1000 if latest_scans else None,
            max_callback_age_ms=max(r['age_ms'] for r in od),max_queued_callback_age_ms=max(queue_ages),
            stale_reject_count=sum(not r['accepted'] and r['age_ms']>200 for r in od),
            old_scan_full_geometry=any(next((x['age_ms'] for x in sc if x['stamp']==r['stamp']),0)>300 for r in geometry),
            geometry_count_during_recovery=len(geometry),odom_callbacks=od,scan_callbacks=sc,geometry=geometry)
        report['latest_state_target_met']=bool(newest and latest_scans and report['time_to_latest_ms']<150 and report['time_to_latest_scan_ms']<250 and not report['old_scan_full_geometry'])
        # Deep queues are the measured control, not the proposed transport policy.
        # Always measure the shallow arm even when the deep control misses deadlines.
        report['passed']=bool(newest and latest_scans and not report['old_scan_full_geometry'])
        if odom_depth==5:report['passed']=report['latest_state_target_met'] and report['stale_reject_count']<=1 and report['max_queued_callback_age_ms']<200
        (out/'report.json').write_text(json.dumps(report,indent=2));print({k:v for k,v in report.items() if k not in ('odom_callbacks','scan_callbacks','geometry')},flush=True)
        assert report['passed'],out
    finally:
        release.set();stop.set();tx.join();ex.shutdown();worker.join();n.destroy_node();p.destroy_node();rclpy.shutdown();m.scan_points=original

if __name__=='__main__':
    for a in [('deep_500ms',20,20,.5),('latest_500ms',5,1,.5),('latest_300ms',5,1,.3)]:run(*a)
