"""Actual Nav2 Follow plugin: one EDGE scan / two distinct ADJUST scans."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from lifecycle_msgs.srv import ChangeState
from washbot_mode48_interfaces.msg import VehicleObservation
from washbot_mode48_interfaces.action import FollowVehicleSide
from run_mode48_nav2_integration import Test
from mode48_nav2_simulator import isolated


def main():
    isolated();out=Path('/tmp/mode48_atomic_equivalent');out.mkdir(exist_ok=True)
    processes=[];logs=[];node=None;report={'passed':False,'cases':[]}
    def spawn(args,name):
        h=open(out/('native-'+name+'.log'),'w');logs.append(h)
        processes.append(subprocess.Popen(args,stdout=h,stderr=subprocess.STDOUT,start_new_session=True))
    try:
        spawn([sys.executable,str(Path(__file__).with_name('mode48_nav2_simulator.py')),
               '--lateral','.200','--cmd-topic','/mode48/nav2/cmd_vel'],'simulator')
        spawn(['ros2','launch','washbot_bringup','washbot_navigation.launch.py',
               'protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_nav2:=true','autostart:=true',
               'mode48_1_nav2:=true','mode48_output_topic:=/mode48/test/cmd',
               'max_nav_linear_speed:=0.025','max_nav_angular_speed:=0.12',
               'start_robot_state_publisher:=false','start_ekf:=false','rviz:=false'],'navigation')
        rclpy.init();node=Test();node.wait(lambda:node.status.get('ready'),75,'ready')
        # Keep actual Nav2 costmaps/TF/collision checker. Replace only the input
        # observation stream after explicitly deactivating the perception node.
        client=node.create_client(ChangeState,'/mode48_1_perception/change_state')
        node.wait(client.service_is_ready,5,'perception lifecycle')
        req=ChangeState.Request();req.transition.id=4
        future=client.call_async(req);node.wait(future.done,5,'perception inactive');assert future.result().success
        pub=node.create_publisher(VehicleObservation,'/workbay_mapping/observation',qos_profile_sensor_data)
        state={'kind':'idle','count':0,'trigger':None,'stamp':None}
        def publish():
            o=VehicleObservation();o.header.stamp=node.get_clock().now().to_msg();o.header.frame_id='odom'
            o.generation=0;o.synchronized=o.scan_valid=o.lateral_valid=o.heading_valid=True
            o.lateral=.200;o.scan_pose.x=1.;o.scan_pose.y=-.3515;o.segment_span=.5
            state['count']+=1
            if state['kind']=='corner' and state['count']==8:
                o.edge_confirmed=o.endpoint_valid=True;o.endpoint.x=1.8;o.endpoint.y=0.
                state['trigger']=o
            elif state['kind']=='adjust' and state['count']>=8:
                o.lateral=.14
                if state['count']==8:state['stamp']=o.header.stamp
                if state['count']<=10:o.header.stamp=state['stamp']
                if state['count']==11:state['trigger']=o
            else:
                o.endpoint.x=99.;o.endpoint_valid=False
            pub.publish(o)
        timer=node.create_timer(.05,publish)
        action=ActionClient(node,FollowVehicleSide,'/follow_vehicle_side')
        node.wait(action.server_is_ready,10,'native follow server')
        for kind in ('corner','adjust'):
            state.update(kind='idle',count=0,trigger=None)
            node.wait(lambda:state['count']>=4,2,'fresh observation')
            goal=FollowVehicleSide.Goal();goal.speed=.025;goal.generation=0
            sent=action.send_goal_async(goal);node.wait(sent.done,5,'accepted');handle=sent.result();assert handle.accepted
            state.update(kind=kind,count=0);started=time.monotonic()
            future=handle.get_result_async();node.wait(future.done,6,'native event result');wrapped=future.result()
            assert wrapped.status==4,wrapped
            expected=FollowVehicleSide.Result.CORNER if kind=='corner' else FollowVehicleSide.Result.ADJUST
            assert wrapped.result.exit_reason==expected
            trigger=state['trigger'];assert trigger is not None,'duplicate stamp triggered early'
            if kind=='corner':
                s=wrapped.result.corner_snapshot
                assert s.endpoint.x==1.8 and s.endpoint.y==0. and s.scan_stamp==trigger.header.stamp
                assert s.observation_generation==0 and s.lateral==.200
            else:
                s=wrapped.result.adjust_trigger
                assert s.header.stamp==trigger.header.stamp and s.lateral==.14
            state['kind']='idle'
            node.wait(lambda:any(t>started and v==0 and w==0 for t,v,w in node.behavior_commands),2,'native zero')
            report['cases'].append({'case':kind,'status':wrapped.status,'exit_reason':wrapped.result.exit_reason,'client_cancel_count':0,'trigger_stamp':trigger.header.stamp.sec*10**9+trigger.header.stamp.nanosec})
        node.destroy_timer(timer);report['passed']=True
    except Exception as e:report['error']=repr(e);raise
    finally:
        for p in reversed(processes):
            if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
        for p in processes:
            try:p.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
        for h in logs:h.close()
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        (out/'native-follow-events.json').write_text(json.dumps(report,indent=2));print(json.dumps(report),flush=True)


if __name__=='__main__':main()
