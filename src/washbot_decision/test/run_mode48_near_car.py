"""Measure native Spin collision policy at three lateral gaps, without hardware."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import rclpy
from nav2_msgs.action import Spin
from mode48_nav2_simulator import isolated
from run_mode48_nav2_integration import Test


def main():
    isolated()
    lateral=float(sys.argv[1])
    assert lateral in (.15,.20,.25)
    directory=Path('/tmp/washbot_mode48_nav2_stage/test-results')
    name='near-car-'+str(lateral)
    report={'lateral_m':lateral,'complete':False,
            'footprint_m':[[-.2,-.2],[-.2,.2],[.2,.2],[.2,-.2]],
            'inflation_radius_m':.55,'collision_checks_enabled':True}
    processes=[];handles=[]
    def spawn(args,label):
        handle=open(directory/(name+'-'+label+'.log'),'w');handles.append(handle)
        processes.append(subprocess.Popen(args,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True))
    try:
        spawn([sys.executable,str(Path(__file__).with_name('mode48_nav2_simulator.py')),
               '--cmd-topic','/mode48/nav2/behavior_cmd','--lateral',str(lateral)],'simulator')
        spawn(['ros2','launch','washbot_bringup','washbot_navigation.launch.py',
               'protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_nav2:=true','autostart:=true',
               'mode48_1_nav2:=true','mode48_output_topic:=/mode48/test/cmd','max_nav_linear_speed:=0.025',
               'max_nav_angular_speed:=0.12','start_robot_state_publisher:=false','start_ekf:=false','rviz:=false'],'navigation')
        rclpy.init();node=Test()
        node.wait(lambda:node.status.get('ready'),75,'readiness')
        report['actual_costmap_parameters']=node.parameters('/local_costmap/local_costmap',
            ['resolution','footprint','footprint_padding','inflation_layer.inflation_radius'])
        # Allow the local costmap to integrate several actual simulated scans.
        until=time.monotonic()+2
        node.wait(lambda:time.monotonic()>=until,3,'costmap observations')
        goal=Spin.Goal();goal.target_yaw=math.pi/2;goal.time_allowance.sec=25
        report['spin_result_status']=node.action(Spin,'/spin',goal)
        report['outcome']='SUCCESS' if report['spin_result_status']==4 else 'REJECTED_OR_ABORTED'
        assert report['spin_result_status'] in (4,6)
        node.wait(lambda:len(node.behavior_commands)>0 and node.behavior_commands[-1][1:]==(0.,0.),2,'terminal zero')
        report['zero_after_terminal']=True
        report['action_events']=node.action_events
        report['complete']=True
        node.destroy_node();rclpy.shutdown()
    except Exception as error:
        report['error']=repr(error)
        raise
    finally:
        for process in reversed(processes):
            if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        for process in reversed(processes):
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
        for handle in handles:handle.close()
        (directory/(name+'.json')).write_text(json.dumps(report,indent=2))


if __name__=='__main__':main()
