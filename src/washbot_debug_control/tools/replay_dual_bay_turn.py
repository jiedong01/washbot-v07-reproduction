#!/usr/bin/env python3
"""Component replay at an explicit initial pose, not a whole-workflow success.

Uses the same driver, scene, description and motion-chain startup functions.
Only the isolated MCU initial condition is set; subsequent motion is wire-driven.
"""
import json,math,os,sys,time
import argparse
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan,Image,CameraInfo
from nav_msgs.msg import Odometry
from std_msgs.msg import String,UInt8
from std_srvs.srv import Trigger
from washbot_msgs.msg import HeadingState,BaseState,BaseLinkState,SystemState
from washbot_msgs.srv import SetBaseControlMode
from washbot_debug_control.dual_bay import prepare_configs,node_command,start_motion_chain,start_navigation,simulation_calibration
from washbot_debug_control.environment import robot_state_command
from washbot_debug_control.supervisor.process import Supervisor


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or int(os.environ.get('ROS_DOMAIN_ID','0'))==0:raise SystemExit('isolated domain required')
    parser=argparse.ArgumentParser();parser.add_argument('folder',type=Path);parser.add_argument('pose',nargs='*',type=float)
    parser.add_argument('--runtime-probe',action='store_true');parser.add_argument('--navigation-map',type=Path)
    parser.add_argument('--target',type=float,nargs=3,default=[1.6,-.55,-math.pi/2]);parser.add_argument('--angular-velocity',type=float,default=-.25)
    args=parser.parse_args();root=Path(__file__).resolve().parents[3];folder=args.folder.resolve();folder.mkdir(parents=True,exist_ok=True)
    initial=args.pose or [4.23,-3.43,8.019]
    if len(initial)!=3:raise SystemExit('expected x y yaw initial pose')
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=str(root/'src/washbot_debug_control/config/isolated_udp.xml')
    supervisor=Supervisor('isolated_turn_replay',folder);prepare_configs(root,folder,True)
    report=dict(source='COMPONENT_REPLAY_NOT_FULL_WORKFLOW',initial_pose_fixture=initial,physical=False);runtime=None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=Node('turn_replay_probe')
    status={};values={};commands={};scans=[];sensors={};diagnostics=[]
    for typ,topic,key in [(HeadingState,'/base/p6_heading_state','heading'),(BaseState,'/base/state','base'),(BaseLinkState,'/base/link_state','link'),(SystemState,'/base/system_state','system')]:
        node.create_subscription(typ,topic,lambda m,k=key:values.update({k:m}),5)
    for topic in ('/cmd_vel_task','/cmd_vel_selected','/cmd_vel_smoothed','/cmd_vel_collision_safe','/cmd_vel_dual_final'):
        commands[topic]=[];node.create_subscription(Twist,topic,lambda m,k=topic:commands[k].append([time.monotonic(),m.linear.x,m.angular.z]),10)
    node.create_subscription(LaserScan,'/scan',lambda m:scans.append(m),3)
    last_diagnostic=[0.]
    def diagnostic(m):
        status.update(json.loads(m.data));diagnostics.append(dict(t=time.monotonic(),**status))
        if time.monotonic()-last_diagnostic[0]>1.:
            last_diagnostic[0]=time.monotonic()
            link=values.get('link')
            (folder/'live-probe.json').write_text(json.dumps(dict(t=time.monotonic(),status=status,
                commands={k:v[-1:] for k,v in commands.items()},
                link={k:getattr(link,k) for k in ('motion_allowed','fresh_twist_required','motion_inhibited','motion_inhibit_reasons','imu_availability','odom_availability','reason')} if link else None)))
    node.create_subscription(String,'/base/p6_status',diagnostic,1)
    for typ,topic in [(Image,'/washbot/camera/color/image_raw'),(Image,'/washbot/camera/aligned_depth_to_color/image_raw'),
                      (CameraInfo,'/washbot/camera/color/camera_info'),(Odometry,'/wheel/odom')]:
        sensors[topic]=[]
        node.create_subscription(typ,topic,lambda m,k=topic:sensors[k].append((node.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))/1e9),3)
    pub=node.create_publisher(Twist,'/cmd_vel_task',10);mode=node.create_publisher(UInt8,'/base/mode_command',10)
    def spin(seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
    def wait(condition,seconds=15.):
        end=time.monotonic()+seconds
        while not condition():
            if time.monotonic()>end:raise TimeoutError('component readiness:'+str(list(values)))
            if any(r['returncode'] is not None for r in supervisor.status()):raise RuntimeError('owned component exited')
            spin(.02)
    def call(topic,typ=Trigger,request=None):
        client=node.create_client(typ,topic)
        if not client.wait_for_service(timeout_sec=5):raise TimeoutError(topic)
        future=client.call_async(request or typ.Request());wait(future.done,5.)
        result=future.result();node.destroy_client(client);return result
    def control(value):
        request=SetBaseControlMode.Request();request.mode=value
        result=call('/base/set_control_mode',SetBaseControlMode,request);assert result.accepted,result.message
    try:
        if args.runtime_probe or args.navigation_map:
            from washbot_debug_control.dual_bay_ros import Runtime
            config=simulation_calibration(yaml.safe_load((root/'src/washbot_debug_control/config/dual_bay.yaml').read_text()))
            runtime=Runtime(config,folder,supervisor,True)
        os.environ['DUAL_BAY_SIM_SCENARIO']='turn_replay'
        supervisor.start('sim_mcu',[sys.executable,str(root/'src/washbot_base_driver/tools/protocol6_sim.py'),'--port','36501','--peer-port','36502','--initial-pose',*map(str,initial),'--evidence',str(folder/'mcu.jsonl')],os.environ.copy())
        supervisor.start('base_driver',node_command('washbot_base_driver','base_driver_node')+['--ros-args','--params-file',str(folder/'driver.yaml')],os.environ.copy())
        description,_=robot_state_command(root,folder);supervisor.start('description',description,os.environ.copy())
        supervisor.start('scene',[sys.executable,'-m','washbot_debug_control.dual_bay_scene'],os.environ.copy())
        start_motion_chain(supervisor,folder/'motion-chain.yaml')
        wait(lambda:'heading' in values and values['heading'].identity_admitted and 'link' in values and values['link'].communication_ready)
        if runtime is not None:
            runtime.switch_camera('LEVEL');spin(3.)
            report['idle_input_probe']=dict(accepted=runtime.camera_accepted,rejected=runtime.camera_rejections,
                sensors={k:len(v) for k,v in sensors.items()},frames={str(k):list(v) for k,v in runtime.frames.items()})
        mode.publish(UInt8(data=3));wait(lambda:'system' in values and values['system'].mode==3 and values['system'].state==2 and values['link'].communication_ready)
        control(0);spin(.2);assert call('/base/p6_set_home_zero').success
        wait(lambda:values['heading'].host_zero_valid);assert call('/motion_gate/rearm').success
        if args.navigation_map:
            import cv2
            captured=args.navigation_map.resolve()
            runtime.home_odom=(0.,0.,0.);runtime.turn_speed=.6
            metadata=yaml.safe_load((captured/'navigation.yaml').read_text());grid=cv2.imread(str(captured/'navigation.pgm'),0)[::-1]
            y,x=np.indices(grid.shape);points=np.stack([metadata['origin'][0]+(x+.5)*metadata['resolution'],metadata['origin'][1]+(y+.5)*metadata['resolution']],axis=-1)
            runtime.coverage.update_boundary(json.loads((captured/'boundary.json').read_text())['polygon'],evidence='CAPTURED_NAVIGATION_MAP_COMPONENT_REPLAY',stamp=time.monotonic())
            runtime.coverage.observe(points[grid==254],points[grid==0]);runtime.nav_occupied={tuple(k) for k in np.floor(points[grid==0]/.05).astype(int)}
            runtime.coverage.semantic_obstacles=[[(.7,-2.9),(5.1,-2.9),(5.1,-1.1),(.7,-1.1)]]
            supervisor.start('rtabmap',['ros2','launch','washbot_mapping','rtabmap_mapping.launch.py','database_path:='+str(folder/'rtab.db'),
                'rgb_image_topic:=/dual_bay/rgb','depth_image_topic:=/dual_bay/depth','rgb_camera_info_topic:=/dual_bay/info','frame_id:=base_footprint','odom_topic:=/odom','scan_qos:=2'],os.environ.copy(),shutdown_timeout=15.)
            runtime.wait(lambda:runtime.last_map is not None,35.,'component_RTAB_map_missing',motion=False)
            runtime.wait_motion_chain();start_navigation(supervisor,folder,.2,.6)
            runtime.activate_navigation()
            assert runtime.nav.wait_servers(30.)
            from lifecycle_msgs.srv import GetState
            runtime.wait(lambda:all(runtime.call('/'+name+'/get_state',GetState).current_state.id==3
                for name in ('controller_server','planner_server','bt_navigator')),20.,'Nav2_component_not_ACTIVE',motion=False)
            import threading
            outcome=[]
            def navigate():
                try:runtime.goto(tuple(args.target),'component_navigation',timeout=45.);outcome.append(None)
                except Exception as error:outcome.append(error)
            navigation_thread=threading.Thread(target=navigate,daemon=True);navigation_thread.start()
            wait(lambda:bool(outcome),180.);navigation_thread.join(timeout=2.)
            if outcome[0] is not None:raise outcome[0]
            report['actual_pose']=runtime.local_pose();report['target']=args.target
        spin(.3);control(1);start=time.monotonic()
        before=values['heading'].actual_heading_mrad
        while time.monotonic()-start<(1. if args.navigation_map else 5.):
            msg=Twist();msg.angular.z=args.angular_velocity;pub.publish(msg);spin(.025)
        after=values['heading'].actual_heading_mrad;report['actual_turn_rad']=(after-before)/1000.
        report['commands']={k:dict(samples=len(v),moving=sum(abs(r[1])+abs(r[2])>1e-5 for r in v),last=v[-12:]) for k,v in commands.items()}
        report['sensors']={k:dict(samples=len(v),age_min_s=min(v,default=None),age_max_s=max(v,default=None)) for k,v in sensors.items()}
        if runtime is not None:
            report['runtime_probe']=dict(accepted=runtime.camera_accepted,rejected=runtime.camera_rejections,
                frames={str(k):list(v) for k,v in runtime.frames.items()},worker_alive=runtime.thread.is_alive(),
                feedback_alive=runtime.feedback_thread.is_alive(),worker_nodes=[n.get_name() for n in runtime.worker_executor.get_nodes()])
        if scans:
            m=scans[-1];a=m.angle_min+np.arange(len(m.ranges))*m.angle_increment+math.pi/2
            x=np.asarray(m.ranges)*np.cos(a);y=np.asarray(m.ranges)*np.sin(a)+.1515
            report['scan']=dict(samples=len(scans),age_s=(node.get_clock().now().nanoseconds-(m.header.stamp.sec*10**9+m.header.stamp.nanosec))/1e9,
                min_chassis_range_m=float(np.min(np.hypot(x,y))),points_in_chassis_stop=int(np.sum((abs(x)<.3)&(abs(y)<.3))))
        report['diagnostic_status']=status
        report['result']='PASS' if abs(report['actual_turn_rad'])>abs(args.angular_velocity)*(.6 if args.navigation_map else 3.) else 'FAIL_STOPPED_IN_CHAIN'
    except Exception as error:
        report.update(result='FAIL',error=repr(error),diagnostic_status=dict(status),
            commands={k:dict(samples=len(v),moving=sum(abs(r[1])+abs(r[2])>1e-5 for r in v),last=v[-12:]) for k,v in commands.items()})
    finally:
        report['sensors']={k:dict(samples=len(v),age_min_s=min(v,default=None),age_max_s=max(v,default=None)) for k,v in sensors.items()}
        if runtime is not None:
            report['runtime_probe']=dict(accepted=runtime.camera_accepted,rejected=runtime.camera_rejections,
                frames={str(k):list(v) for k,v in runtime.frames.items()},worker_alive=runtime.thread.is_alive(),
                queued_scans=len(runtime.scan_queue),scan_frames=runtime.scans,feedback_alive=runtime.feedback_thread.is_alive())
        if report.get('result')!='PASS':
            import faulthandler
            with (folder/'threads-at-failure.txt').open('w') as diagnostic:
                faulthandler.dump_traceback(file=diagnostic,all_threads=True)
        try:control(2);spin(.2)
        except Exception as error:report['stop_error']=str(error)
        report['cleanup_errors']=supervisor.rollback();report['processes']=supervisor.manifest()
        (folder/'diagnostics.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in diagnostics))
        (folder/'command-timeline.json').write_text(json.dumps(commands))
        if runtime is not None:runtime.close()
        node.destroy_node();rclpy.shutdown()
        (folder/'report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
    return 0 if report['result']=='PASS' else 2

if __name__=='__main__':raise SystemExit(main())
