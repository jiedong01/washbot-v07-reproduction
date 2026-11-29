"""One operator entry, one session, one supervisor, one P6 actuator path."""
import copy
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import struct
import sys
import time
import yaml
from .model import CommandPlan,CheckResult,CheckStatus,ControlError,FailureCode
from .session.runner import SessionRunner
from .safety.client import SafetyClient
from .storage import atomic_json
from .profiles.loader import config_directory


def passive_identity(timeout=2.):
    """Listen only. No request, STOP or motion sent to the real endpoint."""
    from .environment import process_sources
    if any(any(Path(a).name=='base_driver_node' for a in p.get('argv',[])[:3]) for p in process_sources()):
        return dict(ok=False,reason='existing_base_driver_owner; no port takeover')
    from washbot_debug_control.dual_bay_core import wrap
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.settimeout(.25)
    try:
        sock.bind(('192.168.10.2',20001));deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            try:data,peer=sock.recvfrom(4096)
            except socket.timeout:continue
            if peer!=('192.168.10.5',20001) or len(data)!=25 or data[:4]!=b'\xaa\x55\x01\x05':continue
            crc=0xffff
            for b in data[:-2]:
                crc^=b
                for _ in range(8):crc=(crc>>1)^0xa001 if crc&1 else crc>>1
            if crc!=int.from_bytes(data[-2:],'little') or int.from_bytes(data[6:8],'little')!=15:continue
            major,minor,fw0,fw1,fw2,hw,caps,build=struct.unpack('<BBBBBHII',data[8:-2])
            return dict(ok=major==6 and minor==0 and caps&0xe0==0xe0,profile=[major,minor],
                        firmware=[fw0,fw1,fw2],capabilities=caps,build=build,peer=peer,
                        reason='P6_identity_admitted' if major==6 and caps&0xe0==0xe0 else 'P6_REQUIRED_P5_PEER_REJECTED',read_only=True)
        return dict(ok=False,reason='no_fresh_DEVICE_INFO_from_192.168.10.5:20001',read_only=True)
    except OSError as error:return dict(ok=False,reason='passive_identity_unavailable:'+str(error),read_only=True)
    finally:sock.close()


def simulation_calibration(config):
    from .dual_bay_core import quaternion_product,quaternion_rpy,quaternion_matrix
    result=copy.deepcopy(config)
    poses={}
    for name,pitch in [('LEVEL',0.),('DOWN',math.pi/4)]:
        rot=quaternion_product(quaternion_rpy(0,pitch,math.pi/2),quaternion_rpy(-math.pi/2,0,-math.pi/2))
        poses[name]=dict(translation=[0.,.12193,1.8],quaternion=rot,source='synthetic_pose_fixture_NOT_PHYSICAL_CALIBRATION')
    result['camera_poses']=poses
    result['camera_validation']=dict(source='analytic_common_plane_replay_fixture',physical=False)
    return result


def prepare_configs(root,folder,simulation,config=None):
    """Derive session configs from existing production configs, not a new stack."""
    root,folder=Path(root),Path(folder)
    config=config or yaml.safe_load((config_directory()/'dual_bay.yaml').read_text())
    planning_radius=config['footprint_radius_m']+config['clearance_m']+.03
    nav=yaml.safe_load((root/'src/washbot_bringup/config/nav2_params.yaml').read_text())
    linear,angular=(.20,.60) if simulation else (.12,.20)
    ctrl=nav['controller_server']['ros__parameters'];ctrl['controller_frequency']=20.
    ctrl['general_goal_checker'].update(xy_goal_tolerance=.04,yaw_goal_tolerance=math.pi,stateful=False)
    ctrl['progress_checker'].update(required_movement_radius=.08,movement_time_allowance=30.)
    ctrl['FollowPath']=dict(plugin='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
        desired_linear_vel=linear,lookahead_dist=.4,min_lookahead_dist=.3,max_lookahead_dist=.6,lookahead_time=1.5,
        rotate_to_heading_angular_vel=angular,transform_tolerance=.2,use_velocity_scaled_lookahead_dist=True,
        min_approach_linear_velocity=.02,approach_velocity_scaling_dist=.6,use_collision_detection=True,
        max_allowed_time_to_collision_up_to_carrot=1.,use_regulated_linear_velocity_scaling=True,
        use_cost_regulated_linear_velocity_scaling=True,cost_scaling_dist=.8,cost_scaling_gain=1.,
        inflation_cost_scaling_factor=3.,regulated_linear_scaling_min_radius=.9,regulated_linear_scaling_min_speed=.04,
        use_rotate_to_heading=True,rotate_to_heading_min_angle=.15,max_angular_accel=1.5,allow_reversing=False)
    for name in ('local_costmap','global_costmap'):
        p=nav[name][name]['ros__parameters'];p['robot_base_frame']='base_footprint'
        # Enclose the real 0.4m square plus the 0.12m clearance, in BOTH planners.
        p['footprint']=json.dumps([[planning_radius*math.cos(i*math.pi/16),planning_radius*math.sin(i*math.pi/16)] for i in range(32)])
        p['footprint_padding']=0.0
        p['inflation_layer'].update(inflation_radius=1.0,cost_scaling_factor=3.0)
        p.setdefault('static_layer',{}).update(plugin='nav2_costmap_2d::StaticLayer',map_subscribe_transient_local=True,map_topic='/dual_bay/navigation_map')
        p['plugins']=['static_layer','inflation_layer'] if name=='global_costmap' else ['static_layer','obstacle_layer','inflation_layer']
        if name=='global_costmap':
            p['static_layer']['map_subscribe_transient_local']=True
            p['static_layer']['map_topic']='/dual_bay/navigation_map'
    nav['planner_server']['ros__parameters']['GridBased']['tolerance']=0.0
    nav['bt_navigator']['ros__parameters']['robot_base_frame']='base_footprint'
    # Humble's default 20ms is an action/service acknowledgement timeout,
    # not a chassis watchdog. ARM planning/clear-costmap RPCs exceeded it and
    # left late recovery actions running. Keep the existing BT and hard motor
    # deadlines; give these bounded RPCs time to acknowledge on the X5.
    nav['bt_navigator']['ros__parameters'].update(bt_loop_duration=50,default_server_timeout=1000)
    nav['behavior_server']['ros__parameters']['robot_base_frame']='base_footprint'
    (folder/'nav2.yaml').write_text(yaml.safe_dump(nav))
    chain=yaml.safe_load((root/'src/washbot_bringup/config/motion_chain_protocol5.yaml').read_text())
    for name in ('velocity_smoother','collision_monitor','motion_gate'):
        p=chain[name]['ros__parameters']
        if name=='velocity_smoother':p.update(max_velocity=[linear,0.,angular],min_velocity=[-linear,0.,-angular])
        elif name=='collision_monitor':p['base_frame_id']='base_footprint'
        else:p.update(protocol_profile='6.0',selected_topic='/cmd_vel_smoothed',output_topic='/cmd_vel_dual_final',output_enabled=True,max_linear_x=linear,max_angular_z=angular)
    (folder/'motion-chain.yaml').write_text(yaml.safe_dump(chain))
    driver=yaml.safe_load((root/'src/washbot_base_driver/config/base_driver_protocol6.yaml').read_text())
    p=driver['base_driver_node']['ros__parameters'];p.update(max_vx=linear,max_wz=angular,base_frame='base_footprint')
    if simulation:
        port=int(os.environ.get('DUAL_BAY_SIM_PORT','36501'))
        if not 30000<=port<65534:raise ValueError('isolated simulation high ports required; physical port forbidden')
        p.update(local_ip='127.0.0.1',mcu_ip='127.0.0.1',local_port=port+1,mcu_port=port)
        # Ideal byte-driven fixture has only mm/mrad quantization and no
        # encoder noise. These conservative 1cm/0.01rad uncertainties describe
        # that fixture; the real driver's measured/default covariances remain.
        p.update(odom_pose_covariance_xy=.0001,odom_pose_covariance_yaw=.0001,
                 odom_twist_covariance_linear=.0001,odom_twist_covariance_angular=.0001)
    (folder/'driver.yaml').write_text(yaml.safe_dump(driver))
    return linear,angular


def node_command(package,executable):
    from ament_index_python.packages import get_package_prefix
    return [str(Path(get_package_prefix(package))/'lib'/package/executable)]


def critical_command(argv,config):
    cpu=config.get('_critical_feedback_cpu')
    return ['taskset','-c',str(cpu)]+argv if cpu is not None else argv


def start_motion_chain(supervisor,chain):
    chain=str(chain)
    for name,package in [('cmd_vel_arbiter','washbot_bringup'),('motion_gate','washbot_bringup'),
                         ('velocity_smoother','nav2_velocity_smoother'),('collision_monitor','nav2_collision_monitor')]:
        argv=node_command(package,name)+['--ros-args','--params-file',chain]
        if name=='velocity_smoother':argv+=['-r','cmd_vel:=/cmd_vel_selected','-r','cmd_vel_smoothed:=/cmd_vel_smoothed']
        supervisor.start(name,argv,os.environ.copy())
    supervisor.start('motion_lifecycle',node_command('nav2_lifecycle_manager','lifecycle_manager')+['--ros-args','-r','__node:=dual_motion_lifecycle',
        '-p','autostart:=false','-p','node_names:=[velocity_smoother, collision_monitor]'],os.environ.copy())


def start_navigation(supervisor,folder,linear,angular):
    supervisor.start('nav2',['ros2','launch','washbot_bringup','washbot_navigation.launch.py',
        'protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_ekf:=false',
        'start_robot_state_publisher:=false','start_lidar:=false','start_localization:=false',
        'start_nav2:=true','autostart:=false','planner_allow_unknown:=false',
        'lifecycle_start_delay:=3.0',
        'nav2_params_file:='+str(Path(folder)/'nav2.yaml'),
        'max_nav_linear_speed:='+str(linear),'max_nav_angular_speed:='+str(angular),'rviz:=false'],
        os.environ.copy(),shutdown_timeout=12.)


def run_dual_bay(store,registry,*,simulation=False,choose=input):
    os.environ.setdefault('OPENBLAS_NUM_THREADS','1');os.environ.setdefault('OMP_NUM_THREADS','1')
    from .manual import control_lock
    from .dual_bay_core import bay_layout,service_targets,order_targets,Dwell,FullTurn,transform,inverse
    config=yaml.safe_load((config_directory()/'dual_bay.yaml').read_text())
    if simulation:
        if os.environ.get('ROS_LOCALHOST_ONLY')!='1' or int(os.environ.get('ROS_DOMAIN_ID','0'))==0:
            raise ValueError('模拟必须使用独立 ROS_DOMAIN_ID 和 ROS_LOCALHOST_ONLY=1；不连接真实底盘')
        os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=str(config_directory()/'isolated_udp.xml')
        os.environ['RMW_IMPLEMENTATION']='rmw_fastrtps_cpp'
        config=simulation_calibration(config)
        import platform
        available=sorted(os.sched_getaffinity(0))
        if platform.machine().lower() in ('aarch64','arm64') and len(available)>=6:
            # Five compute cores + one reserved feedback/transport core. Keep
            # the other two X5 cores outside this isolated simulation budget.
            config['_critical_feedback_cpu']=available[-1]
            os.sched_setaffinity(0,available[:-1])
    plan=CommandPlan('dual_bay','dual_bay','dual_bay','native_v2',True,(),runtime_supported=True)
    evidence=dict(simulation=simulation,scenario=os.environ.get('DUAL_BAY_SIM_SCENARIO','success') if simulation else 'physical',physical_motion_accepted=False,water_allowed=False,
                  firmware_modified=False,operator_authorization='START_REQUIRED')
    session=store.create(plan,registry.resolve('dual_bay'),registry.root,evidence)
    folder=store.directory/session.session_id;owned={}
    def startup(supervisor):
        issues=[]
        if not simulation:
            identity=passive_identity();evidence['passive_identity']=identity
            if not identity['ok']:issues.append(identity['reason'])
            for pose in ('LEVEL','DOWN'):
                if not config['camera_poses'].get(pose):issues.append('缺少 '+pose+' 完整 base→optical 实测外参')
            if not config.get('camera_validation'):issues.append('缺少两档同墙/地面投影误差验证')
            footprint=config.get('physical_footprint_validation') or {}
            polygon=footprint.get('polygon',[])
            if not footprint.get('source') or len(polygon)<3:
                issues.append('完整机器人 footprint 未实测；现场 Nav2 仅有临时底盘轮廓')
            elif any(len(p)!=2 or not all(math.isfinite(v) for v in p) or math.hypot(*p)>config['footprint_radius_m'] for p in polygon):
                issues.append('完整机器人 footprint 超出配置的安全包络或数据无效')
            if not Path('/dev/ttyUSB0').exists():issues.append('C1 /dev/ttyUSB0 不存在')
        atomic_json(folder/'preflight.json',dict(**evidence,blocking_reasons=issues,configuration=config))
        if issues:raise ControlError(FailureCode.SAFETY_NOT_READY,'双工位禁止真实运动：'+'；'.join(issues))
        import rclpy
        from .dual_bay_ros import Runtime
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO);owned['rclpy']=rclpy
        runtime=Runtime(config,folder,supervisor,simulation);owned['runtime']=runtime
        time.sleep(.5)
        names={n for n,_ in runtime.get_node_names_and_namespaces()}
        if runtime.map_seen:raise RuntimeError('external_map_to_odom_owner_present')
        forbidden={'base_driver_node','controller_server','slam_toolbox','rtabmap','motion_gate','cmd_vel_arbiter'}
        if names&forbidden:raise RuntimeError('external_stack_present:'+str(names&forbidden))
        linear,runtime.turn_speed=prepare_configs(registry.root,folder,simulation,config)
        if simulation:
            script=registry.root/'src/washbot_base_driver/tools/protocol6_sim.py'
            scenario=os.environ.get('DUAL_BAY_SIM_SCENARIO','success')
            if scenario not in ('success','p5','blocked_point','detector_gap'):raise ValueError('unknown isolated simulation scenario')
            ports=yaml.safe_load((folder/'driver.yaml').read_text())['base_driver_node']['ros__parameters']
            supervisor.start('sim_mcu',critical_command([sys.executable,str(script),'--port',str(ports['mcu_port']),'--peer-port',str(ports['local_port']),'--profile','5' if scenario=='p5' else '6','--evidence',str(folder/'mcu.jsonl')],config),os.environ.copy())
        supervisor.start('base_driver',critical_command(node_command('washbot_base_driver','base_driver_node')+['--ros-args','--params-file',str(folder/'driver.yaml')],config),os.environ.copy())
        from .environment import robot_state_command
        def description(sup):
            command,_=robot_state_command(registry.root,folder)
            sup.start('robot_description',command,os.environ.copy())
        if simulation:
            description(supervisor)
            supervisor.start('scene',[sys.executable,'-m','washbot_debug_control.dual_bay_scene'],os.environ.copy())
        else:
            from .rtab import start_inputs
            from .readiness.ros import RosAdapter
            with RosAdapter(read_only=True,service_allowlist=set()) as ros:
                ros.spin(.5);start_inputs(supervisor,registry,ros,folder,start_driver=lambda *_:None,start_description=description)
        runtime.wait(lambda:runtime.odom is not None and runtime.p6.get('identity_admitted') and runtime.link and runtime.link.communication_ready,
                     20.,'P6_identity_or_odometry_not_ready',motion=False)
        runtime.home_odom=__import__('washbot_debug_control.dual_bay_ros',fromlist=['pose2']).pose2(runtime.odom.pose.pose)
        runtime.event('HOME_initialized',odom=runtime.home_odom,heading_zero='actual_chassis_at_session_start')
        # LEVEL is selected before RTAB starts. Frames are routed through the
        # stamped gate and dedicated calibrated TF, never the old fixed TF.
        runtime.switch_camera('LEVEL')
        supervisor.start('rtabmap',['ros2','launch','washbot_mapping','rtabmap_mapping.launch.py',
            'database_path:='+str(folder/'rtab.db'),'rgb_image_topic:=/dual_bay/rgb',
            'depth_image_topic:=/dual_bay/depth','rgb_camera_info_topic:=/dual_bay/info',
            'frame_id:=base_footprint','odom_topic:=/odom','scan_qos:=2'],os.environ.copy(),shutdown_timeout=15.)
        try:
            runtime.wait(lambda:runtime.last_map is not None,35.,'RTAB_occupancy_not_received',motion=False)
        except TimeoutError:
            runtime.event('mapping_input_failure',image_triplets={str(k):list(v) for k,v in runtime.frames.items()},
                accepted=runtime.camera_accepted,rejected=runtime.camera_rejections,scan_frames=runtime.scans,
                queued_scans=len(runtime.scan_queue),base_receive_age=time.monotonic()-runtime.base_at,
                executor_nodes=[n.get_name() for n in runtime.worker_executor.get_nodes()])
            import faulthandler
            with (folder/'mapping-input-threads.txt').open('w') as diagnostic:
                faulthandler.dump_traceback(file=diagnostic,all_threads=True)
            raise
        # Complete the small safety lifecycle before Nav2's parallel startup
        # loads the limited ARM CPU. Never treat a launched node as ACTIVE.
        start_motion_chain(supervisor,folder/'motion-chain.yaml')
        runtime.wait_motion_chain()
        start_navigation(supervisor,folder,linear,runtime.turn_speed)
        runtime.activate_navigation()
        if not runtime.nav.wait_servers(30.):raise RuntimeError('Nav2_action_servers_unavailable')
        runtime.check_tf_owners()
        runtime.event('startup_complete',map_to_odom_owner='rtabmap',motion_exit='/cmd_vel_dual_final → base_driver P6 0x62',same_session=session.session_id,map_to_odom_publisher_gids=list(runtime.map_authors))
    def safety(operation,args):
        rt=owned.get('runtime')
        if rt is None:return CheckResult('dual_bay_'+operation,CheckStatus.FAIL,'未启动 P6 组件；没有运动发送')
        if operation=='query':
            ok=rt.p6.get('identity_admitted') and rt.link and rt.link.communication_ready
            return CheckResult('P6_identity_and_original_communication_gate',CheckStatus.PASS if ok else CheckStatus.FAIL,str(rt.p6))
        if operation=='stop':
            try:rt.stop(quick=True);rt.wait_stopped();ok=True
            except Exception as e:rt.event('stop_unconfirmed',reason=str(e));ok=False
            return CheckResult('dual_bay_stop',CheckStatus.PASS if ok else CheckStatus.FAIL,'MCU_STOP_CONFIRMED' if ok else 'MCU_STOP_UNCONFIRMED')
        return CheckResult('dual_bay_'+operation,CheckStatus.FAIL,'unsupported automatic authorization')
    def workload(supervisor):
        rt=owned['runtime']
        try:
            from std_msgs.msg import UInt8
            rt.mode.publish(UInt8(data=3))
            rt.wait(lambda:rt.system is not None and rt.system.mode==3 and rt.system.state==2 and rt.link and rt.link.communication_ready,
                    15.,'P6_AUTO_MAPPING_not_ACK_RUNNING',motion=False)
            rt.stop();rt.wait_stopped()
            initial=rt.home_odom
            from .dual_bay_ros import pose2
            current=pose2(rt.odom.pose.pose)
            if math.dist(initial[:2],current[:2])>.02 or abs(wrap_core(initial[2]-current[2]))>.02:
                raise RuntimeError('HOME_moved_before_reference; restart and authorize a new round')
            zero=rt.call('/base/p6_set_home_zero')
            if not zero.success:raise RuntimeError('HOME_zero_rejected:'+zero.message)
            rt.wait(lambda:rt.p6.get('zero_valid'),5,'HOME_zero_echo_missing',motion=False)
            rearm=rt.call('/motion_gate/rearm')
            if not rearm.success:raise RuntimeError('existing_safety_rearm_rejected:'+rearm.message)
            rt.event('operator_authorization',evidence='START, P6 epoch echo, original gate explicit rearm',epoch=rt.p6['epoch'])
            rt.set_phase('HOME_TURN');full=FullTurn(rt.p6['local_yaw'])
            # Update yaw from continuous actual feedback while turning, not just
            # segment endpoints (which could alias +/-pi).
            stop_measure=__import__('threading').Event()
            def measure():
                while not stop_measure.wait(.02):
                    try:full.update(rt.p6['local_yaw'])
                    except Exception as e:owned['yaw_error']=str(e);break
            thread=__import__('threading').Thread(target=measure,daemon=True);thread.start()
            try:
                for i,angle in enumerate((math.pi/2,math.pi,3*math.pi/2,2*math.pi+.08)):
                    rt.turn(angle,'HOME_segment_'+str(i+1))
            finally:stop_measure.set();thread.join(1)
            if owned.get('yaw_error') or full.accumulated<2*math.pi:raise RuntimeError('full_turn_not_measured:'+str(full.accumulated))
            rt.event('HOME_full_turn_verified',measured_yaw_rad=full.accumulated)
            rt.set_phase('COVERAGE');rt.update_geometry()
            if not rt.coverage.boundary:raise RuntimeError('conservative_boundary_evidence_insufficient; motion paused')
            cycle=0
            while cycle<30:
                rt.health();rt.switch_camera('DOWN' if cycle%2==0 else 'LEVEL')
                rt.update_geometry();rt.observe_ground_paint()
                report=rt.coverage.report(rt.local_pose());atomic_json(folder/'coverage.json',report)
                if report['complete'] and getattr(rt,'entrance_verified',False):break
                if not getattr(rt,'entrance_verified',False):
                    entry=np_mean_points(rt.entrance)
                    rear=np_mean_points(rt.coverage.boundary)
                    angle=math.atan2(entry[1]-rear[1],entry[0]-rear[0])
                    probe=(entry[0]-math.cos(angle)*.9,entry[1]-math.sin(angle)*.9,angle)
                    if not rt.coverage.safe(probe):raise RuntimeError('no_safe_vantage_to_confirm_entrance_endpoints')
                    rt.goto(probe,'entrance_evidence_probe')
                    for j in (1,2,3,4):rt.turn(angle+j*math.pi/2,'entrance_observation_'+str(j))
                    rt.update_geometry();cycle+=1;continue
                target=rt.coverage.next_goal(rt.local_pose())
                if target is None:
                    rt.event('coverage_residual',**report);break
                rt.resume();rt.goto(target,'coverage_'+str(cycle));cycle+=1
            report=rt.coverage.report(rt.local_pose());atomic_json(folder/'coverage.json',report)
            atomic_json(folder/'blindspots.json',dict(unknown=report['unknown'],clearance_unobserved=report['clearance_unobserved'],unreachable=report['unreachable'],reason=report['residual_reason']))
            atomic_json(folder/'boundary.json',dict(polygon=rt.coverage.boundary,entrance=rt.entrance,updates=rt.coverage.revisions,source='C1 + RTAB observations'))
            rt.event('coverage_observation_result',complete=report['complete'],unknown_cells=len(report['unknown']),unreachable_cells=len(report['unreachable']))
            if report['unknown']:raise RuntimeError('coverage_unresolved_unknown; blindspots.json records reasons')
            rt.bays=bay_layout(rt.coverage.boundary,rt.entrance,config['footprint_radius_m'],config['clearance_m'],markings=rt.ground_paint.lines)
            atomic_json(folder/'semantic-map.json',dict(geometry=report,semantic=dict(walls='observed_C1',entrance=rt.entrance,ground_markings=rt.ground_paint.lines or 'NOT_OBSERVED'),decision=rt.bays,frame='HOME_keyframe_anchor'))
            rt.event('dual_bays_and_templates',bays=rt.bays)
            rt.resume();rt.goto((0,0,0),'HOME_before_watch');rt.switch_camera('LEVEL')
            served_count=0
            while True:
                rt.set_phase('WATCH')
                center=np_mean_centers(rt.bays)
                # Calibrated optical Z in base frame determines side-mounted
                # camera yaw. Servo command values never substitute for TF.
                from .dual_bay_core import quaternion_matrix
                axis=quaternion_matrix(config['camera_poses']['LEVEL']['quaternion']) @ [0,0,1]
                scan_center=math.atan2(center[1],center[0])-math.atan2(axis[1],axis[0])
                rt.turn(scan_center,'watch_center')
                from .dual_bay_core import view_visibility
                info=rt.latest_images[1]['info']
                visibility=view_visibility(rt.bays,rt.local_pose(),config['camera_poses']['LEVEL'],info.k,info.width,info.height)
                rt.event('watch_field_of_view',center_body_yaw=scan_center,half_range_deg=15.,bays=visibility,
                    two_bay_centers_visible=all(v['center_visible'] for v in visibility.values()),
                    limitation='templates outside calibrated image FOV cannot prove departure; simulation lock observations are explicit fixtures')
                bay=None;next_sweep=time.monotonic()+config['sweep_interval_s'];sign=1
                while bay is None:
                    rt.health();bay=rt.observe_vehicles()
                    if getattr(rt,'candidate_present',False):
                        # Stop on the first candidate; continuous geometry still
                        # has to pass 30 seconds, low score/misses reset it.
                        rt.set_phase('CONFIRM') if rt.phase!='CONFIRM' else None
                    elif time.monotonic()>=next_sweep:
                        rt.turn(scan_center+sign*math.radians(15),'watch_sweep');sign=-sign
                        next_sweep=time.monotonic()+config['sweep_interval_s']
                    time.sleep(.1)
                rt.stop();rt.wait_stopped();h=rt.confirmation.histories[bay]
                rt.event('vehicle_30s_confirmed',bay=bay,history=h,duration_s=(h['last']-h['start'])/1e9)
                d=rt.vehicle_geometry[bay]
                wheels,wheel_reason=rt.measured_wheels((*d['position'],d['yaw']),h['start'])
                rt.event('wheel_observation',measured=wheels,reason=wheel_reason)
                targets=service_targets((*d['position'],d['yaw']),d['length'],d['width'],source=d['source'],wheels=wheels)
                # Costs are conservative collision-checked raster shortest paths;
                # the actual execution always uses Nav2 global/local/BT.
                contour=[transform((x,y,0),(*d['position'],d['yaw']))[:2] for x,y in
                    [(-d['length']/2,-d['width']/2),(d['length']/2,-d['width']/2),(d['length']/2,d['width']/2),(-d['length']/2,d['width']/2)]]
                rt.coverage.semantic_obstacles=[contour];rt.publish_navigation_map()
                costs=raster_costs(rt.coverage,[rt.local_pose()]+[t['dock'] for t in targets])
                atomic_json(folder/'service-planning.json',dict(targets=targets,costs={str(k):v for k,v in costs.items()},body_contour=contour))
                targets=order_targets(targets,rt.local_pose(),lambda a,b:costs.get((tuple(a),tuple(b)),float('inf')))
                atomic_json(folder/'service-targets.json',dict(bay=bay,targets=targets,provenance=d['source']))
                rt.set_phase('SERVICE');completed=[];rt.completed_points=completed
                for target in targets:
                    name=target['name'];dock=target['dock']
                    if not rt.coverage.safe(dock):raise RuntimeError('PAUSED_UNSAFE_DOCK:'+name+' completed='+str(completed))
                    rt.resume();rt.goto(dock,name);rt.wait_stopped()
                    dwell=Dwell(dock,config['dwell_s']);deadline=time.monotonic()+90
                    while True:
                        rt.health();base=rt.base
                        done=dwell.update(rt.local_pose(),base.vx_actual_mm_s/1000.,base.wz_actual_mrad_s/1000.,
                            rt.p6.get('tracking',True),base.control_mode,base.stamp_ms,time.monotonic(),
                            max(time.monotonic()-rt.base_at,(rt.get_clock().now().nanoseconds-(base.header.stamp.sec*10**9+base.header.stamp.nanosec))/1e9))
                        if done:break
                        if time.monotonic()>deadline:raise RuntimeError('PAUSED_DWELL_NOT_STABLE:'+name+' completed='+str(completed))
                        if math.dist(rt.local_pose()[:2],dock[:2])>.08 or abs(wrap_core(rt.local_pose()[2]-dock[2]))>.06:
                            rt.event('dwell_reposition',name=name);rt.resume();rt.goto(dock,name+'_reposition');rt.wait_stopped()
                        time.sleep(.03)
                    completed.append(name)
                    rt.event('point_complete',name=name,duration_s=dwell.samples[-1][0]-dwell.start,resets=dwell.resets,samples=dwell.samples,completed=completed)
                rt.confirmation.mark_served(bay);served_count+=1
                rt.set_phase('RETURN');rt.resume();rt.goto((0,0,0),'HOME_after_service')
                rt.event('returned_HOME',home_map=rt.map_home(),pose=rt.local_pose(),completed=completed)
                if simulation:
                    # Keep receiving the same car for >1s and an occlusion. The
                    # bay remains locked; fresh stationary confidence cannot
                    # re-enqueue a served car until independent departure proof.
                    for _ in range(20):
                        assert rt.observe_vehicles() is None
                        rt.confirmation.departure(bay,rt.get_clock().now().nanoseconds,fresh=True,visible=False,geometry_empty=True)
                        time.sleep(.1)
                    assert bay in rt.confirmation.served
                    rt.event('same_car_deduplicated',bay=bay,occlusion_did_not_unlock=True)
                    break
                # Physical mode intentionally continues watching in this same
                # session. Unlock only through fresh visible + empty geometry.
            rt.set_phase('SIMULATION_CYCLE_COMPLETE' if simulation else 'WATCH')
        finally:
            try:rt.stop(quick=True);rt.wait_stopped();rt.event('final_STOP_confirmed')
            finally:
                export_grid(rt,folder)
                if rt.last_map:atomic_json(folder/'final-status.json',dict(phase=rt.phase,simulation=simulation,water_frames='checked_in_mcu_wire_audit',physical_motion_accepted=False))
    with control_lock('manual'),control_lock('base'):
        try:
            result=SessionRunner(store,SafetyClient(safety)).execute(plan,registry.resolve('dual_bay'),registry.root,evidence,[],[],
                start_dependencies=startup,workload=workload,session=session,
                confirm=(lambda:'START') if simulation else lambda:choose('双工位全程不出水。保持急停可用，输入 START 授权本轮运动 > ').strip())
        finally:
            if owned.get('runtime'):owned['runtime'].close()
            if owned.get('rclpy'):owned['rclpy'].shutdown()
    return result


def wrap_core(x):return math.atan2(math.sin(x),math.cos(x))

def np_mean_points(points):
    return tuple(sum(v[i] for v in points)/len(points) for i in range(2))


def np_mean_centers(bays):
    return tuple(sum(v['center'][i] for v in bays.values())/len(bays) for i in range(2))


def raster_costs(coverage,poses):
    from collections import deque
    resolution=.10
    key=lambda p:tuple(int(math.floor(float(v)/resolution)) for v in p[:2])
    point=lambda k:((k[0]+.5)*resolution,(k[1]+.5)*resolution)
    polygon=coverage.boundary
    lo=[math.floor(min(p[i] for p in polygon)/resolution) for i in range(2)]
    hi=[math.ceil(max(p[i] for p in polygon)/resolution) for i in range(2)]
    allowed={(x,y) for x in range(lo[0],hi[0]+1) for y in range(lo[1],hi[1]+1) if coverage.safe(point((x,y)))}
    costs={}
    for pose in poses:
        start=key(pose)
        if start not in allowed:
            near=[k for k in allowed if math.dist(point(k),pose[:2])<.15]
            if not near:continue
            start=min(near,key=lambda k:math.dist(point(k),pose[:2]))
        dist={start:0};queue=deque([start])
        while queue:
            k=queue.popleft()
            for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)):
                n=k[0]+dx,k[1]+dy
                if n in allowed and n not in dist:dist[n]=dist[k]+1;queue.append(n)
        for goal in poses:
            g=key(goal)
            if g not in dist:
                near=[k for k in dist if math.dist(point(k),goal[:2])<.15]
                if not near:continue
                g=min(near,key=lambda k:math.dist(point(k),goal[:2]))
            costs[(tuple(pose),tuple(goal))]=dist[g]*resolution
    return costs


def export_grid(rt,folder):
    if rt.last_map is None:return
    import numpy as np
    atomic_json(folder/'camera-gate.json',dict(accepted=rt.camera_accepted,rejected=rt.camera_rejections,mechanical_arrival='NOT_MEASURED',physical_calibration=not rt.simulation,map_to_odom_publisher_gids=list(rt.map_authors)))
    atomic_json(folder/'final-geometry.json',rt.coverage.report(rt.local_pose()))
    for name,msg in [('occupancy',rt.last_map),('navigation',getattr(rt,'last_navigation_map',None))]:
        if msg is None:continue
        arr=np.asarray(msg.data).reshape(msg.info.height,msg.info.width)
        img=np.where(arr<0,205,np.where(arr>=50,0,254)).astype(np.uint8)[::-1]
        with (folder/(name+'.pgm')).open('wb') as f:f.write(f'P5\n{msg.info.width} {msg.info.height}\n255\n'.encode()+img.tobytes())
        p=msg.info.origin.position
        (folder/(name+'.yaml')).write_text(yaml.safe_dump(dict(image=name+'.pgm',resolution=msg.info.resolution,origin=[p.x,p.y,0.],negate=0,occupied_thresh=.65,free_thresh=.2)))
