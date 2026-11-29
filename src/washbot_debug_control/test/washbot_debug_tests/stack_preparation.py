"""Finite loading/configuration of real controllers in an OS network namespace.

These are original nodes and configurations. Synthetic inputs require an explicit isolated-test option. No task goal,
coordinator, base driver, authorization bridge or hardware interface is started.
"""
from dataclasses import replace
import json
import os
from pathlib import Path
import time
import subprocess
from washbot_debug_control.model import ControlError, FailureCode, PlanStep
from .preparation import compile_preparation, source_record, process_sources
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.readiness.ros import RosAdapter
from washbot_debug_control.storage import atomic_json


def compile_stack(planner, mode, seconds=5., *, with_mapping=False, exercise_lifecycle=False, fixture_inputs=False):
    if mode not in {'47','48.1','48.1-legacy','48.2'}:raise ValueError('Unsupported core preparation profile')
    if fixture_inputs and not with_mapping and mode!='47':raise ValueError('Fixture inputs require an explicit mapping preparation')
    plan, relation=compile_preparation(planner,mode if mode.startswith('48.') else '48.1',backend='real_readonly',interface='ISOLATED_NO_MCU',seconds=min(seconds,15.))
    if mode=='47':
        from washbot_debug_tests.static_profiles import compile_profile
        contract=compile_profile(planner.registry.static_profiles[mode],{},planner=planner,environment={})
        plan=replace(plan,mode=mode,resolved_mode=mode)
        relation.update(mode=mode,original_mode_argv={s.get('component',s['operation']):s['argv'] for s in contract['stages'] if 'argv' in s},typed_inputs=contract['inputs'])
    if not 1<=seconds<=60:raise ValueError('Finite component observation must be 1..60 seconds')
    root=planner.registry.root
    decision=root/'src/washbot_decision/config'
    def node(executable, params=None, name=None, overrides=()):
        argv=['ros2','run','washbot_decision',executable,'--ros-args','-r','__node:='+str(name or executable)]
        if params:argv+=['--params-file',str(decision/params)]
        for key,value in overrides:argv+=['-p',key+':='+value]
        return argv
    commands={}
    lifecycle=[]
    if mode=='48.1':
        original=relation['original_mode_argv']['workbay_mapping']
        args=dict(a.split(':=',1) for a in original[4:])
        linear=args['max_mapping_linear_speed']
        angular=args['max_mapping_angular_speed']
        commands['navigation']=['ros2','launch','washbot_bringup','washbot_navigation.launch.py',
          'protocol_profile:=5.0','start_protocol5_task_coordinator:=false','start_lidar:=false',
          'start_robot_state_publisher:=false','start_ekf:=false','start_localization:=false',
          'start_nav2:=true','autostart:=false','mode48_1_nav2:=true','use_sim_time:=false','rviz:=false',
          'mode48_output_topic:='+args.get('follow_cmd_vel_topic','/cmd_vel_nav'),
          *(['max_nav_linear_speed:='+linear] if linear else []),*(['max_nav_angular_speed:='+angular] if angular else []),
          *(['planner_allow_unknown:=false'] if mode=='48.1' else [])]
        lifecycle=['controller_server','planner_server','behavior_server','bt_navigator','waypoint_follower',
                   *(['mode48_1_perception','mode48_1_bt_runner'] if mode=='48.1' else [])]
        commands['wheel_stop']=node('rectangle_wheel_stop_node',overrides=[('use_sim_time','false'),('wheel_stop_mode','rectangle'),('map_name','workbay_map')])
    elif mode!='47':
        geometry=mode=='48.1-legacy'
        commands['controller']=node('vehicle_geometry_follow_node' if geometry else 'vehicle_lidar_follow_node',
            'vehicle_geometry_follow.yaml' if geometry else 'vehicle_lidar_follow.yaml',name='vehicle_lidar_follow_node',
            overrides=[('use_sim_time','false'),('enable_semantic_capture','false' if geometry else 'true'),
                       ('cmd_vel_topic','/cmd_vel_real_test'),('motion_gate_allow_topic','/washbot/follow/allow_motion')])
        if geometry:
            commands['wheel_stop']=node('rectangle_wheel_stop_node',overrides=[('use_sim_time','false'),('wheel_stop_mode','rectangle'),('map_name','workbay_map')])
        else:
            commands['semantic']=['ros2','launch','washbot_sight','tagged_keyframe.launch.py']
    if with_mapping or mode=='47':
        from washbot_debug_control.mapping_runtime import mapping_commands
        commands={**mapping_commands(root,mode,contract if mode=='47' else None),**commands}
    if fixture_inputs:
        fixture=root/'src/washbot_debug_control/test/fixtures/core_sensor_inputs.py'
        relation['fixture_source']=source_record(fixture)
        commands={'test_sensor_inputs':['/usr/bin/python3',str(fixture)],**commands}
    options={'with_mapping':with_mapping,'exercise_lifecycle':exercise_lifecycle,'fixture_inputs':fixture_inputs}
    extra=['src/washbot_bringup/config/slam_toolbox_mapping.yaml',
        'src/washbot_mapping/config/odom_trust_scheduler.yaml']
    if mode=='48.1':extra+=['src/washbot_bringup/config/nav2_mode48_1.yaml']
    if mode=='48.1-legacy':extra+=['src/washbot_decision/config/vehicle_geometry_follow.yaml']
    if mode=='48.2':extra+=['src/washbot_decision/config/vehicle_lidar_follow.yaml','src/washbot_sight/launch/tagged_keyframe.launch.py']
    if mode=='47':extra+=['src/washbot_mapping/launch/rtabmap_mapping.launch.py','src/washbot_mapping/config/rtabmap_mapping.yaml']
    relation['sources']+=[source_record(root/name) for name in extra]
    relation.update(options=options,with_mapping=with_mapping or mode=='47',exercise_lifecycle=exercise_lifecycle,
        fixture_inputs=fixture_inputs,mapping_engine='rtabmap' if mode=='47' else 'slam_toolbox',
        task_correlation='UNVERIFIED_COMPLETION_NO_TASK_UUID' if mode=='48.2' else 'NO_TASK_REQUEST_IN_PREPARATION')
    relation.update(backend='isolated_real_components',observation_seconds=seconds,stack_argv=commands,
      lifecycle_nodes=lifecycle,configure_only=not exercise_lifecycle,fake_data_used=fixture_inputs,
      motion_authorization='NOT_GRANTED',task='NOT_STARTED',isolation='NEW_NETWORK_NAMESPACE_LOOPBACK_ONLY',
      readiness_scope='SOFTWARE_LOAD_AND_CONFIGURE_ONLY; absent sensors do not become READY',
      startup_deadline={'seconds':45.,'source':'Finite isolated software diagnostic budget (45 s); NOT a production startup/task/safety contract'},
      preparation_argv={},requested_starts=[],
      operation_timeout={'seconds':10.,'scope':'ISOLATED_SOFTWARE_DIAGNOSTIC_ONLY; not a production task/lease/stop deadline'})
    from .workbay import digest
    relation.pop('relation_sha256',None);relation['relation_sha256']=digest(relation)
    return replace(plan,runner='isolated_stack_preparation',static_contract=relation,
                   steps=(PlanStep('load_real_controllers',details=relation),)),relation


def assert_isolation():
    if os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise ControlError(FailureCode.CONFIG_ERROR,'Explicit isolated environment missing')
    host_inode=int(subprocess.check_output(['sudo','-n','/usr/bin/stat','-Lc','%i','/proc/1/ns/net']))
    if os.getuid()==0 or Path('/proc/self/ns/net').stat().st_ino==host_inode:
        raise ControlError(FailureCode.CONFIG_ERROR,'Real component test requires an unprivileged fresh network namespace')
    from .isolation import isolated_links
    isolated_links()
    from washbot_debug_control.profiles.loader import config_directory
    expected_xml = config_directory()/'isolated_udp.xml'
    if Path(os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE','')).resolve()!=expected_xml.resolve():
        raise ValueError('Reviewed UDP-only transport is required; shared-memory fallback forbidden')
    if os.environ.get('ROS_DOMAIN_ID')!='187' or os.environ.get('ROS_LOCALHOST_ONLY')!='1' or os.environ.get('FINAL_MOTION_CHAIN_READY')!='0':
        raise ControlError(FailureCode.CONFIG_ERROR,'Explicit isolated environment missing')


def execute_stack(store,planner,plan,relation):
    assert_isolation()
    expected_plan,expected_relation=compile_stack(planner,plan.mode,relation['observation_seconds'],**relation.get('options',{}))
    if relation!=expected_relation or plan.static_contract!=expected_relation or plan.motion_capable:
        raise ControlError(FailureCode.CONFIG_ERROR,'Stack execution contract changed after planning')
    from ament_index_python.packages import get_package_prefix
    expected=planner.registry.root/'install_v2'
    packages={'washbot_debug_control','washbot_decision','washbot_bringup','washbot_mapping','washbot_description'}
    if plan.mode=='48.2':packages.add('washbot_sight')
    prefixes={p:Path(get_package_prefix(p)).resolve() for p in packages}
    if any(not prefix.is_relative_to(expected) for prefix in prefixes.values()):
        raise ValueError('Controller package resolved outside candidate install')
    installation_evidence=[]
    for source in relation['sources']:
        path=Path(source['path']);relative=path.relative_to(planner.registry.root/'src')
        if len(relative.parts)>2 and relative.parts[1] in ('config','launch','urdf'):
            package=relative.parts[0];prefix=Path(get_package_prefix(package)).resolve()
            candidate=prefix/'share'/relative
            if not prefix.is_relative_to(expected) or not candidate.is_file() or source_record(candidate)['sha256']!=source['sha256']:
                raise ControlError(FailureCode.CONFIG_ERROR,'SOURCE_INSTALL_MISMATCH: '+str(path))
            installation_evidence.append({'source':source,'installed':source_record(candidate)})
    session=store.create(plan,planner.registry.resolve(plan.mode),planner.registry.root,relation)
    folder=store.directory/session.session_id
    result={'mode':plan.mode,'fake_data_used':relation['fixture_inputs'],'motion_authorization':'NOT_GRANTED','task':'NOT_STARTED',
            'network_namespace':str(Path('/proc/self/ns/net').readlink()),'package_prefixes':{p:str(v) for p,v in prefixes.items()},
            'execution':relation,'lifecycle':{},'physical_stop':'NOT_TESTED','source_install_identity':installation_evidence}
    from copy import deepcopy
    commands=deepcopy(relation['stack_argv'])
    for name,argv in commands.items():commands[name]=[part.replace('{session}',str(folder)) for part in argv]
    def workload(supervisor):
        from washbot_debug_control.navigation_runtime import resolve_launch,transition,verify_parameters,observe_navigation
        from washbot_debug_control.mapping_runtime import observe_map,save_mapping,check_processes
        resolved=None
        if 'robot_description' in commands:
            from washbot_debug_control.environment import robot_state_command
            commands['robot_description'],result['robot_description']=robot_state_command(planner.registry.root,folder,isolated=True)
        if 'rtabmap' in commands:
            result['resolved_rtabmap']=resolve_launch(planner.registry.root,commands['rtabmap'],folder,launch_file='rtabmap_mapping.launch.py',packages=('rtabmap_slam',))
        if 'navigation' in commands:
            resolved=resolve_launch(planner.registry.root,commands['navigation'],folder)
            result['resolved_navigation']=resolved
        if plan.mode.startswith('48.'):
            original=[part.replace('{session}',str(folder)) for part in relation['original_mode_argv']['workbay_mapping']]
            actual=resolve_launch(planner.registry.root,original,folder,launch_file='washbot_workbay_mapping.launch.py',packages=('washbot_decision',))
            result['resolved_controllers']=actual
            commands.pop('controller',None);commands.pop('wheel_stop',None)
            for name,item in actual['nodes'].items():
                if name.rsplit('/',1)[-1] not in ('vehicle_lidar_follow_node','rectangle_wheel_stop_node'):continue
                commands['controller_'+name.rsplit('/',1)[-1]]=item['argv']
        result['actual_argv']=commands
        atomic_json(folder/'stack-preparation.json',result)
        with RosAdapter(timeout=relation['operation_timeout']['seconds'],namespace='/washbot_debug/stack',service_allowlist=set()) as ros:
            # Namespace is new; a pre-existing controller indicates a collision.
            before=ros.graph(); result['graph_before']=before
            if any(name.rsplit('/',1)[-1] in relation['lifecycle_nodes']+['vehicle_lidar_follow_node'] for name in before['nodes']):
                raise ValueError('Duplicate controller in isolated namespace')
            for name,argv in commands.items():
                # ROS launch parents can finish before DDS children drain.
                # Reuse the existing RTAB five-second launch cleanup budget.
                options={'shutdown_timeout':5.} if name in ('mapping_support','navigation') else {}
                supervisor.start(name,argv,os.environ.copy(),**options)
            deadline=time.monotonic()+relation['startup_deadline']['seconds']
            while time.monotonic()<deadline:
                for name in commands:
                    if supervisor.poll(name) is not None:raise ControlError(FailureCode.RUNTIME_PROCESS_DIED,'Controller process exited: '+name)
                graph=ros.graph()
                expected_nodes=list(relation['lifecycle_nodes']) or (['rtabmap'] if plan.mode=='47' else ['vehicle_lidar_follow_node','rectangle_wheel_stop_node' if plan.mode=='48.1-legacy' else 'tagged_keyframe_node','wheel_stop_node' if plan.mode=='48.2' else 'rectangle_wheel_stop_node'])
                if 'mapping_support' in commands:expected_nodes+=['robot_state_publisher','odom_trust_scheduler','ekf_filter_node']
                if relation['with_mapping'] and relation['mapping_engine']=='slam_toolbox':expected_nodes+=['slam_toolbox']
                if all('/'+name in graph['nodes'] for name in expected_nodes):break
                ros.spin(.2)
            else:raise ControlError(FailureCode.TIMEOUT,'Real component startup deadline; missing nodes: '+str(expected_nodes))
            if result.get('robot_description',{}).get('workaround_applied'):
                expected=result['robot_description']['substitute']['realpath'];mapped=[]
                for source in process_sources():
                    if any(Path(arg).name=='robot_state_publisher' for arg in source.get('argv',[])[:3]):
                        maps=Path('/proc')/str(source['pid'])/'maps'
                        paths={line.split()[-1] for line in maps.read_text().splitlines() if 'liburdfdom_model.so' in line}
                        mapped.append({'pid':source['pid'],'libraries':sorted(paths),'verified':paths=={expected}})
                result['loaded_urdf_library']=mapped
                if len(mapped)!=1 or not mapped[0]['verified']:raise ControlError(FailureCode.DEPENDENCY_MISSING,'Candidate URDF library load not verified')
            for name in relation['lifecycle_nodes']:
                result['lifecycle'][name]=transition(ros,name,2,supervisor,relation['startup_deadline']['seconds'])
                atomic_json(folder/'stack-preparation.json',result)
            if resolved:result['parameter_verification']=verify_parameters(ros,resolved)
            if 'mapping_support' in commands:
                from washbot_debug_control.mapping_runtime import observe_inputs
                result['core_inputs']=observe_inputs(ros,relation,supervisor)
                if relation['fixture_inputs'] and result['core_inputs']['status']!='READY':
                    raise ControlError(FailureCode.READINESS_FAILED,str(result['core_inputs']['reasons']))
            if relation['with_mapping'] and relation['mapping_engine']=='slam_toolbox':
                result['mapping']=observe_map(ros,relation,supervisor,require_data=relation['fixture_inputs'])
                if relation['fixture_inputs']:
                    if result['mapping']['status']!='MAP_OBSERVED':raise ControlError(FailureCode.READINESS_FAILED,str(result['mapping']))
                    result['mapping_save']=save_mapping(ros,relation,folder,session.session_id,result['mapping'],supervisor=supervisor)
                    session.artifacts=result['mapping_save']['artifacts']
                    store.save(session)
            if relation['mapping_engine']=='rtabmap':
                from washbot_debug_control.mapping_runtime import observe_rtabmap
                result['mapping']=observe_rtabmap(ros,relation,result['resolved_rtabmap'],supervisor)
            if relation['exercise_lifecycle']:
                for name in relation['lifecycle_nodes']:
                    result['lifecycle'][name]['activation']=transition(ros,name,3,supervisor,relation['startup_deadline']['seconds'])
            if resolved:
                result['navigation']=observe_navigation(ros,relation,resolved,supervisor)
                result['navigation']['map_status']=result.get('mapping',{}).get('status','MAP_NOT_OBSERVED')
            result['retention']={'status':'FINITE_SESSION_ONLY','handoff':'HANDOFF_FAILED_IF_DETACHED; no durable owner supplied'}
            ros.spin(relation['observation_seconds'])
            result['graph_after']=ros.graph()
            result['process_sources']=process_sources()
            result['task_interfaces']={k:v for k,v in result['graph_after']['services'].items() if k.startswith(('/workbay_mapping/','/mode48/'))}
            if plan.mode.startswith('48.'):
                from .workbay_ros import observe_controller_preparation
                result['workbay']=observe_controller_preparation(ros,relation,result.get('resolved_controllers',{}))
            result['data_preparation']='ISOLATED_INPUTS_ONLY' if relation['fixture_inputs'] else 'NOT_READY_NO_SENSORS_IN_NAMESPACE'
            result['software_preparation']='LOADED_AND_CONFIGURED' if relation['lifecycle_nodes'] else 'LOADED'
            if relation['exercise_lifecycle']:
                result['deactivation']={name:transition(ros,name,2,supervisor,relation['startup_deadline']['seconds']) for name in reversed(relation['lifecycle_nodes'])}
            check_processes(supervisor)
    session=SessionRunner(store).execute(plan,planner.registry.resolve(plan.mode),planner.registry.root,relation,[],[],workload=workload,session=session,expected_exits=('map_saver',))
    if session.result == 'COMPLETED':
        session.result = 'STACK_PREPARATION_PARTIAL'
        store.save(session)
    result['scope']='Finite software load/configure session; no sensor readiness or task completion claim'
    result['session']=session.to_dict()
    result['cleanup']={'state':session.state.value,'processes':session.processes,'external_processes_terminated':False}
    atomic_json(folder/'stack-preparation.json',result)
    return result
