"""Actual Humble launch/parameter/lifecycle observations for finite V2 sessions."""
import importlib.util
from pathlib import Path
import tempfile
import time
import yaml
from .model import ControlError, FailureCode
from .environment import source_record
from .mapping_runtime import check_processes
from .storage import atomic_json


def load_launch_parameters(text):
    # Humble serializes evaluated string arrays as !!python/tuple. Accept that
    # sequence spelling only; arbitrary Python YAML constructors stay forbidden.
    class HumbleParameters(yaml.SafeLoader):
        pass
    HumbleParameters.add_constructor('tag:yaml.org,2002:python/tuple',
        lambda loader,node: loader.construct_sequence(node))
    return yaml.load(text,Loader=HumbleParameters)


def resolve_launch(root, argv, directory, *, launch_file='washbot_navigation.launch.py', packages=('nav2_','washbot_decision')):
    """Resolve reviewed ROS substitutions; never execute a Node or shell parser."""
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument, OpaqueFunction
    from launch_ros.actions import Node
    from launch.utilities import perform_substitutions, normalize_to_list_of_substitutions
    if launch_file not in ('washbot_navigation.launch.py','washbot_workbay_mapping.launch.py','rtabmap_mapping.launch.py'):
        raise ValueError('Launch source not reviewed')
    path=Path(root)/'src'/('washbot_mapping' if launch_file=='rtabmap_mapping.launch.py' else 'washbot_bringup')/'launch'/launch_file
    spec=importlib.util.spec_from_file_location('v2_reviewed_navigation_launch',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    context=LaunchContext();context.launch_configurations['ros_namespace']='/'
    context.launch_configurations.update(dict(a.split(':=',1) for a in argv[4:]))
    description=module.generate_launch_description()
    for entity in description.entities:
        if isinstance(entity,DeclareLaunchArgument):entity.execute(context)
    entities=list(description.entities)
    if launch_file=='washbot_navigation.launch.py':
        for entity in description.entities:
            if isinstance(entity,OpaqueFunction) and getattr(entity,'_OpaqueFunction__function',None) is module._mode48_lifecycle:
                expanded=entity.execute(context)
                if not all(isinstance(item,Node) for item in expanded):raise ValueError('Unexpected Nav2 lifecycle launch shape')
                entities.extend(expanded)
    if launch_file=='rtabmap_mapping.launch.py':
        # This reviewed constructor only reads its YAML and constructs Node.
        # Do not execute arbitrary OpaqueFunction actions or included launches.
        entities=module._launch_rtabmap(context)
        if not all(isinstance(item,Node) for item in entities):raise ValueError('Unexpected RTAB launch shape')
    selected={};old_tmp=tempfile.tempdir
    owned_tmp=Path(directory)/('resolved-'+launch_file.split('.')[0]);owned_tmp.mkdir(mode=0o700)
    tempfile.tempdir=str(owned_tmp)
    try:
        for entity in entities:
            if not isinstance(entity,Node):continue
            if entity.condition and not entity.condition.evaluate(context):continue
            package=perform_substitutions(context,normalize_to_list_of_substitutions(entity.node_package))
            if not any(package.startswith(prefix) for prefix in packages):continue
            # Pinned Humble preparation method expands parameter files/remaps;
            # Node.execute() is deliberately never called here.
            entity._perform_substitutions(context)
            name=entity.node_name
            if name.rsplit('/',1)[-1]=='<node_name_unspecified>':
                executable_name=perform_substitutions(context,normalize_to_list_of_substitutions(entity.node_executable))
                if executable_name!='mode48_1_bt_runner':raise ValueError('Node identity unresolved')
                name=executable_name
            files=[v for v,is_file in entity._Node__expanded_parameter_arguments if is_file]
            effective={}
            for filename in files:
                raw=load_launch_parameters(Path(filename).read_text())
                for key in ('/**',name.lstrip('/'),'/'+name.lstrip('/')):
                    effective.update(raw.get(key,{}).get('ros__parameters',{}))
            executable=perform_substitutions(context,normalize_to_list_of_substitutions(entity.node_executable))
            command=['ros2','run',package,executable,'--ros-args','-r','__node:='+name.rsplit('/',1)[-1]]
            for filename in files:command+=['--params-file',filename]
            for src,dst in entity.expanded_remapping_rules or []:command+=['-r',src+':='+dst]
            selected[name]={'package':package,'argv':command,'remappings':entity.expanded_remapping_rules or [],
                'parameter_files':[source_record(f) for f in files],'parameters':effective}
    finally:tempfile.tempdir=old_tmp
    result={'launch':source_record(path),'arguments':dict(context.launch_configurations),'nodes':selected}
    atomic_json(Path(directory)/('resolved-'+launch_file+'.json'),result)
    return result


def parameter_value(value):
    fields={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value',5:'byte_array_value',
        6:'bool_array_value',7:'integer_array_value',8:'double_array_value',9:'string_array_value'}
    return value.get(fields.get(value.get('type'),'NOT_DECLARED'))


def flattened(values,prefix=''):
    result={}
    for key,value in values.items():
        name=prefix+key
        if isinstance(value,dict):result.update(flattened(value,name+'.'))
        else:result[name]=value
    return result


def verify_parameters(ros,resolved):
    result={}
    for name,expected in resolved['nodes'].items():
        path=name if name.startswith('/') else '/'+name
        names=flattened(expected['parameters'])
        ros.service_allowlist.add((path+'/list_parameters','rcl_interfaces/srv/ListParameters'))
        ros.service_allowlist.add((path+'/get_parameters','rcl_interfaces/srv/GetParameters'))
        available=ros.call(path+'/list_parameters','rcl_interfaces/srv/ListParameters',{'prefixes':[],'depth':0})['result']['names']
        common=sorted(set(names)&set(available))
        values=ros.parameters(path,common)
        observed={key:parameter_value(v) for key,v in zip(common,values)}
        mismatched={k:{'expected':names[k],'observed':observed.get(k)} for k in common if names[k]!=observed.get(k)}
        undeclared=sorted(set(names)-set(available))
        result[path]={'observed':observed,'mismatched':mismatched,'not_declared':undeclared,
            'status':'MATCHED_AVAILABLE_PARAMETERS' if common and not mismatched else 'PROFILE_MISMATCH'}
        if not common or mismatched:raise ControlError(FailureCode.READINESS_FAILED,'NAV2_PROFILE_MISMATCH: '+str(result))
    return result


def transition(ros,name,target,supervisor,deadline_seconds):
    """Wait for the actual target lifecycle state, never infer it from response."""
    name='/'+name.lstrip('/')
    for endpoint,typ in [('/get_state','lifecycle_msgs/srv/GetState'),('/change_state','lifecycle_msgs/srv/ChangeState')]:
        ros.service_allowlist.add((name+endpoint,typ))
    evidence={}
    def state():
        # Fast DDS can discover the request endpoint before the reply endpoint
        # (upstream rmw_fastrtps#842). Retry only this read, once. A lost
        # ChangeState response remains an error; never replay the mutation.
        for attempt in range(2):
            check_processes(supervisor)
            try:return ros.lifecycle(name)['id']
            except ControlError as error:
                if error.code!=FailureCode.TIMEOUT or attempt:raise
                evidence.setdefault('read_retries',[]).append({
                    'endpoint':name+'/get_state','error':str(error)})
    before=state()
    if before==target:return {**evidence,'before':before,'after':before,'transition':'ALREADY_IN_STATE'}
    choices={(1,2):1,(2,3):3,(3,2):4,(2,1):2}
    if (before,target) not in choices:raise ControlError(FailureCode.READINESS_FAILED,'Unexpected lifecycle state: '+name+':'+str(before))
    response=ros.call(name+'/change_state','lifecycle_msgs/srv/ChangeState',{'transition':{'id':choices[before,target]}})
    if not response.get('success'):raise ControlError(FailureCode.READINESS_FAILED,'Lifecycle transition rejected: '+name)
    deadline=time.monotonic()+deadline_seconds
    while time.monotonic()<deadline:
        check_processes(supervisor);actual=state()
        if actual==target:return {**evidence,'before':before,'after':actual,'response':response}
        ros.spin(.05)
    raise ControlError(FailureCode.TIMEOUT,'Lifecycle state not confirmed: '+name)


def observe_navigation(ros,relation,resolved,supervisor):
    lifecycle={}
    for name in relation['lifecycle_nodes']:
        ros.service_allowlist.add(('/'+name+'/get_state','lifecycle_msgs/srv/GetState'))
        lifecycle[name]=ros.lifecycle('/'+name)
    actions={'/follow_path':'nav2_msgs/action/FollowPath','/spin':'nav2_msgs/action/Spin',
        '/drive_on_heading':'nav2_msgs/action/DriveOnHeading','/navigate_to_pose':'nav2_msgs/action/NavigateToPose'}
    if relation['mode']=='48.1':actions['/follow_vehicle_side']='washbot_mode48_interfaces/action/FollowVehicleSide'
    available={name:ros.action_available(name,typ) for name,typ in actions.items()}
    expected={}
    for name,node in resolved['nodes'].items():
        for source,target in node['remappings']:
            if source=='cmd_vel':expected.setdefault(target,set()).add('/'+name.lstrip('/'))
    # Multiple Behavior plugins legitimately advertise from the same node.
    # Require exactly one graph node and a proven owned OS process per owner,
    # rather than equating publisher count with controller count.
    gate=resolved['nodes'].get('mode48_safety_gate') or resolved['nodes'].get('/mode48_safety_gate')
    if gate:expected[gate['parameters']['output_topic']]={'/mode48_safety_gate'}
    graph=ros.graph();owners={};issues=[]
    import os
    from .supervisor.ownership import inspect_pid
    for topic,names in expected.items():
        endpoints=ros.node.get_publishers_info_by_topic(topic)
        actual=[ep.node_namespace.rstrip('/')+'/'+ep.node_name for ep in endpoints]
        processes={}
        for name in names:
            executable=name.rsplit('/',1)[-1]
            matches=[]
            for proc in Path('/proc').glob('[0-9]*'):
                try:
                    argv=[p.decode() for p in (proc/'cmdline').read_bytes().split(b'\0') if p]
                    if not argv or Path(argv[0]).name!=executable:continue
                    pid=int(proc.name);pgid=os.getpgid(pid)
                    leaders=[r for r in supervisor.records.values() if r.pgid==pgid and supervisor.owns(r)]
                    if len(leaders)!=1:continue
                    identity=inspect_pid(pid)
                    if identity:matches.append({'identity':identity.__dict__,'argv':argv,'owner':leaders[0].component})
                except (OSError,ValueError,UnicodeError):continue
            processes[name]=matches
            if len(matches)!=1 or graph['nodes'].count(name)!=1:issues.append('PROCESS_OWNER_NOT_VERIFIED:'+name)
        owners[topic]={'expected_nodes':sorted(names),'observed_nodes':actual,'processes':processes,
            'publisher_gids':[bytes(ep.endpoint_gid).hex() for ep in endpoints]}
        if set(actual)!=names:issues.append('CONTROL_SOURCE_CONFLICT_OR_OWNER_MISSING:'+topic)
    return {'process':'NAV2_PROCESS_STARTED','lifecycle':lifecycle,
        'lifecycle_status':'NAV2_LIFECYCLE_ACTIVE' if lifecycle and all(s['id']==3 for s in lifecycle.values()) else 'NOT_ACTIVE',
        'actions':available,'action_status':'ACTION_SERVERS_READY' if all(available.values()) else 'ACTION_SERVERS_NOT_READY',
        'output_owner_scope':'Reviewed Nav2 upstream producers and optional mode48 gate; not MCU authority',
        'output_owners':owners,'output_owner_status':'MOTION_OUTPUT_OWNER_VERIFIED' if expected and not issues else 'CONTROL_SOURCE_CONFLICT_OR_OWNER_MISSING',
        'motion_authorization':'NOT_GRANTED','issues':issues,'task':'NOT_STARTED'}
