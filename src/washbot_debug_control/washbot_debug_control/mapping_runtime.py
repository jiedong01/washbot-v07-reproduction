"""Mapping adapters for existing stack sessions; never start a base or coordinator."""
from dataclasses import asdict
from pathlib import Path
import hashlib
import time
import yaml
from .model import ControlError, FailureCode
from .environment import parameters, source_record
from .storage import atomic_json


def mapping_commands(root, mode, static_contract=None):
    root=Path(root)
    sensors=['ros2','launch','washbot_bringup','washbot_mapping.launch.py',
        'protocol_profile:=5.0','start_protocol5_task_coordinator:=false',
        'start_lidar:=false','start_robot_state_publisher:=false','start_ekf:=true',
        'start_slam:='+('false' if mode=='47' else 'true'),'use_sim_time:=false','rviz:=false']
    result={'robot_description':['{adapter:robot_state_publisher}'],'mapping_support':sensors}
    if mode=='47':
        stage=next((s for s in static_contract['stages'] if s.get('component')=='rtabmap'),None)
        if not stage or stage.get('unresolved_source_parameters'):
            raise ControlError(FailureCode.CONFIG_ERROR,'RTABMAP_COMMAND_NOT_RESOLVED')
        result['rtabmap']=stage['argv']
    return result


def check_map(message, frame):
    if not message:return ['MAP_NOT_OBSERVED']
    info=message.get('info',{});data=message.get('data',[]);issues=[]
    if message.get('header',{}).get('frame_id')!=frame:issues.append('MAP_FRAME_MISMATCH')
    if not info.get('width') or not info.get('height') or len(data)!=info.get('width',0)*info.get('height',0):issues.append('INVALID_MAP_DIMENSIONS')
    if not any(isinstance(v,int) and 0<=v<=100 for v in data):issues.append('NO_OBSERVED_MAP_CELLS')
    return issues


def observe_map(ros, relation, supervisor, *, require_data=False):
    source=Path(relation['workspace'])/'src/washbot_bringup/config'/'slam_toolbox_mapping.yaml'
    config=parameters(source)
    deadline=time.monotonic()+relation['startup_deadline']['seconds']
    result={'status':'INPUT_NOT_READY','source':source_record(source),'frame':'UNKNOWN',
        'backend':relation['backend'],'fake_data_used':relation.get('fixture_inputs',False)}
    while True:
        check_processes(supervisor)
        measured=ros.observe({'/map':'nav_msgs/msg/OccupancyGrid'}, min(2.,max(.1,deadline-time.monotonic())),transient_topics=('/map',))['/map']
        value=measured.pop('message')
        endpoints=ros.node.get_publishers_info_by_topic('/map')
        sources=[{'node':ep.node_namespace.rstrip('/')+'/'+ep.node_name,'gid':bytes(ep.endpoint_gid).hex()} for ep in endpoints]
        issues=check_map(value,config['map_frame'])
        proof=source_binding(ros,relation,supervisor,'/map',measured)
        if len(sources)!=1 or sources[0]['node']!='/slam_toolbox' or not proof['verified']:issues.append('MAP_SOURCE_NOT_VERIFIED')
        measured['source_binding']=proof
        result.update(observation=measured,sources=sources,map_issues=issues)
        if not result['map_issues']:
            # Preserve source/header and receive time separately, with a bounded
            # map payload summary instead of recording megabytes of cells.
            info=value['info'];stamp=value['header']['stamp']
            result.update(status='MAP_OBSERVED',frame=value['header']['frame_id'],
                map_summary={'header':value['header'],'info':info,'known_cells':sum(v>=0 for v in value['data']),
                    'cells_sha256':hashlib.sha256(bytes(v+1 for v in value['data'])).hexdigest()},
                header_age_s=time.time()-(stamp['sec']+stamp['nanosec']/1e9))
            # Source-owned publication interval; no sensor freshness relaxation.
            if result['header_age_s']<0 or result['header_age_s']>config['map_update_interval']+config['transform_timeout']:
                result['status']='STALE_SOURCE_DATA'
                if require_data and time.monotonic()<deadline:
                    continue  # A latched old sample is not the final startup verdict.
            return result
        if not require_data or time.monotonic()>=deadline:return result


def check_processes(supervisor):
    for row in supervisor.status():
        if row.get('component')=='map_saver' and row['returncode']==0:
            continue  # The sole finite native export worker is allowed to finish.
        if row['returncode'] is not None:
            raise ControlError(FailureCode.RUNTIME_PROCESS_DIED,'Required core component exited: '+row['component'])


def save_mapping(ros, relation, folder, session_id, observed, *, supervisor):
    """Actual SLAM Toolbox services; output success also requires valid files."""
    from .artifacts.manager import ArtifactManager
    from .artifacts.export import save_map_image
    if observed.get('status')!='MAP_OBSERVED':
        raise ControlError(FailureCode.READINESS_FAILED,'INPUT_NOT_READY: save requires observed map/TF/odom')
    folder=Path(folder);prefix=folder/'mapping'/'map';prefix.parent.mkdir(mode=0o700)
    # Run the same native export path as V2 auto/save while SLAM keeps spinning.
    # Its SaveMap callback blocks its executor around a separate CLI with a
    # fixed two-second subscription timeout (shorter than our five-second map).
    save_map_image(supervisor,prefix,ros)
    calls=[('/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph',{'filename':str(prefix)})]
    responses=[]
    for endpoint,typ,fields in calls:
        check=ros.get_service(typ).Response.RESULT_SUCCESS
        ros.service_allowlist.add((endpoint,typ))
        response=ros.call(endpoint,typ,fields);responses.append({'endpoint':endpoint,'response':response})
        if response.get('result')!=check:raise ControlError(FailureCode.ARTIFACT_INVALID,'Mapping service rejected: '+endpoint)
    yaml_path=prefix.with_suffix('.yaml')
    if not yaml_path.is_file():raise ControlError(FailureCode.ARTIFACT_INVALID,'Map saver returned success without map YAML')
    meta=yaml.safe_load(yaml_path.read_text());image=(yaml_path.parent/meta['image']).resolve()
    if not image.is_relative_to(prefix.parent) or not image.is_file() or image.stat().st_size==0:
        raise ControlError(FailureCode.ARTIFACT_INVALID,'Map image missing or outside session')
    files=[yaml_path,image,prefix.with_suffix('.posegraph'),prefix.with_suffix('.data')]
    if any(not p.is_file() or p.stat().st_size==0 for p in files):
        raise ControlError(FailureCode.ARTIFACT_INVALID,'Incomplete map/posegraph output set')
    evidence={'session_id':session_id,'producer':'slam_toolbox','frame_id':observed['frame'],
        'observation':observed,'outputs':{str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        'observation_kind':'ISOLATED_SYNTHETIC_INPUT' if relation.get('fixture_inputs') else 'REAL_OBSERVATION'}
    proof=folder/'map-source-evidence.json';atomic_json(proof,evidence)
    manager=ArtifactManager(folder,session_id,relation['mode'])
    for p in files:
        item=manager.register('posegraph' if p.suffix in ('.data','.posegraph') else 'map',p,'slam_toolbox',
            frame_id=observed['frame'],frame_proof='observed_map',frame_evidence=proof,
            source_artifacts=(str(proof),),source_session_id=session_id,observation_kind=evidence['observation_kind'])
        if not item.valid:raise ControlError(FailureCode.ARTIFACT_INVALID,str(item.issues))
    return {'responses':responses,'posegraph_prefix':str(prefix),'artifacts':[asdict(a) for a in manager.artifacts],
        'evidence':str(proof),'physical_acceptance':'NOT_TESTED'}


def observe_inputs(ros,relation,supervisor):
    from .environment import process_sources
    p=relation['base_parameters'];fresh=relation['freshness']
    specs={p['odom_topic']:('nav_msgs/msg/Odometry','odom'),p['imu_topic']:('sensor_msgs/msg/Imu','imu'),
        '/scan':('sensor_msgs/msg/LaserScan','scan'),'/odom':('nav_msgs/msg/Odometry','odom')}
    measured=ros.observe({k:v[0] for k,v in specs.items()},1.)
    reasons=[]
    for topic,metric in measured.items():
        value=metric.pop('message') or {};limit=fresh[specs[topic][1]]
        metric['frame_id']=value.get('header',{}).get('frame_id','UNKNOWN')
        metric['freshness_limit']=limit
        endpoints=ros.node.get_publishers_info_by_topic(topic)
        metric['sources']=[{'node':ep.node_namespace.rstrip('/')+'/'+ep.node_name,'gid':bytes(ep.endpoint_gid).hex(),
            'type':ep.topic_type,'qos':{'reliability':ep.qos_profile.reliability.name,'durability':ep.qos_profile.durability.name}} for ep in endpoints]
        if metric['samples']<2:reasons.append('INPUT_NOT_READY:'+topic)
        if metric['age_sec'] is None or metric['age_sec']>=limit:reasons.append('STALE_RECEIVE:'+topic)
        if metric['header_age_at_end_sec'] is None or not 0<=metric['header_age_at_end_sec']<limit or metric['duplicate_or_reversed_headers']:
            reasons.append('STALE_SOURCE_DATA:'+topic)
        metric['source_binding']=source_binding(ros,relation,supervisor,topic,metric)
        if not metric['source_binding']['verified']:reasons.append('SOURCE_NOT_VERIFIED:'+topic)
        if topic=='/scan' and not any(__import__('math').isfinite(v) and value.get('range_min',0)<=v<=value.get('range_max',0) for v in value.get('ranges',[])):
            reasons.append('INVALID_SCAN_DATA')
    edges=[(p['odom_frame'],relation['ekf_parameters']['base_link_frame']),
        (relation['ekf_parameters']['base_link_frame'],p['base_frame']),(p['base_frame'],measured['/scan']['frame_id'])]
    tf=ros.tf_available(edges)
    if not all(tf.values()):reasons.append('TF_NOT_AVAILABLE')
    check_processes(supervisor)
    return {'status':'READY' if not reasons else 'NOT_READY','reasons':reasons,'topics':measured,'tf':tf,
        'source_processes':process_sources(),'owned_processes':supervisor.manifest(),
        'parameters':{'base':p,'ekf':relation['ekf_parameters']},'parameter_sources':relation['sources'],
        'evidence_class':'ROS_ISOLATED' if relation['backend']=='isolated_real_components' else 'REAL_NONMOTION',
        'fake_data_used':relation.get('fixture_inputs',False),'physical_accuracy':'NOT_TESTED'}


def observe_rtabmap(ros,relation,resolved,supervisor):
    """Observe original RTAB RGBD subscriptions/parameters; no substitute camera."""
    from .navigation_runtime import verify_parameters
    verified=verify_parameters(ros,resolved)
    node=next(iter(resolved['nodes'].values()))
    types={'rgb/image':'sensor_msgs/msg/Image','depth/image':'sensor_msgs/msg/Image',
        'rgb/camera_info':'sensor_msgs/msg/CameraInfo','scan':'sensor_msgs/msg/LaserScan','odom':'nav_msgs/msg/Odometry'}
    topics={target:types[source] for source,target in node['remappings'] if source in types}
    observations=ros.observe(topics,relation['observation_seconds'])
    reasons=[];frames=[]
    for topic,metric in observations.items():
        msg=metric.pop('message') or {}
        metric['frame']=msg.get('header',{}).get('frame_id','UNKNOWN')
        if metric['samples']==0:reasons.append('INPUT_NOT_READY:'+topic)
        if metric['duplicate_or_reversed_headers']:reasons.append('STALE_SOURCE_DATA:'+topic)
        if metric['frame']!='UNKNOWN':frames.append((node['parameters']['frame_id'],metric['frame']))
        metric['sources']=[{'node':ep.node_namespace.rstrip('/')+'/'+ep.node_name,'gid':bytes(ep.endpoint_gid).hex()} for ep in ros.node.get_publishers_info_by_topic(topic)]
        if len(metric['sources'])!=1 or metric['publisher_gids']!=[metric['sources'][0]['gid']]:reasons.append('SOURCE_NOT_VERIFIED:'+topic)
    tf=ros.tf_available(frames) if frames else {}
    if not tf or not all(tf.values()):reasons.append('TF_NOT_AVAILABLE')
    # Current source has no RGBD freshness acceptance contract. Observed data
    # cannot be promoted to trusted mapping input by inventing one here.
    reasons.append('RGBD_FRESHNESS_CONTRACT_UNRESOLVED')
    check_processes(supervisor)
    return {'status':'INPUT_NOT_READY','reasons':reasons,'topics':observations,'tf':tf,
        'parameters':verified,'database_path':node['parameters']['database_path'],
        'database_export':'BLOCKED_INPUT_AND_FRAME_PROOF','fake_data_used':relation['fixture_inputs'],
        'evidence_class':'ROS_ISOLATED','producer':'rtabmap_slam/rtabmap'}


def source_binding(ros,relation,supervisor,topic,metric):
    """Actual message GID, or a closed test namespace with a proven sole owner.

    The latter is not permitted for real observation. Missing RMW metadata is
    retained as missing, never copied from the graph into message evidence.
    """
    import os
    endpoints=ros.node.get_publishers_info_by_topic(topic)
    result={'verified':False,'message_gids':metric['publisher_gids'],'method':'NOT_VERIFIED'}
    if len(endpoints)!=1 or not metric['samples']:return result
    endpoint=endpoints[0];gid=bytes(endpoint.endpoint_gid).hex()
    if metric['publisher_gids']==[gid]:
        return dict(result,verified=True,method='MESSAGE_GID')
    if metric['publisher_gids'] or relation['backend']!='isolated_real_components':return result
    if metric['endpoint_gids_before']!=[gid]:return result
    from washbot_debug_tests.stack_preparation import assert_isolation
    from .supervisor.ownership import inspect_pid
    assert_isolation()
    node=endpoint.node_name;name=endpoint.node_namespace.rstrip('/')+'/'+node
    if ros.graph()['nodes'].count(name)!=1:return result
    matches=[]
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            args=[a.decode() for a in (proc/'cmdline').read_bytes().split(b'\0') if a]
            if not args or any(Path(a).name=='ros2' for a in args[:2]):continue
            pid=int(proc.name);pgid=os.getpgid(pid)
            owners=[r for r in supervisor.records.values() if r.pgid==pgid and supervisor.owns(r)]
            if len(owners)!=1:continue
            fixture=(node=='v2_core_sensor_fixture' and owners[0].component=='test_sensor_inputs' and pid==owners[0].pid)
            if not fixture and not any(a=='__node:='+node or Path(a).name==node for a in args):continue
            if (proc/'ns/net').stat().st_ino!=Path('/proc/self/ns/net').stat().st_ino:continue
            identity=inspect_pid(pid)
            if identity:matches.append({'identity':identity.__dict__,'argv':args,'component':owners[0].component})
        except (OSError,ValueError,UnicodeError):continue
    return dict(result,verified=len(matches)==1,method='EXCLUSIVE_ISOLATED_GRAPH' if len(matches)==1 else 'OWNER_NOT_VERIFIED',
        node=name,endpoint_gid=gid,processes=matches,scope='ROS_ISOLATED_ONLY; message publisher GID unavailable')
