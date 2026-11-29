"""Finite RTAB session using the existing launch, owner and artifact store."""
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import signal
import time
from .model import CommandPlan,ControlError,FailureCode
from .session.runner import SessionRunner
from .storage import atomic_json


def validate_database(path):
    path=Path(path)
    if path.is_symlink() or not path.is_file():raise ValueError('RTAB 数据库不存在')
    with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as database:
        if database.execute('PRAGMA quick_check').fetchone()!=('ok',):raise ValueError('RTAB 数据库校验失败')
        names={r[0] for r in database.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if not {'Node','Data','Admin'}<=names:raise ValueError('不是受支持的 RTAB 数据库')
        count=database.execute('SELECT count(*) FROM Node WHERE id>0').fetchone()[0]
        if not count:raise ValueError('RTAB 尚未保存任何观测节点；不能保存空地图')
    return {'nodes':count,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),'frame':'UNKNOWN'}


def save_database(store,session_id):
    folder=(store.directory/session_id).resolve()
    if folder.parent!=store.directory.resolve():raise ValueError('Invalid mapping session')
    state=json.loads((folder/'session.json').read_text())
    if state['requested_mode']!='rtab' or state['state']!='CLEANED' or state.get('result')!='COMPLETED':
        raise ValueError('数据库需在所属 RTAB 进程正常收尾后保存；不复制正在写入的数据库')
    writers=[row for row in state.get('processes',[]) if row.get('component')=='rtabmap']
    if (len(writers)!=1 or not writers[0].get('started_by_session')
            or writers[0].get('session_id')!=session_id
            or writers[0].get('state') not in ('stopped','exited')
            or writers[0].get('exit_code')!=0
            or 'shutdown_signals' not in writers[0]
            or any(value!=signal.SIGINT for value in writers[0]['shutdown_signals'])):
        raise ValueError('RTAB 数据库写入进程未证明正常退出；不将强制终止结果作为成功地图')
    source=folder/'rtab_test.db';details=validate_database(source)
    mapping=json.loads((folder/'rtab-session.json').read_text())
    manifest={'session_id':session_id,'producer':'rtabmap_slam/rtabmap','source_mode':'rtab',
        'source_frame':mapping.get('map_frame','UNKNOWN'),'created_at':state['end_time'],'sha256':details['sha256'],
        'parent_artifact':None,'validation_status':'DATABASE_INTEGRITY_VERIFIED',
        'observation_nodes':details['nodes'],'source':str(source),
        'physical_accuracy':'NOT_TESTED','fake_data_used':False,
        'mapping_configuration':mapping.get('configuration_sources',{}),
        'p6_readiness':mapping.get('p6_final',mapping.get('p6_readiness',{}))}
    atomic_json(folder/'rtab-artifact.json',manifest)
    return manifest


def start_inputs(supervisor,registry,ros,folder,*,start_driver=None,start_description=None):
    """Own missing providers; existing sensor/TF providers are never terminated."""
    from .manual_p6_driver import ensure_p6_driver, ros_namespace
    if ros_namespace():raise ValueError('菜单 4 当前要求根 ROS 命名空间')
    from .manual_p6_web_entry import open_p6_manual_config
    from .camera import ensure_camera
    from .environment import robot_state_command
    if start_driver is not None:start_driver(supervisor,registry.root)
    else:ensure_p6_driver(supervisor,registry.root,open_p6_manual_config(registry.root))
    ensure_camera(supervisor,registry.root,ros)
    names=[name for name,_ in ros.node.get_node_names_and_namespaces()]
    if names.count('robot_state_publisher')>1 or names.count('ekf_filter_node')>1:
        raise ValueError('TF 或 EKF 存在重复发布者，无法建图')
    if 'robot_state_publisher' not in names:
        if start_description is not None:start_description(supervisor)
        else:
            command,_=robot_state_command(registry.root,folder)
            supervisor.start('robot_description',command,os.environ.copy())
    scan=ros.node.get_publishers_info_by_topic('/scan')
    if len(scan)>1:raise ValueError('雷达存在多个数据来源，无法建图')
    if not scan:
        serial=os.environ.get('C1_SERIAL_PORT','/dev/ttyUSB0')
        if not Path(serial).exists():
            raise ControlError(FailureCode.DEPENDENCY_MISSING,'雷达未连接')
        supervisor.start('lidar',['ros2','launch','washbot_bringup','sllidar_c1_arrow_fov.launch.py',
                                  'serial_port:='+serial],os.environ.copy())
    odom=ros.node.get_publishers_info_by_topic('/odom')
    if len(odom)>1:raise ValueError('里程计存在多个数据来源，无法建图')
    if not odom:
        # P6 mapping inputs provide checked covariance and EKF. RTAB is the only
        # mapping engine; no SLAM Toolbox, coordinator, camera or Nav2 is added.
        supervisor.start('mapping_support',['ros2','launch','washbot_bringup','washbot_mapping.launch.py',
            'protocol_profile:=6.0-rc1',
            'enable_odom_trust:=false','start_lidar:=false',
            'start_robot_state_publisher:=false','start_ekf:=true',
            'start_slam:=false','use_sim_time:=false','rviz:=false'],os.environ.copy())



def wait_for_mapping_clock(timeout=30.0):
    # This Humble image sometimes boots at 2000-01-01 before wall-clock correction.
    # Keep session names, camera frames and TF on the same timeline from the start.
    earliest = 1_640_995_200  # 2022-01-01 UTC, the year of this Ubuntu release.
    if time.time() >= earliest:
        return
    print('机器人系统日期异常，正在等待校时后启动建图（最多 30 秒）', flush=True)
    deadline = time.monotonic() + timeout
    while time.time() < earliest:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise ControlError(FailureCode.READINESS_FAILED,
                               '机器人系统日期仍异常。请在 washbot 上用 timedatectl 核对日期，校准后重新开始建图')
        time.sleep(min(.25, remaining))


def run_mapping(store,registry,*,choose=input,stationary_seconds=None):
    """Start the actual RTAB inputs and retain their owner until mapping stops."""
    if stationary_seconds is not None and not 10.<=stationary_seconds<=120.:
        raise ValueError('静止观测时长必须为 10 至 120 秒')
    wait_for_mapping_clock()
    from .navigation_runtime import resolve_launch,verify_parameters
    from .readiness.ros import RosAdapter
    from .supervisor.ownership import inspect_pid
    from .environment import process_sources
    argv=['ros2','launch','washbot_mapping','rtabmap_mapping.launch.py',
          'use_sim_time:=false','database_path:={session}/rtab_test.db',
          'odom_topic:=/odom','frame_id:=base_footprint','approx_sync:=true','scan_qos:=2']
    plan=CommandPlan('rtab','rtab','mapping','native_v2',False,(),runtime_supported=True)
    session=store.create(plan,registry.resolve('rtab'),registry.root,{'argv':argv})
    folder=store.directory/session.session_id;result={'fake_data_used':False,'motion_authorization':'NOT_GRANTED'}
    command=[a.replace('{session}',str(folder)) for a in argv]
    def workload(supervisor):
        from ament_index_python.packages import get_package_prefix
        candidate=registry.root/'install_v2'
        prefix=Path(get_package_prefix('washbot_mapping')).resolve()
        for relative in ('launch/rtabmap_mapping.launch.py','config/rtabmap_mapping.yaml'):
            source=registry.root/'src/washbot_mapping'/relative
            installed=prefix/'share/washbot_mapping'/relative
            if not prefix.is_relative_to(candidate) or source.read_bytes()!=installed.read_bytes():
                raise ValueError('RTAB 源码与候选安装不一致')
        resolved=resolve_launch(registry.root,command,folder,launch_file='rtabmap_mapping.launch.py',packages=('rtabmap_slam',))
        node=next(iter(resolved['nodes'].values()))
        types={'rgb/image':'sensor_msgs/msg/Image','depth/image':'sensor_msgs/msg/Image',
               'rgb/camera_info':'sensor_msgs/msg/CameraInfo','scan':'sensor_msgs/msg/LaserScan','odom':'nav_msgs/msg/Odometry'}
        topics={target:types[name] for name,target in node['remappings'] if name in types}
        with RosAdapter(read_only=True,service_allowlist=set(),timeout=3) as ros:
            ros.spin(.3)
            if any(n=='rtabmap' for n,_ in ros.node.get_node_names_and_namespaces()):raise ValueError('RTAB-Map 已有外部实例；不会重复启动或接管')
            from .mapping_p6 import MappingHealth, verify_install
            verify_install(registry.root)
            start_inputs(supervisor,registry,ros,folder)
            health=MappingHealth(ros,supervisor)
            try:
                try:
                    health.verify_runtime(registry.root)
                    health.wait_ready(30.)
                    health.require_idle()
                finally:
                    result['p6_readiness']=health.evidence()
                    atomic_json(folder/'rtab-session.json',result)
                unknown=set(topics)-set(health.topics)
                if unknown:raise ValueError('RTAB 输入未纳入健康监测: '+str(sorted(unknown)))
                measured=health.evidence()
                result['input_observations']={topic:{'rate_hz':measured['rates_hz'].get(topic),
                    'age_sec':measured['observation_ages_s'].get(topic),
                    'frame_id':health.samples[topic][0].header.frame_id} for topic in topics}
                frames=[(node['parameters']['frame_id'],health.samples[topic][0].header.frame_id) for topic in topics]
                result['tf']=ros.tf_available(frames)
                if not all(result['tf'].values()):raise ControlError(FailureCode.READINESS_FAILED,'TF 不可用，无法建图')
                # Retain identities as observations. Never turn graph names into ownership.
                result['external_sources']=process_sources()
                for source in result['external_sources']:
                    if source.get('identity') and source['pid'] not in {r.pid for r in supervisor.records.values()}:
                        identity=inspect_pid(source['pid'])
                        if identity:supervisor.reuse('external_'+str(source['pid']),identity,read_only=True)
                supervisor.start('rtabmap',command,os.environ.copy(),shutdown_timeout=30.)
                deadline=time.monotonic()+20.  # original wait_for_rtabmap_node 20; startup only
                while not any(n=='rtabmap' for n,_ in ros.node.get_node_names_and_namespaces()):
                    if supervisor.poll('rtabmap') is not None:raise ValueError('RTAB-Map 启动失败')
                    if time.monotonic()>=deadline:raise TimeoutError('RTAB-Map 启动超时')
                    ros.spin(.1)
                result['parameters']=verify_parameters(ros,resolved)
                from .environment import source_record
                result['configuration_sources']={str(p.relative_to(registry.root)):source_record(p) for p in (
                    registry.root/'src/washbot_description/urdf/washbot_navigation.urdf.xacro',
                    registry.root/'src/washbot_mapping/config/ekf_localization_p6.yaml',
                    registry.root/'src/washbot_mapping/config/p6_mapping_inputs.yaml',
                    registry.root/'src/washbot_mapping/config/rtabmap_mapping.yaml')}
                atomic_json(folder/'rtab-session.json',result)
                health.require_rtab=True
                health.wait_rtab(30.)
                result['map_frame']=node['parameters']['map_frame_id']
                stationary_end=None if stationary_seconds is None else time.monotonic()+stationary_seconds
                while True:
                    health.check()
                    if supervisor.poll('rtabmap') is not None:raise ValueError('RTAB-Map 异常退出')
                    prompt='1. 手动驾驶  2. 保存并停止建图  0. 停止建图\n> '
                    if stationary_end is not None:
                        health.require_stopped()
                        if time.monotonic()<stationary_end:
                            time.sleep(.05)
                            continue
                        selection='2'
                    elif choose is input:
                        import select,sys
                        print(prompt,end='',flush=True)
                        # Service incoming observations while waiting for terminal input.
                        while not select.select([sys.stdin], [], [], 0)[0]:
                            ros.spin(.05)
                            health.check()
                            if supervisor.poll('rtabmap') is not None:raise ValueError('RTAB-Map 异常退出')
                        selection=sys.stdin.readline()
                        if not selection:raise KeyboardInterrupt('控制终端断开')
                        selection=selection.strip()
                    else:selection=choose(prompt).strip()
                    if selection=='1':
                        from .workflows import manual_drive
                        outcome=manual_drive(store,registry,mapping_health=health.check_during_manual_drive,
                                             mapping_prepare=health.prepare_manual,
                                             mapping_open_ready=health.manual_open_ready,
                                             mapping_spin=ros.spin)
                        if outcome.failure_reason:raise ControlError(FailureCode.SAFETY_NOT_READY,str(outcome.failure_reason['reason']))
                        health.wait_ready(2., released_after=time.monotonic())
                        print('[完成] 手动驾驶结束')
                    elif selection in ('2','0'):
                        result['p6_final']=health.evidence()
                        result['save_requested']=selection=='2'
                        break
                    else:print('[失败] 请输入 1、2 或 0')
            finally:
                result['p6_final']=health.evidence()
                atomic_json(folder/'rtab-session.json',result)
    session=SessionRunner(store).execute(plan,registry.resolve('rtab'),registry.root,{'argv':command},[],[],
        workload=workload,session=session)
    result['session']=session.to_dict();atomic_json(folder/'rtab-session.json',result)
    if session.result=='COMPLETED' and result.get('save_requested'):
        result['artifact']=save_database(store,session.session_id)
        exported=export_database(store,registry,session.session_id)
        result['export_session']=exported.to_dict()
        if exported.result!='COMPLETED':raise ControlError(FailureCode.ARTIFACT_INVALID,str(exported.failure_reason))
    return result


def export_database(store,registry,session_id):
    """Reuse the unchanged project exporter after its database writer is gone."""
    from .artifacts.manager import ArtifactManager
    from .model import PlanStep
    manifest=save_database(store,session_id)
    tool=registry.root/'src/washbot_mapping/tools/export_rtabmap_cloud.sh'
    frozen=json.loads((registry.root/'tools/debug_control_plane_baseline/frozen_surface_sha256.json').read_text())['files']
    relative=str(tool.relative_to(registry.root))
    if hashlib.sha256(tool.read_bytes()).hexdigest()!=frozen[relative]:raise ValueError('RTAB exporter source changed')
    plan=CommandPlan('rtab','rtab','mapping','native_v2',False,(),runtime_supported=True)
    session=store.create(plan,registry.resolve('rtab'),registry.root,{'database':manifest,'exporter':str(tool)})
    folder=store.directory/session.session_id;manager=ArtifactManager(folder,session.session_id,'rtab')
    def workload(supervisor):
        if hashlib.sha256(Path(manifest['source']).read_bytes()).hexdigest()!=manifest['sha256']:
            raise ValueError('RTAB database changed after shutdown')
        # The exporter owns its existing geometry/noise settings. No re-copy of
        # those parameters into V2 and no dependence on the old control script.
        supervisor.start('rtab_export',['bash',str(tool),manifest['source'],str(folder/'exports'),'rtab_cloud'],os.environ.copy())
        if supervisor.wait('rtab_export')!=0:raise ValueError('RTAB 点云导出失败')
        outputs=list((folder/'exports').glob('*.ply'))+list((folder/'exports').glob('*.pcd'))
        if not outputs:raise ValueError('RTAB exporter returned no cloud')
        for path in outputs:
            with path.open('rb') as handle:header=handle.read(4096)
            if not (header.startswith(b'ply\n') or b'POINTS ' in header):raise ValueError('Invalid exported point-cloud header')
            session.artifacts.append(asdict(manager.register('semantic_cloud',path,'rtabmap-export',
                source_artifacts=(manifest['source'],),source_session_id=session_id)))
        atomic_json(folder/'rtab-export.json',{'database':manifest,'outputs':session.artifacts,'frame':manifest['source_frame']})
    return SessionRunner(store).execute(plan,registry.resolve('rtab'),registry.root,{},[],[],
        workload=workload,expected_exits=('rtab_export',),session=session)
