"""OAK measurement/candidate review. Never changes camera/TF/URDF configuration."""
from dataclasses import asdict
import hashlib
import json
import os
import sys
from pathlib import Path
from .model import CommandPlan,PlanStep,ControlError,FailureCode
from .session.runner import SessionRunner
from .storage import atomic_json
from .native_geometry import geometry_options


CAMERA_TOPICS={
    '/washbot/camera/color/image_raw':'sensor_msgs/msg/Image',
    '/washbot/camera/aligned_depth_to_color/image_raw':'sensor_msgs/msg/Image',
    '/washbot/camera/color/camera_info':'sensor_msgs/msg/CameraInfo',
}


def ensure_camera(supervisor, root, ros):
    """Open the current OAK driver only when its required outputs have no provider."""
    from ament_index_python.packages import get_package_prefix
    providers={topic:ros.node.get_publishers_info_by_topic(topic) for topic in CAMERA_TOPICS}
    if any(providers.values()):
        if any(len(rows)!=1 or rows[0].node_name!='oak_usb2_rgbd' for rows in providers.values()):
            raise ControlError(FailureCode.DEPENDENCY_MISSING,'相机输出缺失或存在多个来源')
        return
    devices=[p for p in Path('/sys/bus/usb/devices').glob('*')
             if (p/'idVendor').is_file() and (p/'idVendor').read_text().strip()=='03e7']
    if len(devices)!=1:
        raise ControlError(FailureCode.DEPENDENCY_MISSING,'相机未检测到' if not devices else '检测到多台 OAK，相机来源不明确')
    prefix=Path(get_package_prefix('washbot_sight')).resolve()
    if not prefix.is_relative_to(Path(root)/'install_v2'):
        raise ValueError('相机未从候选安装加载')
    config=Path(root)/'src/washbot_sight/config/oak_usb2_rgbd.yaml'
    installed=prefix/'share/washbot_sight/config/oak_usb2_rgbd.yaml'
    if config.read_bytes()!=installed.read_bytes():
        raise ValueError('相机配置与候选安装不一致')
    # The field DepthAI compatibility code and geometry remain unchanged.
    import importlib.util
    loaded=Path(importlib.util.find_spec('washbot_sight.geometry.oak_usb2_rgbd_node').origin)
    source=Path(root)/'src/washbot_sight/washbot_sight/geometry/oak_usb2_rgbd_node.py'
    if source.read_bytes()!=loaded.read_bytes():
        raise ValueError('相机驱动与候选安装不一致')
    command=[str(prefix/'lib/washbot_sight/oak_usb2_rgbd_node'),
             '--ros-args','-r','__node:=oak_usb2_rgbd','--params-file',str(installed)]
    supervisor.start('camera',command,os.environ.copy(),shutdown_timeout=15.)


def plan_measurement(registry,arguments=()):
    options=geometry_options('32.8',list(arguments),{})
    relation={'options':options,'phase':'MEASUREMENT','calibration_applied':False}
    return CommandPlan('32.8','32.8','calibration','native_v2',False,
        (PlanStep('measure_mount',details=relation),),runtime_supported=True,static_contract=relation)


def measure(store,registry,arguments=(),*,start_camera=True):
    plan=plan_measurement(registry,arguments)
    session=store.create(plan,registry.resolve('camera'),registry.root,plan.static_contract)
    folder=store.directory/session.session_id
    def workload(supervisor):
        if start_camera:
            from .readiness.ros import RosAdapter
            with RosAdapter(read_only=True,service_allowlist=set(),timeout=3) as ros:
                ros.spin(.5)
                ensure_camera(supervisor,registry.root,ros)
        command=[sys.executable,'-m','washbot_debug_control.native_geometry',str(registry.root),'32.8',
                 json.dumps(plan.static_contract['options']),str(folder/'geometry-result.json')]
        supervisor.start('measurement',command,os.environ.copy())
        rc=supervisor.wait('measurement')
        report=json.loads((folder/'geometry-result.json').read_text())
        if rc or report['status']!='ESTIMATE_ONLY':
            raise ControlError(FailureCode.READINESS_FAILED,report.get('error','相机测量失败'))
        candidate={'phase':'CALIBRATION_CANDIDATE','source_session':session.session_id,
            'measurement_sha256':hashlib.sha256((folder/'geometry-result.json').read_bytes()).hexdigest(),
            'estimate':report['estimate'],'unresolved':['full translation','yaw','measurement source confirmation'],
            'user_confirmation':'NOT_CONFIRMED','applied':False}
        atomic_json(folder/'calibration-candidate.json',candidate)
        from .artifacts.manager import ArtifactManager
        manager=ArtifactManager(folder,session.session_id,'camera')
        for output in report['outputs']:
            session.artifacts.append(asdict(manager.register('report',Path(output['path']),'ground_plane_mount_calib')))
        session.artifacts.append(asdict(manager.register('calibration',folder/'calibration-candidate.json',
            'ground_plane_mount_calib',source_artifacts=(str(folder/'geometry-result.json'),))))
    return SessionRunner(store).execute(plan,registry.resolve('camera'),registry.root,plan.static_contract,
        [],[],workload=workload,expected_exits=('measurement',),session=session)


def confirm_candidate(store,session_id,confirmation):
    if confirmation!='CONFIRM':raise ValueError('需要明确确认测量候选')
    folder=(store.directory/session_id).resolve()
    if folder.parent!=store.directory.resolve():raise ValueError('Invalid session')
    path=folder/'calibration-candidate.json';candidate=json.loads(path.read_text())
    report=folder/'geometry-result.json'
    if hashlib.sha256(report.read_bytes()).hexdigest()!=candidate['measurement_sha256']:
        raise ValueError('Measurement changed after candidate creation')
    # Record approval separately so registered candidate hashes remain valid.
    receipt={'candidate_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
        'user_confirmation':'CONFIRMED_CANDIDATE_ONLY','applied':False,
        'reason':'Ground estimate does not determine full camera extrinsics'}
    atomic_json(folder/'candidate-confirmation.json',receipt)
    return receipt
