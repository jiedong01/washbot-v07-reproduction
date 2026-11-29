"""OAK photo acquisition through the shared camera lifecycle."""
from pathlib import Path
import hashlib
import json
import os
import sys
import yaml
from .inputs import InputResolver
from .model import CommandPlan, ControlError, FailureCode, PlanStep
from .profiles.loader import config_directory
from .environment import EnvironmentPlan
from .session.runner import SessionRunner
from .storage import atomic_json

INPUTS=[{'name':'capture_keys','type':'STRING','required':False,'default':'',
         'source':'R=RGB, P=point cloud, C=paired, V=depth, Q=exit; empty uses foreground TTY'},
        {'name':'start_camera','type':'BOOLEAN','default':False,'source':'Explicitly start reviewed OAK component only'},
        {'name':'motion','type':'BOOLEAN','default':False,'source':'Real motion is not authorized in this delivery session'}]


def plan_photo(registry,inputs=None,prompt=None):
    values=InputResolver(INPUTS).resolve(inputs,prompt=prompt,partial=False).plain()
    keys=values['capture_keys'].lower()
    if values['motion']:
        raise ControlError(FailureCode.SAFETY_NOT_READY,'相机采集未授权运动；不会发送运动许可')
    if keys and (not keys.endswith('q') or any(k not in 'rpcvq' for k in keys)):
        raise ValueError('capture_keys must contain only R/P/C/V and end in Q')
    if len(keys)>100:raise ValueError('Capture request exceeds finite session limit')
    relation={'mode':'camera','inputs':values,'fake_data_used':False,'motion_authorization':'NOT_GRANTED',
              'argv':['/usr/bin/python3',str(registry.root/'scripts/photo_capture_mode.py'),
                      '--output-root','{session}/captures'],
              'source_manifest':str(config_directory()/'field_baseline.json'),
              'retention':'FINITE_FOREGROUND_SESSION; external camera processes read-only',
              'legacy_shell_executed':False}
    relation['argv'].append('--no-camera')  # Camera lifetime belongs to Supervisor.
    if keys:relation['argv']+=['--test-keys',keys]
    return CommandPlan('camera','camera','calibration','native_v2',False,
        (PlanStep('field_photo',details=relation),),('ros_graph',),EnvironmentPlan.build(registry.root,'camera').to_dict(),
        parity='FIELD_COMPONENT_REUSED; motion path not migrated',runtime_supported=True,static_contract=relation)


def execute_photo(store,registry,plan):
    relation=plan.static_contract
    expected=plan_photo(registry,relation['inputs'])
    if relation!=expected.static_contract or plan.motion_capable or plan.resolved_mode!='camera':
        raise ControlError(FailureCode.CONFIG_ERROR,'Photo execution contract changed after planning')
    reviewed=json.loads((config_directory()/'field_baseline.json').read_text())
    sources={}
    names=['scripts/photo_capture_mode.py','scripts/photo_capture/__init__.py','scripts/photo_capture/storage.py']
    if relation['inputs']['start_camera']:
        names+=['src/washbot_sight/config/oak_usb2_rgbd.yaml','src/washbot_sight/washbot_sight/geometry/oak_usb2_rgbd_node.py']
    for name in names:
        path=registry.root/name
        if not path.is_file():raise ControlError(FailureCode.DEPENDENCY_MISSING,'Field component missing: '+name)
        sha=hashlib.sha256(path.read_bytes()).hexdigest()
        if sha!=reviewed['files'].get(name):raise ValueError('Unreviewed photo source change: '+name)
        sources[name]=sha
    if not relation['inputs']['capture_keys'] and not sys.stdin.isatty():
        raise ValueError('相机采集需要交互终端或明确的有限采集按键')
    camera_device = None
    if relation['inputs']['start_camera']:
        candidates=[]
        for device in Path('/sys/bus/usb/devices').glob('*'):
            vendor=device/'idVendor'
            if vendor.is_file() and vendor.read_text().strip()=='03e7':
                candidates.append(device)
        if len(candidates)!=1:
            raise ValueError('Expected exactly one reviewed OAK USB device, found '+str(len(candidates)))
        device=candidates[0]
        bus=int((device/'busnum').read_text());number=int((device/'devnum').read_text())
        path=Path(f'/dev/bus/usb/{bus:03d}/{number:03d}')
        camera_device={'usb_device':str(path),'sysfs':str(device.resolve()),
                       'ownership':'resolved by shared camera adapter'}
    session=store.create(plan,registry.resolve('camera'),registry.root,relation)
    folder=store.directory/session.session_id
    result={'execution':relation,'source_sha256':sources,'camera_device':camera_device,'physical_stop':'NOT_TESTED','motion_authorization':'NOT_GRANTED'}
    def workload(supervisor):
        if relation['inputs']['start_camera']:
            from .camera import ensure_camera
            from .readiness.ros import RosAdapter
            with RosAdapter(read_only=True,service_allowlist=set(),timeout=3) as ros:
                ros.spin(.5)
                ensure_camera(supervisor,registry.root,ros)
        argv=[a.replace('{session}',str(folder)) for a in relation['argv']]
        env=os.environ.copy();env['WS_DIR']=str(registry.root)
        supervisor.start('photo',argv,env,interactive=not relation['inputs']['capture_keys'])
        result['actual_argv']=argv
        rc=supervisor.wait('photo');result['exit_code']=rc
        summaries=list((folder/'captures').glob('*/session_summary.yaml'))
        if rc or len(summaries)!=1:raise ControlError(FailureCode.READINESS_FAILED,'Photo component failed or summary missing')
        report=yaml.safe_load(summaries[0].read_text());result['photo_report']=report
        if report.get('failed_captures'):raise ControlError(FailureCode.READINESS_FAILED,'Photo capture failed: '+str(report['failed_captures']))
        paths=[Path(p) for v in report['files'].values() for p in v]
        if any(not p.resolve().is_relative_to(folder.resolve()) for p in paths):raise ValueError('Photo artifact escaped session')
        result['artifacts']=[{'path':str(p),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()} for p in paths]
        result['capture_status']='SAVED' if paths else 'NO_CAPTURE_REQUESTED'
        atomic_json(folder/'photo-result.json',result)
    session=SessionRunner(store).execute(plan,registry.resolve('camera'),registry.root,relation,[],[],workload=workload,expected_exits=('photo',),session=session)
    result['session']=session.to_dict();atomic_json(folder/'photo-result.json',result)
    return session
