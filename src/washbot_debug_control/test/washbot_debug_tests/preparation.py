"""Finite real preparation through the existing SessionRunner and Supervisor.

This entry is independent of mode execution. No authorization/actuator adapter
exists here. Unsupported starts fail before any process is created.
"""
from dataclasses import replace
import ast
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import yaml
from washbot_debug_control.model import ControlError, FailureCode, PlanStep
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.storage import atomic_json
from .workbay import MODES, REVIEWED, digest, reject


from washbot_debug_control.environment import source_record,parameters,process_sources

BASE_CONFIG_SOURCE = 'src/washbot_base_driver/config/base_driver_protocol5.yaml'





def task_publish_period(path):
    """Extract the existing task heartbeat period; never invent a safety lease."""
    tree = ast.parse(Path(path).read_text())
    calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call)
             and isinstance(node.func, ast.Attribute) and node.func.attr == 'create_timer'
             and len(node.args) >= 2 and isinstance(node.args[1], ast.Attribute)
             and node.args[1].attr == '_publish_state']
    if len(calls) != 1 or not isinstance(calls[0].args[0], ast.Constant):
        reject('Task publication period unresolved; live task preparation blocked')
    period = calls[0].args[0].value
    if isinstance(period, bool) or not isinstance(period, (int, float)) or not math.isfinite(period) or period <= 0:
        reject('Invalid task publication period')
    return float(period)




def compile_preparation(planner, mode, *, backend, serial=None, starts=(), seconds=5., interface=None):
    if backend != 'real_readonly' or mode not in MODES:
        reject('Explicit real_readonly backend and reviewed workbay profile required')
    if not math.isfinite(seconds) or not 1 <= seconds <= 15:
        reject('Observation window must be 1..15 seconds; it is not a task deadline')
    if len(set(starts)) != len(starts) or set(starts)-{'lidar', 'tf', 'ekf'}:
        reject('NOT_IMPLEMENTED: real component start outside reviewed lidar/tf/ekf set')
    raw = planner.registry.static_profiles[mode]
    if digest(raw) != REVIEWED[mode]:
        reject('Unreviewed profile relation')
    root = planner.registry.root
    if 'lidar' in starts and (not serial or not Path(serial).exists()):
        reject('Explicit existing lidar serial device required')
    inputs = {} if serial is None else {'serial': serial}
    original = planner.plan(mode, environment={}, inputs=inputs)
    if original.runtime_program is not None:
        reject('RuntimeProgram is forbidden for preparation')
    base_path = root/BASE_CONFIG_SOURCE
    base = parameters(base_path)
    geometry_path = root/'src/washbot_decision/config/vehicle_geometry_follow.yaml'
    geometry = parameters(geometry_path)
    ekf_path = root/'src/washbot_mapping/config/ekf_localization_imu.yaml'
    if base['protocol_version'] != '5.0' or base['transport'] != 'udp':
        reject('NOT_IMPLEMENTED: non-Protocol5 UDP preparation')
    if interface is None:
        route = subprocess.run(['ip', '-j', 'route', 'get', base['mcu_ip']], capture_output=True, text=True, check=True)
        rows = json.loads(route.stdout)
        if len(rows) != 1 or rows[0].get('prefsrc') != base['local_ip']:
            reject('MCU route/local address does not match reviewed configuration')
        interface = rows[0]['dev']
    if not interface or '/' in interface:
        reject('Invalid interface')
    task_source = root/'src/washbot_decision/washbot_decision/task_manager.py'
    decoder = root/'src/washbot_base_driver/tools/protocol5_spray_check.py'
    source_paths = [base_path, geometry_path, ekf_path, decoder, task_source,
                    root/'src/washbot_base_driver/src/base_driver_node.cpp',
                    root/'src/washbot_base_driver/src/protocol5_runtime.cpp',
                    root/'src/washbot_base_driver/include/washbot_base_driver/protocol5_runtime.hpp',
                    root/'src/washbot_bringup/launch/sllidar_c1_arrow_fov.launch.py',
                    root/'src/washbot_bringup/launch/washbot_mapping.launch.py',
                    root/'src/washbot_bringup/launch/washbot_navigation.launch.py',
                    root/'src/washbot_bringup/launch/washbot_workbay_mapping.launch.py',
                    root/'src/washbot_description/urdf/washbot_navigation.urdf.xacro']
    # Preserve the original freeze; accept only the exact reviewed field bytes.
    frozen = json.loads((root/'tools/debug_control_plane_baseline/frozen_surface_sha256.json').read_text())['files']
    field = json.loads((root/'src/washbot_debug_control/config/field_baseline.json').read_text())['files']
    for path in source_paths:
        rel = str(path.relative_to(root))
        expected = field.get(rel, frozen.get(rel))
        if rel not in frozen or hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            reject('Preparation source requires review: '+rel)
    source_argv = {s['component']: s['argv'] for s in original.static_contract['stages'] if s['operation'] == 'start_component'}
    commands = {
        'lidar': ['ros2', 'launch', 'washbot_bringup', 'sllidar_c1_arrow_fov.launch.py', 'serial_port:='+str(serial)],
        'tf': ['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', '--ros-args'],
        'odom_trust': ['ros2', 'run', 'washbot_mapping', 'odom_trust_scheduler', '--ros-args', '--params-file', str(root/'src/washbot_mapping/config/odom_trust_scheduler.yaml')],
        'ekf': ['ros2', 'run', 'robot_localization', 'ekf_node', '--ros-args', '-r', '__node:=ekf_filter_node', '--params-file', str(ekf_path), '-r', 'odometry/filtered:=/odom'],
    }
    execution = {'schema': 'washbot.real_preparation.v1', 'backend': backend, 'mode': mode,
                 'workspace': str(root), 'profile_sha256': REVIEWED[mode],
                 'typed_inputs': original.static_contract['inputs'], 'observation_seconds': seconds,
                 'requested_starts': list(starts), 'interface': interface,
                 'base_parameters': base, 'ekf_parameters': parameters(ekf_path),
                 'sources': [source_record(p) for p in source_paths], 'decoder': source_record(decoder),
                 'original_mode_argv': source_argv, 'preparation_argv': commands,
                 'freshness': {'base': base['state_timeout_ms']/1000., 'device': base['device_info_timeout_ms']/1000.,
                               'system': base['system_state_timeout_ms']/1000., 'imu': base['imu_stale_threshold_ms']/1000.,
                               'scan': geometry['geometry.scan_timeout'], 'odom': geometry['geometry.odom_timeout'],
                               'link': geometry['geometry.link_timeout'], 'task': task_publish_period(task_source)},
                 'task_observation_contract': {'source': source_record(task_source),
                     'period': 'create_timer(..., self._publish_state)',
                     'meaning': 'Expected observed heartbeat interval only; not task deadline or authorization lease'},
                 'deadlines': {'observation': 'User bounded diagnostic window; not task/lease/stop deadline',
                               'task': 'NOT_RESOLVED_AND_NOT_EXECUTABLE', 'authorization_lease': 'NOT_GRANTED',
                               'stop_confirmation': 'NOT_IMPLEMENTED_FOR_REAL_MOTION'},
                 'io_allowlist': ['subscribe', 'get_parameters', 'get_lifecycle_state', 'passive_packet_receive', 'reviewed_sensor_start', 'owned_cleanup'],
                 'base_runtime': {'cold_start_status':'BLOCKED_INITIALIZATION_SIDE_EFFECTS',
                     'candidate_argv':['ros2','run','washbot_base_driver','base_driver_node','--ros-args','--params-file',str(base_path)],
                     'source':source_record(root/'src/washbot_base_driver/src/base_driver_node.cpp'),
                     'startup_effects':['periodic control frame transmission','session/mode establishment'],
                     'teardown_effects':['QuickStop transmission'],
                     'reuse_policy':'EXTERNAL_READ_ONLY; verify PID birth/config, observed identity and effective parameters; never stop external process'},
                 'blocked_starts': {'base_driver': 'Constructor installs periodic control-frame sender; teardown emits QuickStop. No passive driver switch.',
                                    'follow_bridge': 'Authorization writes prohibited',
                                    'workbay_mapping': 'Includes Protocol5 coordinator; real task stack start blocked'},
                 'retention': 'FINITE_SESSION_ONLY; long-term handoff NOT_IMPLEMENTED',
                 'motion_authority_granted_by_session': False, 'fake_data_used': False}
    from washbot_debug_control.profiles.loader import config_directory
    execution['dds_transport_profile'] = source_record(config_directory()/'readonly_udp.xml')
    execution['relation_sha256'] = digest(execution)
    plan = replace(original, runner='real_preparation', implementation='native_v2', motion_capable=False,
                   runtime_supported=True, runtime_program=None, static_contract=execution,
                   steps=(PlanStep('observe_real_sources', details=execution),))
    return plan, execution


def device_ownership(path):
    # Read-only privileged /proc inspection, no fuser/pkill or device open.
    code = """import os,json,pathlib
wanted=os.path.realpath(__import__('sys').argv[1]); owners=[]; errors=[]
for p in pathlib.Path('/proc').glob('[0-9]*'):
 try:
  for f in (p/'fd').iterdir():
   try:
    if os.path.realpath(f)==wanted: owners.append(int(p.name));break
   except FileNotFoundError: pass
 except FileNotFoundError: pass
 except PermissionError as e: errors.append(str(e))
print(json.dumps({'owners':owners,'errors':errors}))
"""
    p = subprocess.run(['sudo', '-n', '/usr/bin/python3', '-c', code, str(path)], capture_output=True, text=True, timeout=5)
    if p.returncode:
        reject('Cannot prove device ownership: '+p.stderr)
    result = json.loads(p.stdout)
    if result['owners'] or result['errors']:
        reject('Device occupied or ownership incomplete: '+str(result))
    return result


def execute_preparation(store, planner, plan, execution):
    from .preparation_ros import PreparationROS, assess_wire
    from copy import deepcopy
    # Bind runtime resolution to an immutable reviewed input. Session-local
    # filenames and capture argv belong to a separate, independently hashed record.
    compiled = deepcopy(execution)
    expected = compiled.pop('relation_sha256')
    if digest(compiled) != expected or plan.static_contract != execution:
        reject('Preparation execution relation changed after compilation')
    compiled['relation_sha256'] = expected
    execution = deepcopy(compiled)
    sources = process_sources()
    result = {'schema': 'washbot.real_preparation.result.v1', 'fake_data_used': False,
              'execution': compiled, 'process_sources_before': sources, 'steps': [],
              'physical_stop': 'NOT_TESTED', 'motion_authority_granted_by_session': False}
    session = store.create(plan, planner.registry.resolve(plan.resolved_mode), planner.registry.root, execution)
    directory = store.directory/session.session_id
    atomic_json(directory/'preparation_execution.json', compiled)
    def workload(supervisor):
        from washbot_debug_control.supervisor.ownership import inspect_pid
        for entry in sources:
            if 'identity_error' not in entry:
                supervisor.reuse('observed_'+str(entry['pid']), inspect_pid(entry['pid']), read_only=True)
        result['steps'].append('INPUT_CONFIG_SOURCE_PROVENANCE_RESOLVED')
        with PreparationROS(execution) as ros:
            initial = ros.observe(3.)
            result['preflight'] = initial
            if execution['requested_starts']:
                if initial['task']['status'] != 'IDLE':
                    reject('Task not proven IDLE; new real component starts blocked')
                if initial['control_sources']:
                    reject('Existing motion control sources; new starts blocked')
            for name in execution['requested_starts']:
                if name == 'lidar':
                    if initial['topics']['scan']['publishers']:
                        if initial['topics']['scan']['status'] != 'READY': reject('Existing lidar publisher not verified; reuse refused')
                        result['steps'].append('LIDAR_EXTERNAL_READ_ONLY_REUSE')
                        continue
                    serial = execution['typed_inputs']['values']['serial']['value']
                    result['device_ownership'] = device_ownership(serial)
                    execution['serial_identity'] = {'requested': serial, 'realpath': str(Path(serial).resolve()),
                                                    'rdev': Path(serial).stat().st_rdev}
                if name == 'tf':
                    if initial['topics']['tf_static']['publishers']:
                        if initial['topics']['tf_static']['status'] != 'READY': reject('Existing TF publisher not verified; reuse refused')
                        result['steps'].append('TF_EXTERNAL_READ_ONLY_REUSE')
                        continue
                    urdf = subprocess.check_output(['xacro', str(planner.registry.root/'src/washbot_description/urdf/washbot_navigation.urdf.xacro')], text=True)
                    params = directory/'robot-description.yaml'
                    params.write_text(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}}}))
                    execution['preparation_argv']['tf'] += ['--params-file', str(params)]
                if name == 'ekf':
                    if initial['topics']['odom']['publishers']:
                        if initial['topics']['odom']['status'] != 'READY': reject('Existing odom publisher not verified; reuse refused')
                        result['steps'].append('EKF_EXTERNAL_READ_ONLY_REUSE')
                        continue
                    if not all(initial['topics'][key]['status'] == 'READY' for key in ('wheel', 'imu')):
                        result['steps'].append('EKF_BLOCKED_NO_VERIFIED_WHEEL_IMU_INPUTS')
                        continue
                    supervisor.start('odom_trust', execution['preparation_argv']['odom_trust'], os.environ.copy())
                supervisor.start(name, execution['preparation_argv'][name], os.environ.copy())
                result['steps'].append('STARTED_'+name)
            packet = directory/'wire.json'
            capture = ['sudo', '-n', '/usr/bin/python3', str(Path(__file__).with_name('preparation_wire.py')),
                       '--execution', str(directory/'preparation_execution.json'), '--seconds', str(execution['observation_seconds']),
                       '--output', str(packet)]
            execution['actual_capture_argv'] = capture
            execution['compiled_relation_sha256'] = execution.pop('relation_sha256')
            execution['runtime_resolution_sha256'] = digest(execution)
            result['actual_execution'] = execution
            atomic_json(directory/'actual_execution.json', execution)
            supervisor.start('passive_packet', capture, os.environ.copy())
            result['observation'] = ros.observe(execution['observation_seconds'])
            # Socket observer is strictly finite; timeout is diagnostic window plus teardown budget.
            rc = supervisor.wait('passive_packet', timeout=2.)
            result['capture_exit_code'] = rc
            if rc == 0 and packet.is_file():
                wire = json.loads(packet.read_text())
                result['protocol5'] = assess_wire(wire, execution)
                result['wire_evidence'] = str(packet)
            else:
                result['protocol5'] = {'status': 'NOT_OBSERVED', 'reason': 'PASSIVE_CAPTURE_FAILED', 'exit_code': rc}
                reject('Passive packet capture failed; no fallback')
            observed=result['observation'];wire_result=result['protocol5']
            result['layers']={'device_present':wire_result.get('device_present','NOT_OBSERVED'),
                'communication':wire_result.get('communication','NOT_OBSERVED'),
                'protocol':wire_result.get('protocol','NOT_OBSERVED'),
                'device_health':wire_result.get('device_health','NOT_OBSERVED'),
                'sensor_data':observed.get('sensor_states',{}),'tf':observed['tf_availability'],
                'software_stack':'NOT_STARTED_BY_READONLY_SESSION',
                'motion_authorization':wire_result.get('motion_authorization','NOT_OBSERVED'),
                'task_execution':'NOT_STARTED_BY_SESSION','physical_stop':'NOT_TESTED'}
            result['steps'].append('REAL_DATA_OBSERVED')
        result['process_sources_after'] = process_sources()
        result['steps'].append('READ_ONLY_ROS_CONTEXT_CLOSED')
        atomic_json(directory/'preparation.json', result)
    # Reuse the existing lifecycle, ownership, signal handling and cleanup.
    from washbot_debug_control.environment import scoped_overrides
    transport = execution['dds_transport_profile']
    if source_record(transport['path'])['sha256'] != transport['sha256']:
        raise ValueError('DDS transport profile changed after review')
    with scoped_overrides({'FASTRTPS_DEFAULT_PROFILES_FILE': transport['path'],
                           'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}):
        session = SessionRunner(store).execute(plan, planner.registry.resolve(plan.resolved_mode), planner.registry.root,
                     execution, [], [], workload=workload, expected_exits=('passive_packet',), session=session)
    result['cleanup'] = {'session_state': session.state.value, 'processes': session.processes,
                         'failure': session.failure_reason, 'external_processes_terminated': False}
    if session.result == 'COMPLETED':
        session.result = 'PREPARATION_PARTIAL'
        result['scope'] = 'Finite observation completed; full workbay execution and motion are not authorized'
        store.save(session)
    result['session'] = session.to_dict()
    result['steps'].append('SESSION_CLEANUP_AND_EVIDENCE_SAVED')
    atomic_json(directory/'preparation.json', result)
    return result
