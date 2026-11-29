"""Finite geometry tools; original algorithms are imported from reviewed source.

No camera startup, shell command, calibration application or motion publisher is
available here. The existing Supervisor owns the single foreground worker.
"""
import contextlib
import hashlib
import importlib
import io
import json
import math
import os
from pathlib import Path
import platform
import re
import sys
import time
from .model import ControlError, FailureCode
import argparse

class DiagnosticParser(argparse.ArgumentParser):
    def error(self, message):
        raise ValueError(message)
from .storage import atomic_json


def geometry_options(mode, arguments, environment):
    if mode != '32.8':
        raise ControlError(FailureCode.CONFIG_ERROR, 'Unreviewed geometry tool')
    parser = DiagnosticParser(add_help=False, allow_abbrev=False)
    parser.add_argument('--rgb-topic', default='/washbot/camera/color/image_raw')
    parser.add_argument('--depth-topic', default='/washbot/camera/aligned_depth_to_color/image_raw')
    parser.add_argument('--camera-info-topic', default='/washbot/camera/color/camera_info')
    parser.add_argument('--timeout', type=float, default=30.)
    values = vars(parser.parse_args(arguments))
    if not math.isfinite(values['timeout']) or not 0 < values['timeout'] <= 60:
        raise ControlError(FailureCode.CONFIG_ERROR, 'Capture timeout must be in (0,60]; not a safety freshness')
    for key in ('rgb_topic', 'depth_topic', 'camera_info_topic'):
        if not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_/]*', values[key]):
            raise ControlError(FailureCode.CONFIG_ERROR, 'Camera topics must be absolute ROS names')
    if len({values[k] for k in ('rgb_topic','depth_topic','camera_info_topic')}) != 3:
        raise ControlError(FailureCode.CONFIG_ERROR, 'Camera inputs must use distinct topics')
    return values


def reviewed_module(root, mode):
    from .profiles.loader import config_directory
    sources = json.loads((config_directory()/'camera_sources.json').read_text())
    for name, expected in sources.items():
        if hashlib.sha256((root/name).read_bytes()).hexdigest() != expected:
            raise ValueError('Geometry source changed: '+name)
    sys.path.insert(0, str(root/'src/washbot_sight'))
    name = 'ground_plane_mount_calib'
    module = importlib.import_module('washbot_sight.geometry.'+name)
    return module, sources


def loaded_geometry(root, sources):
    loaded = {}
    for name, module in tuple(sys.modules.items()):
        if name == 'washbot_sight' or name.startswith('washbot_sight.'):
            path = Path(module.__file__).resolve()
            relative = str(path.relative_to(root))
            actual = hashlib.sha256(path.read_bytes()).hexdigest()
            if sources.get(relative) != actual:
                raise ValueError('Unreviewed geometry import: '+str(path))
            loaded[name] = {'path':str(path), 'sha256':actual}
    return loaded


def capture_mount(module, options, folder, result):
    from .readiness.ros import RosAdapter
    topics = [options[k] for k in ('rgb_topic','depth_topic','camera_info_topic')]
    with RosAdapter(read_only=True, service_allowlist=set()) as ros:
        def endpoints():
            return {topic:[{'node':p.node_namespace.rstrip('/')+'/'+p.node_name,
                'type':p.topic_type, 'gid':bytes(p.endpoint_gid).hex(),
                'qos':str(p.qos_profile)} for p in ros.node.get_publishers_info_by_topic(topic)]
                for topic in topics}
        ros.spin(1.)
        result['publishers_before'] = endpoints()
        started = time.monotonic()
        deadline = started+options['timeout']
        result['rejected_frames'] = []
        while True:
            remaining = deadline-time.monotonic()
            if remaining <= 0:
                raise TimeoutError('Capture deadline exhausted; no frame accepted by original geometry')
            rgb, depth, info = module._capture_synced_frame(*topics, remaining)
            result['capture_window'] = {'start_monotonic':started, 'end_monotonic':time.monotonic(),
                                       'completed_wall_ns':time.time_ns()}
            result['publishers_after'] = endpoints()
            result['samples'] = {topic:{'count':1, 'frame_id':msg.header.frame_id,
                'header_stamp_ns':msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec,
                'message_publisher_gid':'NOT_OBSERVED', 'header_clock_provenance':'UNKNOWN',
                'freshness':'NOT_VERIFIED'} for topic,msg in zip(topics,(rgb,depth,info))}
            # This is a one-frame estimate, not a readiness or calibration verdict.
            result['acquisition_identity'] = 'NOT_VERIFIED; endpoint graph is not per-message ownership'
            try:
                result['estimate'] = module.process_frame(rgb, depth, info, output_dir=folder/'mount',
                    distance_threshold=0.02, ransac_iterations=500, sample_step=2)
                break
            except RuntimeError as error:
                # The pinned original algorithm rejects startup depth frames before
                # writing files. Retry only this precise rejection, within the same
                # capture deadline. Never reinterpret another failure as warmup.
                if not re.fullmatch(r'too few valid depth points after sampling: [0-9]+',str(error)):
                    raise
                result['rejected_frames'].append({'reason':str(error),
                    'header_stamp_ns':result['samples'][topics[1]]['header_stamp_ns'],
                    'receive_monotonic':time.monotonic()})
                if len(result['rejected_frames']) >= 600:
                    raise RuntimeError('Capture retry evidence limit reached; no accepted frame') from error
        result['algorithm_parameters'] = {'distance_threshold':0.02, 'ransac_iterations':500,
            'sample_step':2, 'source':'original ground_plane_mount_calib defaults'}
        paths = [folder/'mount'/name for name in result['estimate']['files']]
        result['outputs'] = []
        for path in paths:
            if path.is_symlink() or not path.is_file() or path.stat().st_size == 0:
                raise ValueError('Missing/empty geometry output: '+str(path))
            result['outputs'].append({'path':str(path), 'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
        mount = json.loads((folder/'mount/mount_estimate.json').read_text())
        for key in ('z_m','pitch_down_from_horizontal_deg','roll_from_horizontal_deg'):
            if not isinstance(mount[key],(int,float)) or not math.isfinite(mount[key]):
                raise ValueError('Non-finite mount estimate')
        result['status'] = 'ESTIMATE_ONLY'


def run_worker(root, mode, options, report):
    root, report = Path(root).resolve(), Path(report)
    result = {'mode':mode, 'status':'FAIL', 'motion_authorization':'NOT_GRANTED',
              'calibration_applied':False, 'hardware_acceptance':'NOT_TESTED',
              'started_wall_ns':time.time_ns(), 'options':options}
    try:
        if mode != '32.8':raise ValueError('Only OAK mount measurement is retained')
        args=[v for k in ('rgb_topic','depth_topic','camera_info_topic','timeout')
              for v in ('--'+k.replace('_','-'),str(options[k]))]
        if geometry_options(mode,args,{})!=options:raise ValueError('Unreviewed geometry options')
        module,sources=reviewed_module(root,mode)
        result['loaded_modules'] = loaded_geometry(root,sources)
        capture_mount(module,options,report.parent,result)
        result['loaded_modules'] = loaded_geometry(root,sources)
    except Exception as error:
        result['status'] = 'FAIL'
        result['error'] = type(error).__name__+': '+str(error)
    finally:
        if 'rclpy' in sys.modules and sys.modules['rclpy'].ok():
            sys.modules['rclpy'].shutdown()
        result['finished_wall_ns'] = time.time_ns()
        atomic_json(report,result)
    return 0 if result['status'] in {'PASS_OFFLINE_BENCHMARK','ESTIMATE_ONLY'} else 1


if __name__ == '__main__':
    root, mode, options, report = sys.argv[1:]
    raise SystemExit(run_worker(root,mode,json.loads(options),report))
