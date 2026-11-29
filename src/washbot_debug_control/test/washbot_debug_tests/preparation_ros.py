"""Typed passive observations with separate identity, freshness and permissions."""
import math
import time
from pathlib import Path
from washbot_debug_control.readiness.ros import RosAdapter, plain_message
from .preparation import process_sources


class Series:
    def __init__(self):
        self.received = self.duplicates = self.invalid_stamps = 0
        self.times, self.contexts, self.gids = [], set(), set()
        self.last = None
        self.token = self.stamp = None
        self.first_wall = self.last_wall = None
        self.header_age = None
        self.max_header_age = 0.

    def add(self, value, received, wall, *, token=None, modulus=None, stamp=None, header_ns=None, gid=None):
        self.received += 1
        if token is not None and self.token is not None:
            delta = token-self.token
            if modulus:
                delta %= modulus
            if delta <= 0 or (modulus and delta >= modulus/2):
                self.duplicates += 1
                return
        if stamp is not None and self.stamp is not None:
            delta = (stamp-self.stamp) % (1 << 32)
            if not 0 < delta < 1 << 31:
                self.invalid_stamps += 1
        if header_ns is not None:
            self.header_age = wall-header_ns/1e9
            self.max_header_age = max(self.max_header_age, self.header_age)
            if self.header_age < 0 or header_ns <= 0:
                self.invalid_stamps += 1
        if 'boot_id' in value:
            self.contexts.add((value['boot_id'], value.get('session_id_echo', value.get('session_id')), value.get('command_generation')))
        if gid:
            self.gids.add(gid)
        if len(self.times) >= 4096:
            raise ValueError('Observation sample bound exceeded')
        self.times.append(received)
        self.first_wall = self.first_wall or wall
        self.last_wall = wall
        self.last, self.token, self.stamp = value, token, stamp

    def summary(self, end, limit, *, static=False, continuity_required=True):
        age = end-self.times[-1] if self.times else None
        gaps = [b-a for a, b in zip(self.times, self.times[1:])]
        max_gap = max(gaps+[age or 0.])
        reasons = []
        if len(self.times) < (1 if static else 2): reasons.append('INSUFFICIENT_DISTINCT_SAMPLES')
        if not static and (limit is None or age is None or age >= limit or (continuity_required and max_gap >= limit)): reasons.append('STALE_OR_FRESHNESS_UNRESOLVED')
        if not static and self.header_age is not None and limit is not None and self.max_header_age >= limit: reasons.append('HEADER_STALE')
        if self.duplicates: reasons.append('DUPLICATE_OR_REVERSED_SEQUENCE')
        if self.invalid_stamps: reasons.append('INVALID_OR_NONMONOTONIC_TIMESTAMP')
        if len(self.contexts) > 1: reasons.append('BOOT_SESSION_GENERATION_CHANGED')
        elapsed = self.times[-1]-self.times[0] if len(self.times) > 1 else 0.
        return {'status': 'NOT_OBSERVED' if not self.received else 'NOT_READY' if reasons else 'READY',
                'reasons': reasons, 'sample_count': len(self.times), 'received_count': self.received,
                'duplicate_count': self.duplicates, 'invalid_stamp_count': self.invalid_stamps,
                'receive_age_s': age, 'max_gap_s': max_gap, 'freshness_limit_s': limit,
                'rate_hz': (len(self.times)-1)/elapsed if elapsed > 0 else None,
                'header_age_at_receive_s': self.header_age, 'max_header_age_s': self.max_header_age,
                'receive_monotonic_first': self.times[0] if self.times else None,
                'receive_monotonic_last': self.times[-1] if self.times else None,
                'receive_wall_first': self.first_wall, 'receive_wall_last': self.last_wall,
                'contexts': sorted(self.contexts, key=str), 'publisher_gids': sorted(self.gids), 'last': self.last}


def assess_wire(wire, execution):
    keys = {2: 'base', 5: 'device', 6: 'system', 7: 'imu'}
    streams = {name: Series() for name in keys.values()}
    for sample in wire['samples']:
        value = sample['value']
        streams[keys[sample['kind']]].add(value, sample['receive_monotonic'], sample['receive_wall'],
               token=value['frame_seq'], modulus=1 << 16, stamp=value.get('stamp_ms'))
    data = {name: stream.summary(wire['end_monotonic'], execution['freshness'][name]) for name, stream in streams.items()}
    base, device, system, imu = (data[k]['last'] for k in ('base', 'device', 'system', 'imu'))
    expected = execution['base_parameters']
    identity = 'NOT_OBSERVED'
    reasons = []
    if device:
        protocol = (device['protocol_profile_major'], device['protocol_profile_minor']) == (5, 0)
        mask = expected['device_info_required_capability_mask']
        cap = device['capability_bits'] & mask == mask
        firmware = tuple(device[k] for k in ('firmware_major', 'firmware_minor', 'firmware_patch'))
        required = tuple(expected['device_info_required_'+k] for k in ('firmware_major', 'firmware_minor', 'firmware_patch'))
        identity = 'VERIFIED' if protocol and cap and firmware >= required and data['device']['status'] == 'READY' else 'REJECTED'
        if not protocol: reasons.append('PROTOCOL_PROFILE_MISMATCH')
        if not cap: reasons.append('CAPABILITY_MASK_MISMATCH')
        if firmware < required: reasons.append('FIRMWARE_BELOW_CONFIGURED_REQUIREMENT')
        revision = expected['device_info_required_hardware_revision']
        if revision and device['hardware_revision'] != revision:
            identity = 'REJECTED'; reasons.append('HARDWARE_REVISION_MISMATCH')
    coherent = bool(base and system and base['boot_id'] != 0 and
                    (base['boot_id'], base['session_id_echo']) == (system['boot_id'], system['session_id_echo']))
    if not coherent: reasons.append('BOOT_SESSION_NOT_COHERENT_OR_NOT_OBSERVED')
    if wire['errors']: reasons.append('WIRE_VALIDATION_ERRORS')
    if any(len(s.contexts) > 1 for s in streams.values()): reasons.append('CONTEXT_CHANGED_DURING_WINDOW')
    fault = bool(system and system['fault_code']) or bool(base and base['status_flags'] & (1 << 28))
    communication = 'READY' if identity == 'VERIFIED' and coherent and not reasons and all(data[k]['status'] == 'READY' for k in ('base', 'system')) else 'NOT_READY'
    motion = 'NOT_OBSERVED'
    inhibit = []
    if base:
        flags = base['status_flags']
        names = {1: 'CMD_TIMEOUT', 2: 'COMM_HARD_TIMEOUT', 3: 'ESTOP', 5: 'ULTRASONIC_STOP', 6: 'ULTRASONIC_FAULT', 16: 'ODOM_INVALID', 21: 'ULTRASONIC_STALE', 28: 'INTERNAL_FAULT'}
        inhibit += [name for bit, name in names.items() if flags & (1 << bit)]
        if base['safety_state'] not in (0, 1): inhibit.append('BASE_SAFETY_STATE_'+str(base['safety_state']))
    if system and (system['mode'], system['state']) != (5, 2): inhibit.append('NOT_AUTO_WORK_RUNNING')
    if fault: inhibit.append('MCU_FAULT')
    if inhibit: motion = 'DENIED'
    if imu and ((imu['status'] & 3) != 3 or imu['status'] & 0x30):
        data['imu']['status'] = 'NOT_READY'; data['imu']['reasons'].append('IMU_BUSINESS_VALIDITY_REJECTED')
    return {'communication': communication, 'communication_scope': 'PASSIVE_TELEMETRY_ONLY',
            'device_identity': identity, 'protocol': 'VERIFIED' if identity == 'VERIFIED' else identity,
            'device_present': 'OBSERVED' if any(v['sample_count'] for v in data.values()) else 'NOT_OBSERVED',
            'device_health': 'FAULT_REPORTED' if fault else 'NO_REPORTED_FAULT' if system and data['system']['status']=='READY' else 'NOT_OBSERVED',
            'fault_code': system.get('fault_code') if system else None,
            'fault_code_hex': format(system['fault_code'],'#06x') if system else 'NOT_OBSERVED',
            'fault_interpretation': 'MCU_REPORTED_FAULT; no clear/rearm attempted' if fault else 'No fault observed; not full device acceptance',
            'host_link_state': 'NOT_OBSERVED', 'host_command_generation': 'NOT_OBSERVED',
            'host_rearm_required': 'NOT_OBSERVED', 'motion_authorization': motion,
            'motion_authority_granted_by_session': False, 'mcu_fault': fault if system else 'NOT_OBSERVED',
            'inhibit': inhibit, 'task': {0:'IDLE',1:'STARTING',2:'RUNNING',3:'PAUSED',4:'ERROR',5:'NOT_IMPLEMENTED'}.get(system['state'],'UNKNOWN_STATE') if system else 'NOT_OBSERVED',
            'boot_session_consistent': coherent, 'streams': data, 'reasons': reasons,
            'parameter_source': execution['sources'][0], 'physical_stop': 'NOT_TESTED'}


class PreparationROS(RosAdapter):
    """Only subscriptions and explicit GetParameters/GetState query endpoints."""
    def __init__(self, execution):
        super().__init__(timeout=min(1., execution['observation_seconds']), namespace='/washbot_debug/prepare', service_allowlist=set(), read_only=True)
        self.execution = execution
        self.clients_retained = []

    def call(self, name, type_name, fields=None):
        if type_name not in ('rcl_interfaces/srv/GetParameters', 'rcl_interfaces/srv/ListParameters', 'lifecycle_msgs/srv/GetState'):
            raise ValueError('Real preparation refuses mutating services/actions')
        if (name, type_name) not in self.service_allowlist:
            raise ValueError('Query endpoint was not discovered and reviewed')
        return super().call(name, type_name, fields)

    def observe(self, duration):
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        p = self.execution['base_parameters']
        specs = {'base': (p['base_state_topic'], 'washbot_msgs/msg/BaseState', 'base'),
                 'device': (p['device_info_topic'], 'washbot_msgs/msg/DeviceInfo', 'device'),
                 'system': (p['system_state_topic'], 'washbot_msgs/msg/SystemState', 'system'),
                 'link': (p['base_link_state_topic'], 'washbot_msgs/msg/BaseLinkState', 'link'),
                 'scan_raw': ('/scan_raw', 'sensor_msgs/msg/LaserScan', 'scan'),
                 'scan': ('/scan', 'sensor_msgs/msg/LaserScan', 'scan'),
                 'wheel': (p['odom_topic'], 'nav_msgs/msg/Odometry', 'odom'),
                 'imu': (p['imu_topic'], 'sensor_msgs/msg/Imu', 'imu'),
                 'odom': ('/odom', 'nav_msgs/msg/Odometry', 'odom'),
                 'tf': ('/tf', 'tf2_msgs/msg/TFMessage', 'odom'),
                 'tf_static': ('/tf_static', 'tf2_msgs/msg/TFMessage', None),
                 'task': ('/task/state', 'washbot_msgs/msg/TaskState', 'task'),
                 'diagnostics': (p['diagnostics_topic'], 'diagnostic_msgs/msg/DiagnosticArray', None)}
        series = {key: Series() for key in specs}
        transform_series = {}
        subscriptions = []
        started = time.monotonic()
        for key, (topic, type_name, _) in specs.items():
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE if key in ('task', 'tf_static') else ReliabilityPolicy.BEST_EFFORT,
                  durability=DurabilityPolicy.TRANSIENT_LOCAL if key in ('tf_static', 'task') else DurabilityPolicy.VOLATILE)
            def callback(message, info, name=key):
                value = plain_message(self.convert(message))
                wall = time.time()
                header = value.get('header', {})
                stamp = header.get('stamp')
                ns = stamp['sec']*1000000000+stamp['nanosec'] if stamp else None
                if name in ('scan', 'scan_raw'):
                    ranges = value.pop('ranges')
                    value.pop('intensities', None)
                    value['range_count'] = len(ranges)
                    value['valid_range_count'] = sum(math.isfinite(v) and message.range_min <= v <= message.range_max for v in ranges)
                raw_gid = info.get('publisher_gid') if isinstance(info, dict) else getattr(info, 'publisher_gid', None)
                gid = bytes(raw_gid).hex() if raw_gid is not None else None
                if name in ('tf','tf_static'):
                    for transform in value.get('transforms',[]):
                        edge=(transform['header']['frame_id'],transform['child_frame_id'],name)
                        stamp=transform['header']['stamp']
                        tf_ns=stamp['sec']*1000000000+stamp['nanosec']
                        transform_series.setdefault(edge,Series()).add(transform,time.monotonic(),wall,
                            token=None if name=='tf_static' else tf_ns,
                            header_ns=None if name=='tf_static' else tf_ns,gid=gid)
                # tf_static is latched data; repeating zero stamps is valid there.
                token = value.get('frame_seq', ns) if name not in ('tf', 'tf_static') else None
                series[name].add(value, time.monotonic(), wall, token=token,
                                 modulus=(1 << 16) if 'frame_seq' in value else None,
                                 stamp=value.get('stamp_ms'), header_ns=ns, gid=gid)
            sub = self.node.create_subscription(self.get_message(type_name), topic, lambda message: None, qos)
            subscriptions.append((sub, callback))
        try:
            metadata_fields=self.take_samples(subscriptions,duration)
            end = time.monotonic()
            for sub, _ in subscriptions: self.node.destroy_subscription(sub)
            subscriptions.clear()
            sources = process_sources()
            topics = {}
            for key, (topic, type_name, lease) in specs.items():
                # TaskState has no original safety lease. Its source period bounds
                # the last observed sample; inter-frame gaps/rate remain separate
                # evidence. All existing sensor/Protocol5 continuity checks remain.
                metric = series[key].summary(end, self.execution['freshness'].get(lease),
                    static=key == 'tf_static', continuity_required=key != 'task')
                if key == 'task':
                    metric['scope'] = 'LATEST_HEARTBEAT_OBSERVATION_ONLY; no motion/safety lease'

                endpoints = self.node.get_publishers_info_by_topic(topic)
                provenance = []
                for endpoint in endpoints:
                    node = endpoint.node_namespace.rstrip('/')+'/'+endpoint.node_name
                    candidates = [s for s in sources if 'argv' in s and any('__node:='+endpoint.node_name == arg or Path(arg).name == endpoint.node_name for arg in s['argv'])]
                    provenance.append({'node': node, 'gid': bytes(endpoint.endpoint_gid).hex(), 'message_type': endpoint.topic_type,
                       'qos': {'reliability': endpoint.qos_profile.reliability.name, 'durability': endpoint.qos_profile.durability.name, 'depth': endpoint.qos_profile.depth},
                       'candidate_pids': [s['pid'] for s in candidates],
                       'identity_status': 'CORRELATED_LOCAL_PROCESS' if len(candidates) == 1 else 'NOT_PROVEN'})
                metric.update(topic=topic, message_type=type_name, publishers=len(endpoints), sources=provenance,
                    sample_gid_status='OBSERVED' if series[key].gids else 'NOT_AVAILABLE_IN_INSTALLED_RCLPY',
                    message_metadata_fields=sorted(metadata_fields))
                known = {e['gid'] for e in provenance}
                if metric['sample_count'] and ((key not in ('tf','tf_static') and len(endpoints) != 1) or not series[key].gids or not series[key].gids <= known):
                    metric['status'] = 'NOT_READY'; metric['reasons'].append('PUBLISHER_AMBIGUOUS_OR_CHANGED_OR_GID_UNAVAILABLE')
                if metric['sample_count'] and not all(e['identity_status'] == 'CORRELATED_LOCAL_PROCESS' for e in provenance):
                    metric['status'] = 'NOT_READY'; metric['reasons'].append('SOURCE_PROCESS_NOT_PROVEN')
                if key in ('scan', 'scan_raw') and metric['last'] and metric['last']['valid_range_count'] == 0:
                    metric['status'] = 'NOT_READY'; metric['reasons'].append('NO_VALID_RANGES')
                topics[key] = metric
            services = dict(self.node.get_service_names_and_types())
            runtime_parameters = {}
            for key in ('base', 'scan', 'scan_raw', 'wheel', 'imu', 'odom', 'link', 'tf_static'):
                for source in topics[key]['sources']:
                    node = source['node']
                    endpoint = node+'/get_parameters'
                    if node in runtime_parameters: continue
                    if 'rcl_interfaces/srv/GetParameters' not in services.get(endpoint, []):
                        runtime_parameters[node] = {'status': 'NOT_OBSERVED', 'reason': 'NO_GET_PARAMETERS_INTERFACE'}
                        continue
                    names = ['use_sim_time']
                    if key in ('base', 'wheel', 'imu', 'link'): names += list(p)
                    if key in ('scan', 'scan_raw'): names += ['serial_port', 'serial_baudrate', 'frame_id', 'input_topic', 'output_topic']
                    if key == 'odom': names += list(self.execution['ekf_parameters'])
                    self.service_allowlist.add((endpoint, 'rcl_interfaces/srv/GetParameters'))
                    listing = node+'/list_parameters'
                    try:
                        if 'rcl_interfaces/srv/ListParameters' not in services.get(listing, []):
                            raise ValueError('Real ListParameters interface unavailable; parameter names not invented')
                        self.service_allowlist.add((listing, 'rcl_interfaces/srv/ListParameters'))
                        available = self.call(listing, 'rcl_interfaces/srv/ListParameters', {'prefixes': [], 'depth': 0})['result']['names']
                        selected = [name for name in names if name in available]
                        values = self.call(endpoint, 'rcl_interfaces/srv/GetParameters', {'names': selected})['values']
                        if len(values) != len(selected) or not selected:
                            raise ValueError('Real parameter response cardinality mismatch')
                        runtime_parameters[node] = {'status': 'OBSERVED', 'parameters': dict(zip(selected, values)),
                            'available_names': available, 'not_declared': [name for name in names if name not in available]}
                    except Exception as error:
                        runtime_parameters[node] = {'status': 'NOT_OBSERVED', 'reason': str(error)}
            for key in ('scan','scan_raw','wheel','imu','odom','base','link'):
                metric = topics[key]
                for source in metric['sources']:
                    observed = runtime_parameters.get(source['node'], {})
                    pars = observed.get('parameters', {})
                    clock = pars.get('use_sim_time', {})
                    if clock.get('type') != 1 or clock.get('bool_value') is not False:
                        metric['status'] = 'NOT_READY'
                        metric['reasons'].append('REAL_CLOCK_SOURCE_NOT_PROVEN')
                    frame = pars.get('frame_id', {}).get('string_value')
                    if frame and metric['last'] and metric['last'].get('header',{}).get('frame_id') != frame:
                        metric['status'] = 'NOT_READY'; metric['reasons'].append('PARAMETER_HEADER_FRAME_MISMATCH')
                    if key == 'scan_raw':
                        serial = pars.get('serial_port', {}).get('string_value')
                        expected_serial = self.execution.get('serial_identity', {}).get('realpath')
                        if expected_serial and (not serial or str(Path(serial).resolve()) != expected_serial):
                            metric['status']='NOT_READY';metric['reasons'].append('LIDAR_DEVICE_PARAMETER_MISMATCH')
                        metric['effective_device'] = {'serial_port':serial,
                            'baudrate':pars.get('serial_baudrate',{}).get('integer_value'),
                            'frame_id':frame,'parameter_source':source['node']}
            task = topics['task']
            task_value = task['last'] or {}
            task_source_known = task['status'] == 'READY' and task['received_count'] >= 2 and len(task['sources']) == 1 and task['sources'][0]['identity_status'] == 'CORRELATED_LOCAL_PROCESS'
            task_status = 'IDLE' if task_source_known and task_value.get('state') == 0 else 'RUNNING' if task_source_known and task_value.get('state') not in (None, 0) else 'NOT_OBSERVED'
            controls = []
            for topic in (p['cmd_topic'], p['mode_command_topic'], p['communication_rearm_ack_topic'], '/washbot/follow/allow_motion'):
                controls += [{'topic': topic, 'node': ep.node_namespace.rstrip('/')+'/'+ep.node_name} for ep in self.node.get_publishers_info_by_topic(topic)]
            link = topics['link']
            motion = 'NOT_OBSERVED'
            if link['status'] == 'READY':
                motion = 'OBSERVED_ALLOWED' if link['last']['motion_allowed'] else 'DENIED'
            tf_metrics={}
            edges=[]
            for (parent,child,kind),samples in transform_series.items():
                metric=samples.summary(end,self.execution['freshness']['odom'],static=kind=='tf_static')
                known={row['gid'] for row in topics[kind]['sources'] if row['identity_status']=='CORRELATED_LOCAL_PROCESS'}
                if len(samples.gids)!=1 or not samples.gids<=known:
                    metric['status']='NOT_READY';metric['reasons'].append('TF_SOURCE_NOT_PROVEN')
                tf_metrics[parent+'->'+child]=metric
                if metric['status']=='READY':edges.append([parent,child])
            expected_edges = [[self.execution['ekf_parameters']['base_link_frame'], p['base_frame']],
                              [p['odom_frame'], self.execution['ekf_parameters']['base_link_frame']]]
            scan_frame = (topics['scan']['last'] or {}).get('header',{}).get('frame_id')
            if scan_frame: expected_edges.append([p['base_frame'], scan_frame])
            missing_edges = [edge for edge in expected_edges if edge not in edges]
            protocol=assess_host_protocol(topics)
            sensor_states={key:topic_readiness(topics[key]) for key in ('scan','wheel','imu','odom')}
            return {'window': {'start_monotonic': started, 'end_monotonic': end}, 'topics': topics,
                    'tf_availability': {'status':'NOT_READY' if missing_edges else 'READY',
                        'required_edges':expected_edges,'missing_edges':missing_edges,
                        'reason':'TF_NOT_AVAILABLE' if missing_edges else 'OBSERVED_FRESH_TRANSFORMS',
                        'edge_observations':tf_metrics},
                    'sensor_states':sensor_states, 'protocol5_host':protocol,
                    'ekf_readiness': 'INPUT_NOT_READY' if any(sensor_states[k]!='READY' for k in ('wheel','imu')) else sensor_states['odom'],
                    'control_source_status':'CONTROL_SOURCE_CONFLICT' if len({r['node'] for r in controls if r['topic']==p['cmd_topic']})>1 else 'OBSERVED',
                    'runtime_parameters': runtime_parameters, 'task': {'status': task_status, 'evidence': task_value, 'scope': 'Live state observed in finite window; no safety lease is granted', 'safety_lease': 'NOT_RESOLVED'},
                    'control_sources': controls, 'tf_edges': edges,
                    'motion_authorization': motion, 'motion_authority_granted_by_session': False,
                    'communication': 'READY' if link['status'] == 'READY' and link['last']['communication_ready'] else 'NOT_OBSERVED' if not link['sample_count'] else 'NOT_READY',
                    'command_generation': (link['last'] or {}).get('command_generation', 'NOT_OBSERVED'),
                    'rearm_required': (link['last'] or {}).get('communication_rearm_required', 'NOT_OBSERVED'),
                    'package_sources': self.package_sources()}
        finally:
            for subscription, _ in subscriptions: self.node.destroy_subscription(subscription)

    @staticmethod
    def package_sources():
        from ament_index_python.packages import get_package_prefix
        result = {}
        for pkg in ('washbot_debug_control', 'washbot_msgs', 'washbot_bringup', 'washbot_decision', 'sllidar_ros2', 'robot_localization', 'robot_state_publisher'):
            try: result[pkg] = get_package_prefix(pkg)
            except LookupError: result[pkg] = 'NOT_AVAILABLE'
        return result


def topic_readiness(metric):
    """Specific diagnostic failures; no alternative freshness threshold."""
    if 'HEADER_STALE' in metric['reasons']:return 'STALE_SOURCE_DATA'
    if not metric['sample_count']:return 'INPUT_NOT_READY'
    return metric['status']


def assess_host_protocol(topics):
    link,system,base=(topics.get(k,{}) for k in ('link','system','base'))
    values=[r.get('last') or {} for r in (link,system,base)]
    l,s,b=values;reasons=[]
    if any(r.get('status')!='READY' for r in (link,system,base)):
        reasons.append('HOST_PROTOCOL_STREAM_NOT_READY')
    contexts={(v.get('boot_id'),v.get('session_id',v.get('session_id_echo'))) for v in values}
    if len(contexts)!=1 or not l.get('boot_id'):reasons.append('BOOT_SESSION_MISMATCH_OR_NOT_OBSERVED')
    if l.get('command_generation') is None:reasons.append('GENERATION_NOT_OBSERVED')
    if any('BOOT_SESSION_GENERATION_CHANGED' in r.get('reasons',[]) for r in (link,system,base)):
        reasons.append('GENERATION_OR_SESSION_CHANGED')
    if l.get('safety_state')!=b.get('safety_state') or l.get('status_flags')!=b.get('status_flags'):
        reasons.append('BASE_LINK_SAFETY_STATE_MISMATCH')
    communication='READY' if not reasons and l.get('communication_ready') else 'NOT_READY'
    fault=s.get('fault_code')
    return {'communication':communication,'boot_session_generation':'CONSISTENT' if not reasons else 'NOT_VERIFIED',
        'command_generation':l.get('command_generation','NOT_OBSERVED'),
        'motion_authorization':'DENIED' if l.get('motion_allowed') is False or l.get('communication_rearm_required') or fault else 'OBSERVED_ALLOWED' if not reasons and l.get('motion_allowed') else 'NOT_OBSERVED',
        'device_health':'FAULT_REPORTED' if fault else 'NO_REPORTED_FAULT' if fault==0 else 'NOT_OBSERVED',
        'fault_code':fault,'inhibit_bits':l.get('motion_inhibit_reasons','NOT_OBSERVED'),
        'rearm_required':l.get('communication_rearm_required','NOT_OBSERVED'),
        'reasons':reasons,'motion_authority_granted_by_session':False}
