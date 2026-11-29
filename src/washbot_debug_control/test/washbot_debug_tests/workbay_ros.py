"""ROS transports and read-only evidence for the isolated workbay runner.

Protocol admission remains with the unchanged follow bridge. This adapter pins
its observed Protocol5 identity and uses the original freshness/abort contracts;
it never emits motion, rearm, mode, resume or persistent-write messages.
"""
import json
from functools import wraps
import threading
import time

from washbot_debug_control.model import ControlError, FailureCode
from washbot_debug_control.readiness.ros import RosAdapter, plain_message
from .workbay import NS, IsolatedBackend, digest, reject


def synchronized(method):
    @wraps(method)
    def read_or_update(self, *args, **kwargs):
        with self._samples_lock:
            return method(self, *args, **kwargs)
    return read_or_update


class WorkbayROS(RosAdapter):
    def __init__(self, execution, children, canceled):
        self.execution, self.children, self.canceled = execution, children, canceled
        allowed = {(NS + '/workbay_mapping/' + n, 'std_srvs/srv/Trigger') for n in ('start', 'abort')}
        allowed.update((NS + '/' + n + '/get_parameters', 'rcl_interfaces/srv/GetParameters')
                       for n in ('fake_protocol5', 'mode48_safety_gate'))
        self.lifecycle_names = ('controller_server', 'behavior_server', 'bt_navigator',
                                'mode48_1_perception', 'mode48_1_bt_runner')
        allowed.update((NS + '/' + n + '/get_state', 'lifecycle_msgs/srv/GetState') for n in self.lifecycle_names)
        super().__init__(timeout=.7, namespace=NS + '/orchestrator', service_allowlist=allowed)
        self.samples, self.receipts, self.stamps, self.counts = {}, {}, {}, {}
        self.identity = None
        self.tracker = None
        self.request_stamp = None
        self.running_seen = False
        self.aborted_seen = False
        self.readiness_evidence = {}
        self.last_status_error = None
        self.abort_legacy_state = None
        self._samples_lock = threading.RLock()
        self._executor_stop = threading.Event()
        self._executor_thread = None
        self._executor_error = None
        self._service_clients, self._action_clients = {}, {}

    def __enter__(self):
        IsolatedBackend().validate()
        super().__enter__()
        try:
            from rclpy.qos import QoSProfile, DurabilityPolicy
            self.subscriptions = []
            topics = {
                '/base/link_state': 'washbot_msgs/msg/BaseLinkState',
                '/base/system_state': 'washbot_msgs/msg/SystemState',
                '/washbot/follow/allow_motion': 'std_msgs/msg/Bool',
                '/workbay_mapping/state': 'std_msgs/msg/String',
                '/workbay_mapping/geometry': 'std_msgs/msg/String',
                '/cmd_vel_real_test': 'geometry_msgs/msg/Twist',
            }
            for name, typ in topics.items():
                qos = QoSProfile(depth=10)
                if name.endswith('allow_motion'):
                    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
                self.subscriptions.append(self.node.create_subscription(self.get_message(typ), NS + name,
                    lambda msg, key=name: self.receive(key, msg), qos))
            self.check_dependencies()
            # ARM evidence showed trace fsync starving callbacks for >300 ms.
            # One retained executor thread keeps receiving during disk I/O and
            # operator confirmation; neither freshness threshold is relaxed.
            self._executor_thread = threading.Thread(target=self._receive_loop,
                                                       name='workbay-ros-receiver')
            self._executor_thread.start()
            return self
        except Exception:
            self.__exit__(None, None, None)
            raise

    def _receive_loop(self):
        try:
            while not self._executor_stop.is_set():
                self.executor.spin_once(timeout_sec=.02)
        except Exception as error:
            self._executor_error = error
            self._executor_stop.set()

    def __exit__(self, *args):
        self._executor_stop.set()
        if self._executor_thread is not None:
            self._executor_thread.join(timeout=2.)
            if self._executor_thread.is_alive():
                reject('ROS receiver thread did not stop', FailureCode.CLEANUP_FAILED)
        # Humble can still reference a client in its active wait set. Keep our
        # fixed clients for the session and destroy only after the sole spinner
        # has joined, never concurrently with a callback/wait-set rebuild.
        for client in self._action_clients.values():
            client.destroy()
        for client in self._service_clients.values():
            self.node.destroy_client(client)
        super().__exit__(*args)

    def spin(self, duration):
        # Only _receive_loop may spin this executor. Main-thread operations wait
        # for its callbacks instead of re-entering rclpy's callback generator.
        self._executor_stop.wait(duration)
        if self._executor_error is not None or self._executor_stop.is_set():
            reject('ROS receiver stopped: ' + str(self._executor_error), FailureCode.RUNTIME_PROCESS_DIED)

    def call(self, name, type_name, fields=None):
        if (name, type_name) not in self.service_allowlist:
            reject('Service outside explicit endpoint allowlist')
        typ = self.get_service(type_name)
        key = (name, type_name)
        if key not in self._service_clients:
            self._service_clients[key] = self.node.create_client(typ, name)
        client = self._service_clients[key]
        future = None
        try:
            if not client.wait_for_service(timeout_sec=self.timeout):
                reject('NOT_AVAILABLE: service ' + name, FailureCode.DEPENDENCY_MISSING)
            request = typ.Request()
            self.set_fields(request, fields or {})
            completed = threading.Event()
            future = client.call_async(request)
            future.add_done_callback(lambda _: completed.set())
            if not completed.wait(self.timeout):
                future.cancel()
                reject('Service timeout: ' + name, FailureCode.TIMEOUT)
            if future.cancelled() or future.exception() is not None or future.result() is None:
                reject('Service response unavailable: ' + name, FailureCode.READINESS_FAILED)
            return plain_message(self.convert(future.result()))
        finally:
            if future is not None:
                client.remove_pending_request(future)

    def action_available(self, name, type_name):
        from rclpy.action import ActionClient
        key = (name, type_name)
        if key not in self._action_clients:
            self._action_clients[key] = ActionClient(self.node, self.get_action(type_name), name)
        return self._action_clients[key].wait_for_server(timeout_sec=self.timeout)

    def check_dependencies(self):
        from washbot_decision.follow_debug_motion_bridge import FollowDebugMotionBridge
        from washbot_decision.mode48_1_monitor import AbortConfirmation
        self.link_age = FollowDebugMotionBridge.LINK_MAX_AGE_S
        self.abort_type = AbortConfirmation
        if self.execution['mode'] == '48.1':
            for typ in ('nav2_msgs/action/Spin', 'nav2_msgs/action/DriveOnHeading',
                        'nav2_msgs/action/FollowPath', 'washbot_mode48_interfaces/action/FollowVehicleSide'):
                self.get_action(typ)

    @synchronized
    def receive(self, name, msg):
        now = time.monotonic()
        if name == '/base/link_state':
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if stamp <= self.stamps.get(name, 0):
                return  # Original bridge rule: duplicates/backwards never renew.
            self.stamps[name] = stamp
        if name == '/base/system_state':
            if msg.frame_seq == self.stamps.get(name):
                return
            self.stamps[name] = msg.frame_seq
        if name == '/workbay_mapping/geometry':
            try:
                data = json.loads(msg.data)
                expected = 'mode48_1_nav2' if self.execution['mode'] == '48.1' else 'mode48_1_geometry'
                stamp = data['status_stamp_ns']
                age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
                if data['profile'] != expected or not -.02 <= age <= 1. or stamp <= self.stamps.get(name, 0):
                    return
                self.stamps[name] = stamp
                self.last_status_error = None
                if self.tracker:
                    self.tracker.status(data, now)
            except (ValueError, KeyError, TypeError) as error:
                self.last_status_error = str(error)
                return
        if name == '/workbay_mapping/state' and self.execution['mode'] == '48.2' and self.tracker:
            if msg.data == 'ABORTED':
                self.abort_legacy_state = now
            else:
                self.abort_legacy_state = None
        if name == '/cmd_vel_real_test' and self.tracker:
            values = tuple(getattr(v, k) for v in (msg.linear, msg.angular) for k in ('x', 'y', 'z'))
            if self.execution['mode'] == '48.2':
                # The old scalar-state monitor has no timestamp or task ID. Use
                # only post-request receipts, and never certify MCU stopping.
                self.tracker.state_time = self.abort_legacy_state
            self.tracker.command(values, now)
        # Observe task transitions in the receiver, including while the main
        # thread fsyncs evidence. A short FOLLOW must not be lost before monitor.
        # Only messages correlated after this request may advance the task.
        state_key = '/workbay_mapping/state' if self.execution['mode'] == '48.2' else '/workbay_mapping/geometry'
        if name == state_key and self.request_stamp is not None and now >= self.request_time:
            data = {'state': msg.data} if self.execution['mode'] == '48.2' else json.loads(msg.data)
            if data.get('status_stamp_ns', self.request_stamp) >= self.request_stamp:
                state = data.get('state')
                if state not in ('IDLE', 'COMPLETED', 'ABORTED'):
                    self.running_seen = True
                if state == 'ABORTED':
                    self.aborted_seen = True
        self.samples[name], self.receipts[name] = msg, now
        self.counts[name] = self.counts.get(name, 0) + 1

    def tick(self, checks=True):
        self.spin(.02)
        if checks:
            self.children()
            self.canceled()

    @synchronized
    def fresh(self, name, age):
        return name in self.receipts and 0 <= time.monotonic() - self.receipts[name] <= age

    @synchronized
    def protocol(self, armed):
        from washbot_decision.follow_debug_motion_bridge import FollowDebugMotionBridge
        link, system = self.samples.get('/base/link_state'), self.samples.get('/base/system_state')
        if not self.fresh('/base/link_state', self.link_age) or not self.fresh('/base/system_state', self.link_age):
            reject('Protocol5 receive lease expired or absent', FailureCode.READINESS_FAILED)
        age = (self.node.get_clock().now().nanoseconds - self.stamps['/base/link_state']) / 1e9
        if not -.02 <= age <= self.link_age:
            reject('Protocol5 lease expired: source header stale', FailureCode.READINESS_FAILED)
        identity = (link.boot_id, link.session_id, link.command_generation)
        if not link.boot_id or not link.session_id or not link.session_ready or not link.communication_ready or not link.transport_connected:
            reject('Protocol5 session/link not ready', FailureCode.READINESS_FAILED)
        if (system.boot_id, system.session_id_echo) != identity[:2]:
            reject('Protocol5 SystemState boot/session mismatch', FailureCode.READINESS_FAILED)
        if self.identity is not None and identity != self.identity:
            reject('Protocol5 boot/session/generation changed', FailureCode.READINESS_FAILED)
        if self.identity is None:
            self.identity = identity
        if armed:
            # Reuse the unchanged original predicate against the typed message.
            # No Node or publisher is constructed by this read-only view.
            from types import SimpleNamespace
            view = SimpleNamespace(_link=link, _rearm_state='REARM_CONFIRMED', _link_fresh=lambda _: True)
            if not FollowDebugMotionBridge._motion_allowed(view):
                reject('Existing bridge motion predicate rejected Protocol5 state', FailureCode.READINESS_FAILED)
            if not self.fresh('/washbot/follow/allow_motion', self.link_age) or not self.samples['/washbot/follow/allow_motion'].data:
                reject('Existing bridge has not confirmed allow lease', FailureCode.READINESS_FAILED)

    def wait_protocol(self, armed):
        deadline = time.monotonic() + 8.
        last = None
        while time.monotonic() < deadline:
            self.tick()
            try:
                self.protocol(armed)
                return
            except ControlError as error:
                last = error
                if (self.identity and 'mismatch' in str(error)) or 'generation changed' in str(error):
                    raise
        raise last or ControlError(FailureCode.READINESS_FAILED, 'Protocol5 startup deadline')

    @synchronized
    def protocol_evidence(self):
        return {'identity': self.identity, 'messages': {k: plain_message(self.convert(v)) for k, v in self.samples.items()
                if k in ('/base/link_state', '/base/system_state', '/washbot/follow/allow_motion')},
                'receive_ages': {k: time.monotonic() - v for k, v in self.receipts.items()},
                'hardware_acceptance': 'NOT_TESTED'}

    def verify_peer(self, node_name):
        values = self.parameters(NS + '/' + node_name, ['execution_sha256', 'reviewed_launch_arguments'])
        if (len(values) != 2 or values[0]['string_value'] != digest(self.execution)
                or json.loads(values[1]['string_value']) != self.execution['source_argv']):
            reject('Running peer backend/profile/argv mismatch', FailureCode.READINESS_FAILED)
        return {'node': NS + '/' + node_name, 'execution_sha256': values[0]['string_value'],
                'source_argv': json.loads(values[1]['string_value'])}

    def wait_stack(self):
        deadline = time.monotonic() + 8.
        while time.monotonic() < deadline:
            self.tick()
            key = '/workbay_mapping/state' if self.execution['mode'] == '48.2' else '/workbay_mapping/geometry'
            if self.fresh(key, 1.):
                return
        reject('Workbay status readiness absent', FailureCode.READINESS_FAILED)

    def nav2_readiness(self):
        # Adapt the unchanged original mode48_1_readiness contract: ACTIVE for
        # five lifecycle nodes, four actions, eight unique nodes, one gate writer.
        deadline = time.monotonic() + 8.
        state = {}
        received = {}
        actions = {}
        names = self.lifecycle_names + ('planner_server', 'waypoint_follower', 'lifecycle_manager_navigation')
        while time.monotonic() < deadline:
            self.tick()
            for name in self.lifecycle_names:
                state[name] = self.lifecycle(NS + '/' + name)
                received[name] = time.monotonic()
            actions = {n: self.action_available(NS + '/' + n, t) for n, t in (
                ('spin', 'nav2_msgs/action/Spin'), ('drive_on_heading', 'nav2_msgs/action/DriveOnHeading'),
                ('follow_path', 'nav2_msgs/action/FollowPath'), ('follow_vehicle_side', 'washbot_mode48_interfaces/action/FollowVehicleSide'))}
            graph = self.graph()
            counts = {n: graph['nodes'].count(NS + '/' + n) for n in names}
            writers = self.node.get_publishers_info_by_topic(NS + '/cmd_vel_real_test')
            owners = [(w.node_namespace, w.node_name) for w in writers]
            if any(c > 1 for c in counts.values()) or len(owners) > 1 or any(n != 'mode48_safety_gate' or ns != NS for ns, n in owners):
                reject('Nav2 duplicate server/output owner', FailureCode.READINESS_FAILED)
            if all(state[n]['id'] == 3 and time.monotonic() - received[n] < 2. for n in self.lifecycle_names) and all(actions.values()) and all(c == 1 for c in counts.values()) and len(owners) == 1:
                self.readiness_evidence = {'lifecycle': state, 'actions': actions, 'node_counts': counts, 'owners': owners}
                return
            if any(s['id'] != 3 for s in state.values()):
                reject('Nav2 lifecycle not ACTIVE', FailureCode.READINESS_FAILED)
        reject('Nav2 readiness deadline: ' + repr((state, actions)), FailureCode.READINESS_FAILED)

    def assert_health(self):
        self.tick()
        self.protocol(armed=True)
        key = '/workbay_mapping/state' if self.execution['mode'] == '48.2' else '/workbay_mapping/geometry'
        if not self.fresh(key, 1.):
            reject('Workbay monitor data expired', FailureCode.READINESS_FAILED)

    def request_start(self):
        with self._samples_lock:
            self.request_stamp = self.node.get_clock().now().nanoseconds
            self.request_time = time.monotonic()
            self.running_seen = self.aborted_seen = False
        self.start_response = self.call(NS + '/workbay_mapping/start', 'std_srvs/srv/Trigger')
        if self.start_response.get('success') is not True:
            reject('Task service rejected: ' + self.start_response.get('message', ''), FailureCode.READINESS_FAILED)

    @synchronized
    def status_evidence(self):
        if self.execution['mode'] == '48.2':
            return {'state': self.samples['/workbay_mapping/state'].data,
                    'identity': self.identity, 'correlation': 'post-request receipt; legacy state has no task UUID'}
        return json.loads(self.samples['/workbay_mapping/geometry'].data)

    def monitor(self):
        deadline = time.monotonic() + 6.
        while time.monotonic() < deadline:
            self.assert_health()
            with self._samples_lock:
                data = self.status_evidence()
                key = '/workbay_mapping/state' if self.execution['mode'] == '48.2' else '/workbay_mapping/geometry'
                received = self.receipts[key]
                running_seen, aborted_seen = self.running_seen, self.aborted_seen
            if received < self.request_time or data.get('status_stamp_ns', self.request_stamp) < self.request_stamp:
                continue
            state = data.get('state')
            if aborted_seen or state == 'ABORTED':
                reject('Task reported ABORTED', FailureCode.READINESS_FAILED)
            if state == 'COMPLETED' and running_seen:
                return
        reject('Workbay monitor deadline', FailureCode.TIMEOUT)

    def abort_confirm(self):
        # Do not require a valid lease or live task process in the unwind path.
        with self._samples_lock:
            self.tracker = self.abort_type(self.node.get_clock().now().nanoseconds)
            self.abort_legacy_state = None
        response = self.call(NS + '/workbay_mapping/abort', 'std_srvs/srv/Trigger')
        with self._samples_lock:
            self.tracker.service_success = response.get('success') is True
        deadline = time.monotonic() + 2.
        while time.monotonic() < deadline:
            self.tick(checks=False)
            with self._samples_lock:
                if self.tracker.confirmed(time.monotonic()):
                    return {'response': response, 'zero_count': self.tracker.zero_count,
                            'status': self.status_evidence(), 'hardware_stop': 'NOT_TESTED'}
        reject('Abort response/new ABORTED/three fresh zero commands not confirmed', FailureCode.CLEANUP_FAILED)


def correlate_real_completion(mode, status, expected_task, source_context):
    """Real completion requires request identity; legacy strings cannot prove it."""
    if not isinstance(status,dict) or not expected_task:
        return {'status':'UNVERIFIED_COMPLETION','reason':'TASK_UUID_NOT_OBSERVED_OR_REQUEST_NOT_BOUND'}
    if status.get('task_uuid')!=expected_task or not source_context or status.get('source_context')!=source_context:
        return {'status':'UNVERIFIED_COMPLETION','reason':'TASK_OR_SOURCE_CONTEXT_MISMATCH'}
    if status.get('state')!='COMPLETED':return {'status':'NOT_COMPLETED'}
    # Existing 48.2 publishes String without a request UUID. Never promote it
    # using a receive timestamp or a previously observed RUNNING string.
    if mode=='48.2':return {'status':'UNVERIFIED_COMPLETION','reason':'48.2_PRODUCER_HAS_NO_REVIEWED_UUID_CONTRACT'}
    return {'status':'UNVERIFIED_COMPLETION','reason':'REAL_REQUEST_TO_PRODUCER_IDENTITY_BINDING_NOT_IMPLEMENTED','physical_stop':'NOT_TESTED'}


def observe_controller_preparation(ros, relation, resolved):
    """Read actual existing parameter/services, never fake contract digests."""
    from washbot_debug_control.navigation_runtime import verify_parameters
    parameters=verify_parameters(ros,resolved) if resolved.get('nodes') else {}
    graph=ros.graph()
    expected={'/workbay_mapping/start':'std_srvs/srv/Trigger','/workbay_mapping/abort':'std_srvs/srv/Trigger'}
    services={name:typ in graph['services'].get(name,[]) for name,typ in expected.items()}
    measured=ros.observe({'/workbay_mapping/state':'std_msgs/msg/String',
                          '/workbay_mapping/geometry':'std_msgs/msg/String'},relation['observation_seconds'])
    return {'mode':relation['mode'],'parameters':parameters,'task_services':services,'state_observations':measured,
        'software_interfaces':'OBSERVED' if all(services.values()) else 'INTERFACES_NOT_READY',
        'task_request':'NOT_SENT','motion_authorization':'NOT_GRANTED',
        'completion':correlate_real_completion(relation['mode'],None,None,None),
        'readiness_lease':'NOT_GRANTED_WITHOUT_REAL_SENSOR_PROTOCOL_IDENTITY',
        'abort_confirmation':'NOT_EXERCISED_NO_TASK; response alone is not physical stop',
        'physical_stop':'NOT_TESTED'}
