"""Lazy Humble observations and an explicitly isolated fake-action transport."""
import time
import math
from collections import defaultdict
from ..model import CheckResult, CheckStatus, ControlError, FailureCode


def plain_message(value):
    """Humble conversion returns nested OrderedDicts; YAML needs plain values."""
    if isinstance(value, dict):
        return {key: plain_message(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [plain_message(item) for item in value]
    return value


class RosAdapter:
    def __init__(self, timeout=5.0, namespace='/washbot_debug', service_allowlist=None, read_only=False):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ControlError(FailureCode.CONFIG_ERROR, 'Timeout must be finite and positive')
        self.timeout = timeout
        self.namespace = namespace
        self.service_allowlist = service_allowlist
        self.read_only = read_only
        self.node = self.context = None
        self.executor = None

    def __enter__(self):
        try:
            import rclpy
            from rclpy.context import Context
            from rclpy.node import Node
            from rclpy.executors import SingleThreadedExecutor
            from rosidl_runtime_py.utilities import get_message, get_service, get_action
            from rosidl_runtime_py.convert import message_to_ordereddict
            from rosidl_runtime_py.set_message import set_message_fields
        except ImportError as error:
            raise ControlError(FailureCode.DEPENDENCY_MISSING, 'NOT_AVAILABLE: ROS Python dependencies') from error
        self.rclpy, self.get_message, self.get_service, self.get_action = rclpy, get_message, get_service, get_action
        self.convert, self.set_fields = message_to_ordereddict, set_message_fields
        self.context = Context()
        rclpy.init(context=self.context)
        try:
            self.node = Node('washbot_debug_runtime', namespace=self.namespace, context=self.context,
                             enable_rosout=not self.read_only, start_parameter_services=not self.read_only)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
        except Exception:
            self.__exit__(None, None, None)
            raise
        return self

    def __exit__(self, *args):
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None:
            self.context.shutdown()

    def spin(self, duration):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            # Humble reuses its ready-callback iterator only for identical arguments.
            self.executor.spin_once(timeout_sec=0.005)

    def call(self, name, type_name, fields=None):
        if self.service_allowlist is not None and (name, type_name) not in self.service_allowlist:
            raise ControlError(FailureCode.CONFIG_ERROR, 'Service outside explicit endpoint allowlist')
        typ = self.get_service(type_name)
        client = self.node.create_client(typ, name)
        future = None
        try:
            if not client.wait_for_service(timeout_sec=self.timeout):
                raise ControlError(FailureCode.DEPENDENCY_MISSING, f'NOT_AVAILABLE: service {name}')
            request = typ.Request()
            self.set_fields(request, fields or {})
            future = client.call_async(request)
            self.executor.spin_until_future_complete(future, timeout_sec=self.timeout)
            if not future.done():
                future.cancel()
                raise ControlError(FailureCode.TIMEOUT, f'Service timeout: {name}')
            if future.cancelled() or future.exception() is not None or future.result() is None:
                raise ControlError(FailureCode.READINESS_FAILED, f'Service response unavailable: {name}')
            return plain_message(self.convert(future.result()))
        finally:
            # cancel() marks a real rclpy Future done immediately. Always remove
            # the pending request rather than testing done() after cancellation.
            if future is not None:
                client.remove_pending_request(future)
            self.node.destroy_client(client)

    def graph(self):
        self.spin(.2)
        topics = {}
        for name, types in self.node.get_topic_names_and_types():
            topics[name] = {'types': types, 'publishers': self.node.count_publishers(name),
                            'subscribers': self.node.count_subscribers(name),
                            'publisher_nodes': [f'{p.node_namespace.rstrip("/")}/{p.node_name}' for p in self.node.get_publishers_info_by_topic(name)]}
        return {'nodes': [f'{namespace.rstrip("/")}/{name}' for name, namespace in self.node.get_node_names_and_namespaces()],
                'topics': topics, 'services': dict(self.node.get_service_names_and_types())}

    def observe(self, topics, duration=1.0, before=None, transient_topics=()):
        """topics: {absolute name: ROS message type}; receive-time metrics only."""
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
        if not math.isfinite(duration) or duration <= 0:
            raise ControlError(FailureCode.CONFIG_ERROR, 'Observation duration must be finite and positive')
        arrivals, messages, subscriptions = defaultdict(list), {}, []
        headers = {}
        header_sequences=defaultdict(list)
        gids=defaultdict(set)
        endpoint_before={name:sorted(bytes(ep.endpoint_gid).hex() for ep in self.node.get_publishers_info_by_topic(name)) for name in topics}
        started_wall=time.time();started_monotonic=time.monotonic()
        try:
            for name, type_name in topics.items():
                def make_callback(topic):
                    def callback(message, info):
                        raw_gid=info.get('publisher_gid') if isinstance(info,dict) else getattr(info,'publisher_gid',None)
                        if raw_gid is not None:gids[topic].add(bytes(raw_gid).hex())
                        arrivals[topic].append(time.monotonic())
                        messages[topic] = plain_message(self.convert(message))
                        stamp = getattr(getattr(message, 'header', None), 'stamp', None)
                        if stamp is not None:header_sequences[topic].append(stamp.sec*1000000000+stamp.nanosec)
                        headers[topic] = {'header_stamp_ns': None if stamp is None else stamp.sec * 1000000000 + stamp.nanosec,
                                          'receive_ros_time_ns': self.node.get_clock().now().nanoseconds,
                                          'receive_wall_time_ns': time.time_ns(),
                                          'use_sim_time': self.node.get_parameter('use_sim_time').value,
                                          'header_age_sec': None,
                                          'header_clock_provenance': 'UNKNOWN'}
                    return callback
                callback=make_callback(name)
                qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE) if name in transient_topics else qos_profile_sensor_data
                subscription=self.node.create_subscription(self.get_message(type_name), name, lambda message:None, qos)
                subscriptions.append((subscription,callback))
            if before is not None:
                before()
            self.take_samples(subscriptions,duration)
            now = time.monotonic()
            return {name: {'samples': len(arrivals[name]), 'rate_hz': (len(arrivals[name])-1)/(arrivals[name][-1]-arrivals[name][0]) if len(arrivals[name]) > 1 and arrivals[name][-1] > arrivals[name][0] else None,
                           'age_sec': now-arrivals[name][-1] if arrivals[name] else None,
                           'measurement': 'local_receive_time', 'timeout_clock': 'monotonic',
                           'publisher_gids': sorted(gids[name]),
                           'endpoint_gids_before':endpoint_before[name],
                           'window': {'start_wall':started_wall,'end_wall':time.time(),'start_monotonic':started_monotonic,'end_monotonic':now},
                           'duplicate_or_reversed_headers':sum(b<=a for a,b in zip(header_sequences[name],header_sequences[name][1:])),
                           'header_age_at_end_sec': (time.time()-header_sequences[name][-1]/1e9) if header_sequences[name] else None,
                           'timestamps': headers.get(name), 'message': messages.get(name)} for name in topics}
        finally:
            for subscription,_ in subscriptions:
                self.node.destroy_subscription(subscription)

    def take_samples(self, subscriptions, duration):
        """Preserve real DDS MessageInfo on this Humble executor (which drops it).

        Do not spin an executor while these subscriptions are being taken. The
        same primitive is used by real read-only and isolated observations.
        """
        deadline=time.monotonic()+duration
        metadata_fields=set()
        while time.monotonic()<deadline:
            for subscription,callback in subscriptions:
                with subscription.handle:
                    pair=subscription.handle.take_message(subscription.msg_type,False)
                if pair is not None:
                    if isinstance(pair[1],dict):metadata_fields.update(pair[1])
                    callback(*pair)
            time.sleep(.002)
        return metadata_fields

    def lifecycle(self, node_name):
        return self.call(node_name.rstrip('/')+'/get_state', 'lifecycle_msgs/srv/GetState')['current_state']

    def parameters(self, node_name, names):
        return self.call(node_name.rstrip('/')+'/get_parameters', 'rcl_interfaces/srv/GetParameters', {'names': names})['values']

    def action_available(self, name, type_name):
        from rclpy.action import ActionClient
        client = ActionClient(self.node, self.get_action(type_name), name)
        try:
            return client.wait_for_server(timeout_sec=self.timeout)
        finally:
            client.destroy()

    def isolated_action(self, name, type_name, fields, *, domain_id):
        """Test-only transport requiring an explicitly declared isolated domain.

        Domain isolation does not isolate hardware. The caller must supply only
        reviewed fake servers in this reserved namespace and verify that the
        declared domain is not production; no CLI exposes this method.
        """
        import os
        if (not 1 <= domain_id <= 232 or os.environ.get('ROS_DOMAIN_ID') != str(domain_id)
                or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
                or not name.startswith('/washbot_debug_test/')):
            raise ControlError(FailureCode.CONFIG_ERROR, 'Isolated fake action boundary not satisfied')
        from rclpy.action import ActionClient
        typ = self.get_action(type_name)
        client = ActionClient(self.node, typ, name)
        try:
            if not client.wait_for_server(timeout_sec=self.timeout):
                raise ControlError(FailureCode.DEPENDENCY_MISSING, 'NOT_AVAILABLE: fake action')
            goal = typ.Goal()
            self.set_fields(goal, fields)
            future = client.send_goal_async(goal)
            self.executor.spin_until_future_complete(future, timeout_sec=self.timeout)
            if not future.done():
                raise ControlError(FailureCode.CLEANUP_FAILED, 'Goal response timeout; acceptance/cancellation UNKNOWN')
            handle = future.result()
            if not handle.accepted:
                raise ControlError(FailureCode.READINESS_FAILED, 'Fake action rejected')
            result = handle.get_result_async()
            self.executor.spin_until_future_complete(result, timeout_sec=self.timeout)
            if not result.done():
                cancel = handle.cancel_goal_async()
                self.executor.spin_until_future_complete(cancel, timeout_sec=self.timeout)
                if not cancel.done() or cancel.result() is None or not cancel.result().goals_canceling:
                    raise ControlError(FailureCode.CLEANUP_FAILED, 'Fake action cancellation not acknowledged')
                self.executor.spin_until_future_complete(result, timeout_sec=self.timeout)
                if not result.done() or result.result().status != 5:
                    raise ControlError(FailureCode.CLEANUP_FAILED, 'Fake action terminal cancellation not observed')
                raise ControlError(FailureCode.TIMEOUT, 'Fake action timed out and was canceled')
            if result.result().status != 4:
                raise ControlError(FailureCode.READINESS_FAILED, 'Fake action did not succeed')
            return plain_message(self.convert(result.result().result))
        finally:
            client.destroy()

    def tf_available(self, edges):
        from tf2_ros import Buffer, TransformListener
        from rclpy.time import Time
        buffer = Buffer(node=self.node)
        listener = TransformListener(buffer, self.node)
        try:
            self.spin(self.timeout)
            return {f'{parent}->{child}': buffer.can_transform(parent, child, Time()) for parent, child in edges}
        finally:
            listener.unregister()


def observe_runtime(request, factory=RosAdapter):
    """Returns measured facts; caller's existing checker owns acceptance limits."""
    try:
        with factory() as ros:
            data = ros.graph()
            if request.get('topics'):
                data['observations'] = ros.observe(request['topics'], request.get('duration', 1.0))
            data['lifecycle'] = {name: ros.lifecycle(name) for name in request.get('lifecycle', [])}
            data['parameters'] = {name: ros.parameters(name, names) for name, names in request.get('parameters', {}).items()}
            data['actions'] = {name: ros.action_available(name, typ) for name, typ in request.get('actions', {}).items()}
            if request.get('tf'):
                data['tf'] = ros.tf_available(request['tf'])
            return CheckResult('runtime_observation', CheckStatus.PASS, 'Observation collected; not motion authorization', data)
    except ControlError as error:
        return CheckResult('runtime_observation', CheckStatus.SKIP if error.code == FailureCode.DEPENDENCY_MISSING else CheckStatus.FAIL, error.reason)
    except ImportError:
        return CheckResult('runtime_observation', CheckStatus.SKIP, 'NOT_AVAILABLE: requested ROS interface type')
    except (RuntimeError, ValueError, TypeError, KeyError, AttributeError) as error:
        return CheckResult('runtime_observation', CheckStatus.FAIL,
                           'ROS observation failed: ' + type(error).__name__)
