"""Validate the existing driver's manual heading configuration."""
import math


_EXTRA_PARAMETERS = (
    'valid_ms', 'imu_stale_threshold_ms', 'base_state_topic', 'base_link_state_topic',
    'system_state_topic', 'imu_topic', 'diagnostics_topic', 'mode_command_topic',
    'communication_rearm_ack_topic',
)


def prepare_heading_driver(base, extra):
    if not isinstance(base, dict) or not isinstance(extra, dict):
        raise ValueError('driver parameters unavailable')
    values = {**base, **extra}
    integers = ('state_timeout_ms', 'system_state_timeout_ms', 'cmd_timeout_ms',
                'valid_ms', 'imu_stale_threshold_ms', 'stopped_confirm_frames')
    if any(type(values.get(key)) is not int or values[key] <= 0 for key in integers):
        raise ValueError('driver timing or stopped-frame count unavailable')
    if (values['state_timeout_ms'] > 200 or values['system_state_timeout_ms'] > 300
            or values['imu_stale_threshold_ms'] > 200 or not 50 <= values['valid_ms'] <= 300
            or values['cmd_timeout_ms'] < values['valid_ms'] + 20):
        raise ValueError('driver freshness or command lease is incompatible')
    for key in ('stopped_linear_threshold', 'stopped_angular_threshold'):
        value = values.get(key)
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError('driver stopped thresholds unavailable')
    names = {'command': '/base/heading_command', 'receipt': '/base/heading_stop_receipt',
             'base': values.get('base_state_topic'), 'link': values.get('base_link_state_topic'),
             'system': values.get('system_state_topic'), 'imu': values.get('imu_topic'),
             'diagnostics': values.get('diagnostics_topic'), 'mode': values.get('mode_command_topic'),
             'rearm': values.get('communication_rearm_ack_topic')}
    if (any(not isinstance(name, str) or not name.startswith('/') or len(name) < 2
            for name in names.values()) or len(set(names.values())) != len(names)):
        raise ValueError('driver topics unavailable or conflicting')
    return values, names


def query_heading_driver(root):
    """Inspect an already-running driver; never mutate its ROS parameters."""
    from .manual import driver
    from .model import ControlError, FailureCode
    from .readiness.ros import RosAdapter
    base, source = driver(root)
    allow = {('/base_driver_node/get_parameters', 'rcl_interfaces/srv/GetParameters')}
    with RosAdapter(read_only=True, service_allowlist=allow, timeout=3) as ros:
        ros.spin(.3)
        rows = ros.parameters('/base_driver_node', list(_EXTRA_PARAMETERS))
        fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value'}
        extra = {name: row.get(fields.get(row.get('type'), ''))
                 for name, row in zip(_EXTRA_PARAMETERS, rows)}
        values, topics = prepare_heading_driver(base, extra)
        if ros.node.get_publishers_info_by_topic(topics['command']):
            raise ControlError(FailureCode.SAFETY_NOT_READY, '已有航向命令控制者')
        subscribers = ros.node.get_subscriptions_info_by_topic(topics['command'])
        if len(subscribers) != 1 or subscribers[0].node_name != 'base_driver_node':
            raise ControlError(FailureCode.SAFETY_NOT_READY, '底盘航向命令入口不可用或不唯一')
    return values, topics, source
