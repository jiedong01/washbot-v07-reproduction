"""P6-only base owner lifecycle for menu 2."""
import os
from pathlib import Path
import re

from .environment import process_sources
from .manual import control_lock
from .model import ControlError, FailureCode


_P6_NAMES = (
    '/base/p6/v1/session', '/base/p6/v1/session_state', '/base/p6/v1/motion_intent',
    '/base/p6/v1/motion_state', '/base/p6/v1/device_submit', '/base/p6/v1/device_state',
    '/base/p6/v1/device_result', '/base/p6/v1/diagnostics', '/wheel/odom',
    '/imu/data', '/rosout', '/parameter_events',
)


def ros_namespace():
    value = os.environ.get('ROS_NAMESPACE', '').strip()
    if value in ('', '/'):
        return ''
    if not re.fullmatch(r'/(?:[A-Za-z_][A-Za-z0-9_]*)(?:/[A-Za-z_][A-Za-z0-9_]*)*', value):
        raise ValueError('ROS_NAMESPACE must be a canonical absolute namespace')
    return value


def p6_ros_args(namespace):
    if not namespace:
        return []
    args = ['-r', '__ns:=' + namespace]
    for name in _P6_NAMES:
        args += ['-r', name + ':=' + namespace + name]
    return args


def ensure_p6_driver(supervisor, root, config):
    from ament_index_python.packages import get_package_prefix
    from .supervisor.ownership import inspect_pid

    prefix = Path(get_package_prefix('washbot_base_driver')).resolve()
    binary = (prefix / 'lib/washbot_base_driver/base_driver_node').resolve()
    source = Path(root) / 'src/washbot_base_driver/config/base_driver_protocol6_rc1.yaml'
    installed = prefix / 'share/washbot_base_driver/config/base_driver_protocol6_rc1.yaml'
    if not binary.is_file() or source.read_bytes() != installed.read_bytes():
        raise ValueError('P6 底盘程序或配置与候选安装不一致')
    with control_lock('base'):
        owners = [p for p in process_sources()
                  if any(Path(a).name == 'base_driver_node' for a in p.get('argv', [])[:3])]
        if len(owners) > 1:
            raise ControlError(FailureCode.SAFETY_NOT_READY, '存在多个底盘驱动')
        if owners:
            pid = owners[0]['pid']
            if Path('/proc').joinpath(str(pid), 'exe').resolve() != binary:
                raise ControlError(FailureCode.SAFETY_NOT_READY, '运行中的底盘驱动并非候选 P6 程序')
            supervisor.reuse('base_driver', inspect_pid(pid))
            return {'owner': 'existing', 'pid': pid, 'binary': str(binary)}
        state_dir = config.applied.owner_state_dir
        if not state_dir:
            raise ControlError(FailureCode.DEPENDENCY_MISSING,
                               'P6 驱动未运行；请先配置已初始化的 owner_state_dir')
        path = Path(state_dir)
        if not path.is_absolute() or not path.is_dir():
            raise ValueError('owner_state_dir 必须是已初始化的绝对目录')
        command = [str(binary), '--ros-args', '--params-file', str(installed),
                   '-p', 'state_dir:=' + str(path), *p6_ros_args(ros_namespace())]
        supervisor.start('base_driver', command, os.environ.copy(), shutdown_timeout=2.)
        return {'owner': 'session', 'binary': str(binary), 'state_dir': str(path)}

