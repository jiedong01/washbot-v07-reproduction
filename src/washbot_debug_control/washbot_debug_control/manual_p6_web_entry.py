"""Menu-facing lifecycle for the P6 web manual workflow."""
import math
from pathlib import Path
import time

from .manual_p6_config import open_p6_user_config
from .manual_p6_control import ManualP6Control
from .manual_p6_diagnostics import P6ReadinessError, diagnostic_event
from .manual_p6_driver import p6_ros_args, ros_namespace
from .manual_web_entry import BackgroundExecutor, close_web_control
from .manual_web_workflow import ManualWebSessionFailure, run_web_session


class P6WebControl:
    def __init__(self, bridge, executor, terminal, config, driver_alive):
        self.bridge, self.executor, self.terminal, self.config = bridge, executor, terminal, config
        self._driver_alive = driver_alive
        self.machine = ManualP6Control(bridge.publish,
                                       timeout_ms=config.applied.input_timeout_ms,
                                       stop_timeout_s=config.applied.stop_timeout_s,
                                       clock_ns=time.monotonic_ns,
                                       timeout_stop_request=getattr(bridge, 'timeout_stop_request', None))
        self._initialized = False
        self._last_result = None

    def initialize(self, timeout_s=12.):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('无效的手控初始化时限')
        deadline = time.monotonic() + timeout_s
        mapping_health = getattr(self, 'mapping_health', None)
        open_ready = getattr(self, 'mapping_open_ready', None)
        while time.monotonic() < deadline:
            if not self._driver_alive():
                raise P6ReadinessError('p6_owner_exited', 'P6 底盘驱动已退出')
            self.executor.spin_once(timeout_sec=.02)
            if self.terminal.poll() in ('closed', 'q'):
                raise P6ReadinessError('terminal_closed', '终端已退出，手控初始化取消')
            if mapping_health is not None and (open_ready is None or not self.bridge.open_requested):
                mapping_health()
            bridge_ready = self.bridge.initialize_step()
            if open_ready is not None and self.bridge.open_requested:
                if not open_ready(self.bridge.acquired_identity):
                    continue
            if bridge_ready:
                self.machine.observe(self.bridge.view())
                if self.machine.status()['ready']:
                    self._initialized = True
                    return
        raise P6ReadinessError('p6_readiness_timeout', 'P6 手控初始化超时：当前会话、健康或运动状态不可用')

    def ready(self):
        if not self._initialized or not self._driver_alive() or self.bridge.check():
            return False
        self.machine.observe(self.bridge.view())
        return self.machine.status()['ready']

    def run(self, event_sink=None, *, diagnostics=None, observe_owner=None):
        if not self.ready():
            raise P6ReadinessError('p6_readiness_lost', 'P6 手控尚未通过初始化')
        try:
            self._last_result = run_web_session(
                self.bridge, self.executor, self.config, self.terminal,
                machine=self.machine, event_sink=event_sink,
                diagnostics=diagnostics, observe_owner=observe_owner,
                health_check=getattr(self, 'mapping_health', None),
                mapping_spin=getattr(self, 'mapping_spin', None))
        except ManualWebSessionFailure as error:
            if error.result['outcome'] == 'stopped' and error.result.get('release') == 'released':
                self._last_result = error.result
            raise
        return self._last_result

    @property
    def last_result(self):
        return self._last_result

    def record_cleanup_stop(self, log):
        controller = self.machine.diagnosis()
        stop = self.bridge.stop_evidence(controller, self._cleanup_started_ns)
        log(diagnostic_event(
            'stop_result', 'manual_p6_control', 'stopping', 'stop_unconfirmed', 'cleanup',
            boot_id=stop['boot_id'], p6_session_id=stop['p6_session_id'], request_id=stop['request_id'],
            stop_pending=controller['stop_pending'], stop_confirmed=False,
            failure_detail={'controller': controller, 'stop': stop}))

    def stop(self, timeout_s):
        if self._last_result is not None:
            return self._last_result['outcome'] == 'stopped'
        self._cleanup_started_ns = time.monotonic_ns()
        if not self.bridge.handle:
            return False
        self.machine.end('cleanup')
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.02)
            self.machine.observe(self.bridge.view())
            self.machine.tick()
            if self.machine.status()['stopped_confirmed']:
                break
        stopped = self.machine.status()['stopped_confirmed']
        self.bridge.begin_release()
        release_deadline = time.monotonic() + timeout_s
        while time.monotonic() < release_deadline:
            self.executor.spin_once(timeout_sec=.02)
            result = self.bridge.release_step()
            if result != 'pending':
                return bool(stopped and result == 'released')
        return False


def open_p6_web_control(root, config, terminal, supervisor):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from .manual_p6_ros_bridge import P6RosBridge

    namespace = ros_namespace()
    context = Context()
    args = ['--ros-args', *p6_ros_args(namespace)] if namespace else []
    rclpy.init(args=args, context=context)
    executor = node = pump = None
    try:
        node = Node('washbot_web_manual', context=context,
                    namespace=namespace or None, start_parameter_services=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        bridge = P6RosBridge(node, feedback_timeout_s=config.applied.feedback_timeout_s)
        pump = BackgroundExecutor(executor)
        pump.start()
        control = P6WebControl(bridge, pump, terminal, config,
                               driver_alive=lambda: supervisor.poll('base_driver') is None)
        return control, (context, node, pump)
    except BaseException:
        try:
            if pump is not None:
                pump.shutdown()
            elif executor is not None:
                executor.shutdown()
        finally:
            try:
                if node is not None and (pump is None or not pump.is_alive()):
                    node.destroy_node()
            finally:
                if context.ok():
                    context.shutdown()
        raise


def open_p6_manual_config(root):
    from ament_index_python.packages import get_package_prefix

    root = Path(root).resolve()
    prefix = Path(get_package_prefix('washbot_debug_control')).resolve()
    if not prefix.is_relative_to((root / 'install_v2').resolve()):
        raise ValueError('手控包未从候选安装加载')
    return open_p6_user_config(Path('/home/sunrise/.config/washbot/manual_p6.yaml'))
