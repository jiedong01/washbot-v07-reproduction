"""Menu-facing lifecycle for one Protocol 5 web manual session."""
import math
import threading
import time

from .manual_web_workflow import run_web_session


class BackgroundExecutor:
    """Keep ROS feedback flowing while menu/session persistence is synchronous."""
    def __init__(self, executor):
        self._executor = executor
        self._stopped = threading.Event()
        self._thread = None
        self._error = None
        self._reported = False
        self._shutting_down = False

    def start(self):
        if self._thread is not None:
            raise RuntimeError('ROS executor already started')
        def spin():
            try:
                self._executor.spin()
            except BaseException as error:
                self._error = error
            finally:
                self._stopped.set()
        self._thread = threading.Thread(target=spin, name='washbot-manual-ros', daemon=True)
        self._thread.start()

    def spin_once(self, timeout_sec):
        if self._thread is None or timeout_sec < 0:
            raise ValueError('invalid ROS executor wait')
        self._stopped.wait(timeout_sec)
        if self._stopped.is_set() and not self._shutting_down:
            self._reported = True
            raise RuntimeError('ROS executor stopped unexpectedly') from self._error

    def shutdown(self):
        if self._thread is None:
            return
        self._shutting_down = True
        stopped = self._executor.shutdown(timeout_sec=2.)
        self._thread.join(timeout=2.)
        if not stopped or self._thread.is_alive():
            raise RuntimeError('ROS executor did not stop cleanly')
        if self._error is not None and not self._reported:
            raise RuntimeError('ROS executor failed') from self._error

    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()


class ManualWebControl:
    def __init__(self, bridge, executor, terminal, config, *, clock=time.monotonic,
                 driver_alive=lambda: True):
        self.bridge, self.executor, self.terminal, self.config = bridge, executor, terminal, config
        self._clock, self._driver_alive = clock, driver_alive
        self._initialized = False

    def initialize(self, timeout_s=12.):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError('无效的手控初始化时限')
        deadline = self._clock() + timeout_s
        while self._clock() < deadline:
            if not self._driver_alive():
                raise RuntimeError('底盘驱动已退出')
            self.executor.spin_once(timeout_sec=.02)
            if self.terminal.poll() in ('closed', 'q'):
                raise RuntimeError('终端已退出，手控初始化取消')
            if self.bridge.initialize_step():
                self._initialized = True
                return
        raise RuntimeError('底盘手控初始化超时：身份、模式、停稳或安全反馈不可用')

    def ready(self):
        return self._initialized and not self.bridge.failure and self.bridge.feedback() is not None

    def stop(self, timeout_s):
        return self.bridge.stop_and_confirm(self.executor, timeout_s)

    def run(self):
        if not self.ready():
            raise RuntimeError('手控尚未通过初始化')
        values = self.bridge.values
        feedback_timeout = min(values['state_timeout_ms'], values['imu_stale_threshold_ms']) / 1000.
        return run_web_session(self.bridge, self.executor, self.config, self.terminal,
                               feedback_timeout_s=feedback_timeout, clock=self._clock)


def open_web_control(root, config, terminal, supervisor, *, namespace=None):
    """Create the one ROS owner after verifying the already-running driver."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from .manual_ros_bridge import ManualRosBridge
    from .manual_ros_startup import query_heading_driver

    values, topics, source = query_heading_driver(root)
    context = Context()
    rclpy.init(args=[], context=context)
    executor = node = pump = None
    try:
        node = Node('washbot_web_manual', context=context, namespace=namespace,
                    start_parameter_services=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        bridge = ManualRosBridge(node, values, stop_timeout_s=config.applied.stop_timeout_s,
                                 topics=topics)
        pump = BackgroundExecutor(executor)
        pump.start()
        control = ManualWebControl(bridge, pump, terminal, config,
                                   driver_alive=lambda: supervisor.poll('base_driver') is None)
        return control, {'driver': source, 'parameters': values}, (context, node, pump)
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


def close_web_control(resources):
    context, node, pump = resources
    try:
        pump.shutdown()
    finally:
        try:
            # Do not destroy a node while its executor callback is still running.
            if not pump.is_alive():
                node.destroy_node()
        finally:
            if context.ok():
                context.shutdown()


def open_manual_config(root):
    """Open the user's per-machine configuration without replacing their edits."""
    import os
    from pathlib import Path
    from ament_index_python.packages import get_package_prefix
    from .manual_config import open_user_config

    root = Path(root).resolve()
    prefix = Path(get_package_prefix('washbot_debug_control')).resolve()
    if not prefix.is_relative_to((root / 'install_v2').resolve()):
        raise ValueError('手控包未从候选安装加载')
    source = root / 'src/washbot_debug_control/config/manual_heading.yaml'
    default = prefix / 'share/washbot_debug_control/config/manual_heading.yaml'
    if source.read_bytes() != default.read_bytes():
        raise ValueError('手控默认配置与候选安装不一致')
    directory = Path(os.environ.get('XDG_CONFIG_HOME') or Path.home() / '.config').expanduser()
    if not directory.is_absolute():
        raise ValueError('XDG_CONFIG_HOME 必须是绝对路径')
    # The candidate can be a symlink-install; copy only from the verified source
    # so the regular-file checks still reject symlinked runtime configuration.
    return open_user_config(source, directory / 'washbot/manual_heading.yaml')
