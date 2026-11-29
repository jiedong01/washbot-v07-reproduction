"""rclpy bridge with an independent executor and a thread-safe state cache."""

import logging
from threading import Event, Thread
from typing import Any, Optional, Sequence

from .command_bridge import (
    CommandResult,
    ProductCommandAdapter,
    RclpyProductCommandAdapter,
    UnavailableProductCommandAdapter,
)
from .config import ApiConfig
from .ros_mapper import RobotStateMappingError, map_robot_state_message
from .schemas import GotoWaypointRequest, StartTaskRequest
from .state_cache import LatestStateCache


LOGGER = logging.getLogger(__name__)

try:  # rclpy is only importable in the ROS2 Python environment.
    import rclpy
    from rclpy.executors import (
        ExternalShutdownException,
        SingleThreadedExecutor,
    )
except Exception:  # pragma: no cover - exercised on non-ROS test hosts.
    rclpy = None
    ExternalShutdownException = RuntimeError
    SingleThreadedExecutor = None


class RosBridge:
    """Own the ROS node/executor and expose only product-level operations."""

    def __init__(
        self,
        config: ApiConfig,
        *,
        state_cache: Optional[LatestStateCache] = None,
        command_adapter: Optional[ProductCommandAdapter] = None,
        ros_args: Optional[Sequence[str]] = None,
    ) -> None:
        self.config = config
        self.state_cache = state_cache or LatestStateCache()
        self._command_adapter_injected = command_adapter is not None
        self.command_adapter = (
            command_adapter or UnavailableProductCommandAdapter()
        )
        self.ros_ready = False
        self.state_subscription_ready = False
        self.task_client_ready = False
        self.waypoint_client_ready = False
        self._node: Any = None
        self._executor: Any = None
        self._spin_thread: Optional[Thread] = None
        self._stop_requested = Event()
        self._owns_rclpy_context = False
        self._started = False
        self._ros_args = list(ros_args) if ros_args else None

    def start(self) -> None:
        """Start the node and its one executor thread."""
        if self._started:
            return
        self._started = True
        if rclpy is None or SingleThreadedExecutor is None:
            LOGGER.warning(
                'rclpy is unavailable; ROS bridge remains not ready'
            )
            return

        try:
            if not rclpy.ok():
                rclpy.init(args=self._ros_args)
                self._owns_rclpy_context = True
            self._node = rclpy.create_node('washbot_api')
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._create_robot_state_subscription()
            if not self._command_adapter_injected:
                try:
                    self.command_adapter = RclpyProductCommandAdapter(
                        self._node,
                        timeout_s=self.config.ros_command_timeout_s,
                    )
                    self.task_client_ready = True
                    self.waypoint_client_ready = True
                    LOGGER.info('Product task/waypoint clients created')
                except (ImportError, AttributeError, RuntimeError):
                    LOGGER.warning(
                        'product ROS service types are unavailable; '
                        'commands remain fail-closed',
                        exc_info=True,
                    )
            self._spin_thread = Thread(
                target=self._spin,
                name='washbot-api-ros-executor',
                daemon=True,
            )
            self._spin_thread.start()
            self.ros_ready = True
            LOGGER.info(
                'ROS bridge ready; state_subscription_ready=%s',
                self.state_subscription_ready,
            )
        except Exception:
            LOGGER.exception(
                'failed to start ROS bridge; API remains fail-closed'
            )
            self._cleanup_ros()

    def _create_robot_state_subscription(self) -> None:
        """Subscribe only to RobotState when the product interface exists."""
        try:
            from washbot_msgs.msg import RobotState as RosRobotState
        except (ImportError, AttributeError):
            LOGGER.warning(
                'washbot_msgs/RobotState is missing; no fallback aggregation '
                'from /base/state or /system/state will be created'
            )
            return

        self._node.create_subscription(
            RosRobotState,
            self.config.robot_state_topic,
            self._robot_state_callback,
            10,
        )
        self.state_subscription_ready = True
        LOGGER.info(
            'RobotState subscription ready on %s',
            self.config.robot_state_topic,
        )

    def _robot_state_callback(self, message: Any) -> None:
        """Map the message and update the cache; perform no network I/O."""
        try:
            state = map_robot_state_message(
                message,
                default_robot_id=self.config.robot_id,
                default_robot_name=self.config.robot_name,
            )
            self.state_cache.update(state)
        except (RobotStateMappingError, ValueError, TypeError):
            LOGGER.warning(
                'discarded incomplete RobotState message', exc_info=True
            )

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except ExternalShutdownException:
            LOGGER.info('ROS executor stopped during ROS context shutdown')
        except Exception as exc:
            if not self._stop_requested.is_set():
                LOGGER.warning('ROS executor stopped: %s', exc)

    def stop(self) -> None:
        """Stop executor, destroy node and release our ROS context."""
        if not self._started:
            return
        self._stop_requested.set()
        self._cleanup_ros()
        self._started = False
        self.ros_ready = False
        LOGGER.info('ROS bridge stopped')

    def _cleanup_ros(self) -> None:
        executor = self._executor
        node = self._node
        thread = self._spin_thread
        self._executor = None
        self._node = None
        self._spin_thread = None

        if executor is not None:
            try:
                executor.shutdown(timeout_sec=1.0)
            except TypeError:
                executor.shutdown()
            except Exception:
                LOGGER.debug('ROS executor shutdown raised', exc_info=True)
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                LOGGER.debug('ROS node destroy raised', exc_info=True)
        if thread is not None and thread.is_alive():
            thread.join(timeout=2.0)
            if thread.is_alive():
                LOGGER.error('ROS executor thread did not exit within timeout')
        if self._owns_rclpy_context and rclpy is not None:
            try:
                rclpy.try_shutdown()
            except Exception:
                LOGGER.debug('rclpy shutdown raised', exc_info=True)
            self._owns_rclpy_context = False

    def start_task(self, request: StartTaskRequest) -> CommandResult:
        return self.command_adapter.start_task(request)

    def pause_task(self) -> CommandResult:
        return self.command_adapter.pause_task()

    def resume_task(self) -> CommandResult:
        return self.command_adapter.resume_task()

    def cancel_task(self) -> CommandResult:
        return self.command_adapter.cancel_task()

    def goto_waypoint(self, request: GotoWaypointRequest) -> CommandResult:
        return self.command_adapter.goto_waypoint(request)
