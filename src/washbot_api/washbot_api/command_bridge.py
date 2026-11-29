"""Product-command adapters for the real WashBot ROS2 product layer."""

from dataclasses import dataclass
from threading import Event
import time
from typing import Any, Callable, Optional, Protocol

from .schemas import GotoWaypointRequest, StartTaskRequest


@dataclass(frozen=True)
class CommandResult:
    """Result of asking the product layer to accept a command."""

    accepted: bool
    code: str = 'COMMAND_REJECTED'
    message: str = '产品层拒绝了命令'


class ProductCommandAdapter(Protocol):
    """Interface implemented by the product-layer ROS adapter."""

    def start_task(self, request: StartTaskRequest) -> CommandResult:
        ...

    def pause_task(self) -> CommandResult:
        ...

    def resume_task(self) -> CommandResult:
        ...

    def cancel_task(self) -> CommandResult:
        ...

    def goto_waypoint(self, request: GotoWaypointRequest) -> CommandResult:
        ...


class UnavailableProductCommandAdapter:
    """Fail-closed adapter when product ROS interfaces are unavailable."""

    def _missing(self) -> CommandResult:
        return CommandResult(
            accepted=False,
            code='ROS_NOT_READY',
            message='WashBot 产品任务/Waypoint 接口尚未在当前 ROS2 版本提供',
        )

    def start_task(self, request: StartTaskRequest) -> CommandResult:
        return self._missing()

    def pause_task(self) -> CommandResult:
        return self._missing()

    def resume_task(self) -> CommandResult:
        return self._missing()

    def cancel_task(self) -> CommandResult:
        return self._missing()

    def goto_waypoint(self, request: GotoWaypointRequest) -> CommandResult:
        return self._missing()


class RclpyProductCommandAdapter:
    """Call existing product services without spinning the ROS node twice.

    The HTTP worker thread submits a service future.  Its completion callback
    runs on the bridge's single ROS executor thread and releases a
    ``threading.Event``; the worker only waits for the bounded acknowledgement.
    No service call spins the node from an asyncio or HTTP thread.
    """

    def __init__(self, node: Any, timeout_s: float = 3.0) -> None:
        from std_srvs.srv import Trigger
        from washbot_msgs.srv import GotoWaypoint, SetString

        self._timeout_s = float(timeout_s)
        self._start = node.create_client(Trigger, '/task/start')
        self._pause = node.create_client(Trigger, '/task/pause')
        self._resume = node.create_client(Trigger, '/task/resume')
        self._cancel = node.create_client(Trigger, '/task/cancel')
        self._after_finish = node.create_client(
            SetString, '/task/set_after_finish'
        )
        # Keep the product Task Manager as the navigation owner.  It delegates
        # to the existing Waypoint Manager and Nav2 safety path.
        self._goto = node.create_client(
            GotoWaypoint, '/task/goto_waypoint'
        )

    @staticmethod
    def _trigger_request() -> Any:
        from std_srvs.srv import Trigger

        return Trigger.Request()

    @staticmethod
    def _after_finish_request() -> Any:
        from washbot_msgs.srv import SetString

        request = SetString.Request()
        request.data = 'HOME'
        return request

    @staticmethod
    def _goto_request(name: str) -> Any:
        from washbot_msgs.srv import GotoWaypoint

        request = GotoWaypoint.Request()
        request.name = name
        return request

    def _call(
        self,
        client: Any,
        request_factory: Callable[[], Any],
        *,
        deadline: Optional[float] = None,
    ) -> CommandResult:
        def remaining() -> float:
            if deadline is None:
                return self._timeout_s
            return max(0.0, deadline - time.monotonic())

        timeout_s = remaining()
        if timeout_s <= 0.0:
            return CommandResult(
                accepted=False,
                code='COMMAND_TIMEOUT',
                message='产品层命令确认超时',
            )
        try:
            if not client.wait_for_service(timeout_sec=timeout_s):
                return CommandResult(
                    accepted=False,
                    code='ROS_NOT_READY',
                    message='产品层 ROS service 尚未就绪',
                )
            future = client.call_async(request_factory())
        except Exception:  # pragma: no cover - middleware failure
            return CommandResult(
                accepted=False,
                code='ROS_NOT_READY',
                message='产品层 ROS service 不可用',
            )

        completed = Event()
        result: dict[str, Any] = {}

        def on_done(done_future: Any) -> None:
            try:
                result['response'] = done_future.result()
            except Exception as error:  # pragma: no cover - middleware error
                result['error'] = error
            finally:
                completed.set()

        future.add_done_callback(on_done)
        if not completed.wait(timeout=remaining()):
            return CommandResult(
                accepted=False,
                code='COMMAND_TIMEOUT',
                message='产品层命令确认超时',
            )
        if 'error' in result:
            return CommandResult(
                accepted=False,
                code='COMMAND_REJECTED',
                message='产品层 ROS service 调用失败',
            )

        response = result.get('response')
        accepted = bool(getattr(response, 'success', False))
        message = str(getattr(response, 'message', '') or '')
        if accepted:
            return CommandResult(accepted=True, message=message)
        return CommandResult(
            accepted=False,
            code='COMMAND_REJECTED',
            message=message or '产品层拒绝了命令',
        )

    def start_task(self, request: StartTaskRequest) -> CommandResult:
        # The audited Task Manager currently exposes a Trigger start service
        # for its fixed five-lap AUTO_FULL flow.  It has no product-program
        # request field yet, so do not silently treat MANUAL as AUTO_FULL.
        if (
            request.mode.value != 'AUTO'
            or request.program.value != 'AUTO_FULL'
        ):
            return CommandResult(
                accepted=False,
                code='COMMAND_REJECTED',
                message='当前产品任务层尚未提供手动洗车程序接口',
            )
        deadline = time.monotonic() + self._timeout_s
        after_finish = self._call(
            self._after_finish,
            self._after_finish_request,
            deadline=deadline,
        )
        if not after_finish.accepted:
            return after_finish
        return self._call(
            self._start,
            self._trigger_request,
            deadline=deadline,
        )

    def pause_task(self) -> CommandResult:
        return self._call(self._pause, self._trigger_request)

    def resume_task(self) -> CommandResult:
        return self._call(self._resume, self._trigger_request)

    def cancel_task(self) -> CommandResult:
        return self._call(self._cancel, self._trigger_request)

    def goto_waypoint(self, request: GotoWaypointRequest) -> CommandResult:
        return self._call(
            self._goto,
            lambda: self._goto_request(request.waypoint.value),
        )
