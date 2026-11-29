"""FastAPI application for the WashBot product gateway."""

import asyncio
from contextlib import asynccontextmanager
from typing import Any, Callable, Optional

from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from starlette.requests import Request

from .command_bridge import CommandResult
from .config import ApiConfig
from .errors import ApiError
from .mdns_service import MdnsService
from .ros_bridge import RosBridge
from .schemas import (
    AcceptedResponse,
    ApiErrorBody,
    GotoWaypointRequest,
    HealthResponse,
    RobotState,
    StartTaskRequest,
)
from .websocket_manager import WebSocketManager
from .udp_discovery import UdpDiscoveryService


def _result_error(result: CommandResult) -> ApiError:
    return ApiError(result.code, result.message)


def create_app(
    config: Optional[ApiConfig] = None,
    *,
    bridge: Optional[Any] = None,
    mdns: Optional[Any] = None,
    udp_discovery: Optional[Any] = None,
    websocket_manager: Optional[WebSocketManager] = None,
) -> FastAPI:
    """Create the app while allowing tests to inject safe adapters."""
    config = config or ApiConfig()
    bridge = bridge or RosBridge(config)
    mdns = mdns or MdnsService(config)
    udp_discovery = udp_discovery or UdpDiscoveryService(config)
    manager = websocket_manager or WebSocketManager(
        bridge.state_cache,
        state_hz=config.state_hz,
    )
    start_guard = asyncio.Lock()

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        bridge.start()
        # zeroconf's synchronous register/unregister methods wait on their
        # own asyncio loop.  Calling them on Uvicorn's loop can deadlock and
        # delay HTTP startup, so keep all mDNS I/O in a worker thread.
        await asyncio.to_thread(mdns.start)
        await udp_discovery.start()
        await manager.start()
        try:
            yield
        finally:
            await manager.shutdown()
            await udp_discovery.stop()
            await asyncio.to_thread(mdns.stop)
            bridge.stop()

    app = FastAPI(
        title='WashBot API',
        version='v1',
        lifespan=lifespan,
    )
    app.state.config = config
    app.state.bridge = bridge
    app.state.mdns = mdns
    app.state.udp_discovery = udp_discovery
    app.state.websocket_manager = manager

    @app.exception_handler(ApiError)
    async def handle_api_error(_: Request, error: ApiError) -> JSONResponse:
        return JSONResponse(
            status_code=error.status_code,
            content=ApiErrorBody(
                code=error.code,
                message=error.message,
            ).model_dump(),
        )

    @app.exception_handler(RequestValidationError)
    async def handle_validation_error(
        _: Request,
        __: RequestValidationError,
    ) -> JSONResponse:
        return JSONResponse(
            status_code=400,
            content={
                'code': 'INVALID_REQUEST',
                'message': '请求参数无效，请检查 mode、program、after_finish 或 waypoint',
            },
        )

    @app.get('/api/v1/health', response_model=HealthResponse)
    async def health() -> HealthResponse:
        return HealthResponse(
            robot_id=config.robot_id,
            robot_name=config.robot_name,
            ros_ready=bool(bridge.ros_ready),
        )

    @app.get('/api/v1/robot/state', response_model=RobotState)
    async def robot_state() -> RobotState:
        cached = bridge.state_cache.get()
        if cached is None:
            raise ApiError(
                'ROBOT_NOT_READY',
                '尚未收到有效 RobotState，机器人状态暂不可用',
            )
        return cached.state

    async def dispatch(
        operation: Callable[..., CommandResult],
        *arguments: Any,
    ) -> AcceptedResponse:
        try:
            result = await asyncio.wait_for(
                asyncio.to_thread(operation, *arguments),
                timeout=config.ros_command_timeout_s,
            )
        except asyncio.TimeoutError as error:
            raise ApiError('COMMAND_TIMEOUT', '产品层命令确认超时') from error
        except ApiError:
            raise
        except Exception as error:
            raise ApiError('INTERNAL_ERROR', '产品层命令处理失败') from error
        if not result.accepted:
            raise _result_error(result)
        return AcceptedResponse(accepted=True)

    @app.post(
        '/api/v1/tasks/start',
        response_model=AcceptedResponse,
        status_code=202,
    )
    async def start_task(request: StartTaskRequest) -> AcceptedResponse:
        if start_guard.locked():
            raise ApiError('TASK_ALREADY_RUNNING', '当前正在提交另一个任务')
        async with start_guard:
            return await dispatch(bridge.start_task, request)

    @app.post(
        '/api/v1/tasks/pause',
        response_model=AcceptedResponse,
        status_code=202,
    )
    async def pause_task() -> AcceptedResponse:
        return await dispatch(bridge.pause_task)

    @app.post(
        '/api/v1/tasks/resume',
        response_model=AcceptedResponse,
        status_code=202,
    )
    async def resume_task() -> AcceptedResponse:
        return await dispatch(bridge.resume_task)

    @app.post(
        '/api/v1/tasks/cancel',
        response_model=AcceptedResponse,
        status_code=202,
    )
    async def cancel_task() -> AcceptedResponse:
        return await dispatch(bridge.cancel_task)

    @app.post(
        '/api/v1/navigation/goto',
        response_model=AcceptedResponse,
        status_code=202,
    )
    async def goto_waypoint(request: GotoWaypointRequest) -> AcceptedResponse:
        return await dispatch(bridge.goto_waypoint, request)

    @app.websocket('/api/v1/events')
    async def events(websocket: WebSocket) -> None:
        await manager.connect(websocket)
        try:
            while True:
                # The client does not need to send polling messages.  Keeping
                # one receive await alive lets Starlette surface disconnects;
                # broadcasts are performed by the separate manager task.
                await websocket.receive()
        except WebSocketDisconnect:
            pass
        except Exception:
            # A failed send or a server-side close is already handled by the
            # manager; the endpoint only needs to unregister this socket.
            pass
        finally:
            await manager.disconnect(websocket)

    return app
