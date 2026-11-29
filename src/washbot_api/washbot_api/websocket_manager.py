"""Async WebSocket connection manager and one-Hz state broadcaster."""

import asyncio
from datetime import datetime, timezone
import logging
from typing import Optional, Set

from fastapi import WebSocket

from .schemas import RobotStateEvent
from .state_cache import LatestStateCache


LOGGER = logging.getLogger(__name__)


def _timestamp() -> datetime:
    return datetime.now(timezone.utc)


class WebSocketManager:
    """Manage many clients without allowing ROS threads into asyncio I/O."""

    def __init__(
        self, state_cache: LatestStateCache, state_hz: float = 1.0
    ) -> None:
        self.state_cache = state_cache
        self.state_hz = float(state_hz)
        if self.state_hz <= 0.0:
            raise ValueError('state_hz must be greater than zero')
        self._clients: Set[WebSocket] = set()
        self._clients_lock = asyncio.Lock()
        self._stop_event = asyncio.Event()
        self._broadcaster_task: Optional[asyncio.Task[None]] = None

    async def start(self) -> None:
        """Start exactly one broadcaster task on the FastAPI event loop."""
        if (
            self._broadcaster_task is not None
            and not self._broadcaster_task.done()
        ):
            return
        self._stop_event = asyncio.Event()
        self._broadcaster_task = asyncio.create_task(
            self._broadcast_loop(),
            name='washbot-api-state-broadcaster',
        )

    async def connect(self, websocket: WebSocket) -> None:
        """Accept and register one client."""
        await websocket.accept()
        async with self._clients_lock:
            self._clients.add(websocket)
        LOGGER.info(
            'WebSocket client connected; clients=%d',
            await self.client_count(),
        )

    async def disconnect(
        self, websocket: WebSocket, *, close: bool = False
    ) -> None:
        """Remove one client and optionally close its socket."""
        removed = False
        async with self._clients_lock:
            if websocket in self._clients:
                self._clients.remove(websocket)
                removed = True
        if close and removed:
            try:
                await websocket.close(code=1011)
            except Exception:
                LOGGER.debug(
                    'WebSocket close after send failure raised',
                    exc_info=True,
                )
        if removed:
            LOGGER.info(
                'WebSocket client disconnected; clients=%d',
                await self.client_count(),
            )

    async def client_count(self) -> int:
        """Return the current client count for logs and tests."""
        async with self._clients_lock:
            return len(self._clients)

    async def broadcast_once(self) -> None:
        """Send one complete snapshot to all clients, cleaning failures."""
        cached = self.state_cache.get()
        if cached is None:
            return
        event = RobotStateEvent(
            timestamp=_timestamp(),
            data=cached.state,
        ).model_dump(mode='json')
        async with self._clients_lock:
            clients = list(self._clients)
        for websocket in clients:
            try:
                await websocket.send_json(event)
            except Exception:
                LOGGER.info('removing failed WebSocket client')
                await self.disconnect(websocket, close=True)

    async def _broadcast_loop(self) -> None:
        period = 1.0 / self.state_hz
        try:
            while not self._stop_event.is_set():
                await self.broadcast_once()
                try:
                    await asyncio.wait_for(
                        self._stop_event.wait(), timeout=period
                    )
                except asyncio.TimeoutError:
                    pass
        except asyncio.CancelledError:
            raise
        except Exception:
            LOGGER.exception('WebSocket broadcaster stopped unexpectedly')

    async def shutdown(self) -> None:
        """Cancel the broadcaster and close every connected client."""
        self._stop_event.set()
        task = self._broadcaster_task
        self._broadcaster_task = None
        if task is not None and not task.done():
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass
        async with self._clients_lock:
            clients = list(self._clients)
            self._clients.clear()
        for websocket in clients:
            try:
                await websocket.close(code=1001)
            except Exception:
                LOGGER.debug('WebSocket shutdown close raised', exc_info=True)
        if clients:
            LOGGER.info(
                'WebSocket broadcaster shutdown; clients_closed=%d',
                len(clients),
            )
