"""Direct lifecycle tests for the async WebSocket manager."""

import asyncio

from washbot_api.schemas import RobotState
from washbot_api.state_cache import LatestStateCache
from washbot_api.websocket_manager import WebSocketManager


class FakeSocket:
    def __init__(self):
        self.messages = []
        self.closed = []
        self.fail = False

    async def send_json(self, message):
        if self.fail:
            raise RuntimeError('client gone')
        self.messages.append(message)

    async def close(self, code=1000):
        self.closed.append(code)


def state():
    return RobotState(
        robot_id='washbot-001',
        robot_name='WashBot',
        online=True,
        robot_mode='IDLE',
        task_state='IDLE',
        motion_allowed=True,
    )


def test_manager_sends_and_cleans_failed_clients_and_shuts_down():
    async def run():
        cache = LatestStateCache()
        cache.update(state())
        manager = WebSocketManager(cache, state_hz=50.0)
        good = FakeSocket()
        bad = FakeSocket()
        await manager.start()
        # Directly register fakes because this test isolates the manager from
        # Starlette's handshake implementation.
        async with manager._clients_lock:
            manager._clients.update({good, bad})
        bad.fail = True
        await manager.broadcast_once()
        assert len(good.messages) == 1
        assert await manager.client_count() == 1
        await manager.shutdown()
        assert good.closed == [1001]
        assert manager._broadcaster_task is None

    asyncio.run(run())
