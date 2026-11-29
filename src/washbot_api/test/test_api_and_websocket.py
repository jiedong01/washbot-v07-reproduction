"""FastAPI and WebSocket tests using an injected non-motion adapter.

The tests drive the ASGI app directly instead of Starlette's synchronous
TestClient.  The managed CI image currently has a broken anyio blocking portal
under both Python 3.10 and 3.13; direct asyncio still exercises the same
lifespan, HTTP routes and WebSocket endpoint.
"""

import asyncio

import httpx

from washbot_api.api_server import create_app
from washbot_api.command_bridge import CommandResult
from washbot_api.config import ApiConfig
from washbot_api.schemas import RobotState
from washbot_api.state_cache import LatestStateCache


def sample_state() -> RobotState:
    return RobotState(
        robot_id='washbot-001',
        robot_name='WashBot',
        online=True,
        robot_mode='IDLE',
        task_state='IDLE',
        task_type=None,
        motion_allowed=True,
        current_waypoint=None,
    )


class FakeBridge:
    """Safe in-memory bridge; it never publishes ROS motion commands."""

    def __init__(self, ready_state: bool = True):
        self.state_cache = LatestStateCache()
        if ready_state:
            self.state_cache.update(sample_state())
        self.ros_ready = True
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def start_task(self, request):
        return CommandResult(True)

    def pause_task(self):
        return CommandResult(True)

    def resume_task(self):
        return CommandResult(True)

    def cancel_task(self):
        return CommandResult(True)

    def goto_waypoint(self, request):
        return CommandResult(True)


class FakeMdns:
    def __init__(self):
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True


class FakeUdpDiscovery:
    def __init__(self):
        self.started = False
        self.stopped = False

    async def start(self):
        self.started = True

    async def stop(self):
        self.stopped = True


def app_fixture(ready_state=True):
    bridge = FakeBridge(ready_state=ready_state)
    mdns = FakeMdns()
    udp_discovery = FakeUdpDiscovery()
    app = create_app(
        ApiConfig(state_hz=20.0),
        bridge=bridge,
        mdns=mdns,
        udp_discovery=udp_discovery,
    )
    return app, bridge, mdns


async def request_with_lifespan(app, callback):
    """Run one async HTTP test with the real FastAPI lifespan."""
    async with app.router.lifespan_context(app):
        transport = httpx.ASGITransport(app=app)
        async with httpx.AsyncClient(
            transport=transport,
            base_url='http://testserver',
        ) as client:
            return await callback(client)


def websocket_scope():
    """Return the minimum ASGI WebSocket scope needed by the route."""
    return {
        'type': 'websocket',
        'path': '/api/v1/events',
        'raw_path': b'/api/v1/events',
        'query_string': b'',
        'headers': [],
        'client': ('testclient', 10000),
        'server': ('testserver', 8000),
        'scheme': 'ws',
        'subprotocols': [],
        'state': {},
    }


async def open_asgi_websocket(app):
    """Connect to the endpoint and wait for one server state event."""
    receive_queue = asyncio.Queue()
    sent = []
    event_ready = asyncio.Event()

    async def receive():
        return await receive_queue.get()

    async def send(message):
        sent.append(message)
        if message.get('type') == 'websocket.send':
            event_ready.set()

    task = asyncio.create_task(app(websocket_scope(), receive, send))
    await receive_queue.put({'type': 'websocket.connect'})
    await asyncio.wait_for(event_ready.wait(), timeout=1.0)
    return receive_queue, sent, task


def test_health_and_robot_state_use_the_same_cache():
    app, bridge, mdns = app_fixture()

    async def run(client):
        health = await client.get('/api/v1/health')
        response = await client.get('/api/v1/robot/state')
        return health, response

    health, response = asyncio.run(request_with_lifespan(app, run))
    assert health.json()['ros_ready'] is True
    assert response.status_code == 200
    assert response.json() == sample_state().model_dump()
    assert bridge.started and bridge.stopped
    assert mdns.started and mdns.stopped
    assert app.state.udp_discovery.started
    assert app.state.udp_discovery.stopped


def test_robot_state_returns_503_until_a_real_snapshot_exists():
    app, _, _ = app_fixture(ready_state=False)

    async def run(client):
        return await client.get('/api/v1/robot/state')

    response = asyncio.run(request_with_lifespan(app, run))
    assert response.status_code == 503
    assert response.json()['code'] == 'ROBOT_NOT_READY'


def test_websocket_receives_valid_robot_state_event_with_same_schema():
    app, _, _ = app_fixture()

    async def run():
        async with app.router.lifespan_context(app):
            queue, sent, task = await open_asgi_websocket(app)
            await queue.put({'type': 'websocket.disconnect', 'code': 1000})
            await asyncio.wait_for(task, timeout=1.0)
            return sent

    sent = asyncio.run(run())
    event = next(
        message for message in sent if message['type'] == 'websocket.send'
    )
    import json
    payload = json.loads(event['text'])
    assert payload['type'] == 'robot_state'
    parsed = RobotState.model_validate(payload['data'])
    assert parsed == sample_state()
    assert payload['timestamp'].endswith('Z')


def test_multiple_clients_and_disconnect_cleanup():
    app, _, _ = app_fixture()
    manager = app.state.websocket_manager

    async def run():
        async with app.router.lifespan_context(app):
            first = await open_asgi_websocket(app)
            second = await open_asgi_websocket(app)
            assert sum(
                message['type'] == 'websocket.send' for message in first[1]
            ) >= 1
            assert sum(
                message['type'] == 'websocket.send' for message in second[1]
            ) >= 1
            await first[0].put({'type': 'websocket.disconnect', 'code': 1000})
            await asyncio.wait_for(first[2], timeout=1.0)
            await second[0].put({'type': 'websocket.disconnect', 'code': 1000})
            await asyncio.wait_for(second[2], timeout=1.0)

    asyncio.run(run())
    assert manager._broadcaster_task is None


def test_validation_and_command_acceptance():
    app, _, _ = app_fixture()

    async def run(client):
        invalid = await client.post(
            '/api/v1/tasks/start',
            json={'mode': 'AUTO', 'program': 'RINSE', 'after_finish': 'HOME'},
        )
        accepted = await client.post(
            '/api/v1/tasks/start',
            json={
                'mode': 'AUTO',
                'program': 'AUTO_FULL',
                'after_finish': 'HOME',
            },
        )
        return invalid, accepted

    invalid, accepted = asyncio.run(request_with_lifespan(app, run))
    assert invalid.status_code == 400
    assert invalid.json()['code'] == 'INVALID_REQUEST'
    assert accepted.status_code == 202
    assert accepted.json() == {'accepted': True}
