import asyncio
import json
import time
import urllib.request

import websockets.asyncio.client

from washbot_debug_control.manual_config import ManualConfigSession
from washbot_debug_control.manual_control_session import ManualControlSession, ManualFeedback
from washbot_debug_control.manual_heading_inputs import HEADING, STOP
from washbot_debug_control.manual_web_authority import ManualWebAuthority
from washbot_debug_control.manual_web_server import ManualWebServer


async def claim(url, origin, access_token):
    ws = await websockets.asyncio.client.connect(url, origin=origin, ping_interval=None)
    await ws.send(json.dumps({'type': 'claim', 'access_token': access_token}))
    result = json.loads(await ws.recv())
    assert result['type'] == 'claimed'
    return ws, result


async def action(ws, kind, request_id, **payload):
    await ws.send(json.dumps({'type': kind, 'id': request_id, **payload}))
    while True:
        result = json.loads(await asyncio.wait_for(ws.recv(), 2))
        if result.get('type') == 'result' and result.get('id') == request_id:
            return result


def test_same_port_serves_assets_and_enforces_page_permissions():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    status = {'ready': True, 'stopped_confirmed': True, 'reason': ''}

    async def scenario(server):
        origin = f'http://127.0.0.1:{server.port}'
        url = f'ws://127.0.0.1:{server.port}/ws'
        owner, a = await claim(url, origin, authority.access_token)
        observer, b = await claim(url, origin, authority.access_token)
        assert a['role'] == 'controller' and b['role'] == 'observer'
        assert not (await action(observer, 'stop', 1))['ok']
        assert not (await action(observer, 'input', 2, sequence=1, keyboard=['w'], mouse=[]))['ok']
        assert (await action(owner, 'input', 3, sequence=1, keyboard=['w'], mouse=[]))['ok']
        assert not (await action(owner, 'apply', 4, values={'forward_mps': .1}))['ok']
        assert (await action(owner, 'focus', 5, sequence=2))['ok']
        assert not (await action(observer, 'apply', 6, values={'forward_mps': .1}))['ok']
        status['stopped_confirmed'] = False
        assert not (await action(owner, 'apply', 7, values={'forward_mps': .1}))['ok']
        status['stopped_confirmed'] = True
        assert not (await action(owner, 'apply', 8, values={'forward_mps': .1}))['ok']
        assert (await action(owner, 'stop', 9))['ok']
        assert authority.snapshot().reason == 'operator_requested_exit'
        await observer.close()
        await owner.close()

    with ManualWebServer(authority, '127.0.0.1', 0, lambda: status) as server:
        with urllib.request.urlopen(f'http://127.0.0.1:{server.port}/', timeout=2) as response:
            assert response.status == 200 and b'WashBot' in response.read()
        asyncio.run(scenario(server))


def test_readiness_required_and_origin_must_match():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    status = {'ready': False, 'stopped_confirmed': False}

    async def scenario(server):
        origin = f'http://127.0.0.1:{server.port}'
        url = f'ws://127.0.0.1:{server.port}/ws'
        try:
            await websockets.asyncio.client.connect(url, origin='http://evil.example')
            assert False, 'unexpected origin admitted'
        except (websockets.exceptions.InvalidStatus, websockets.exceptions.InvalidMessage):
            pass
        owner, _ = await claim(url, origin, authority.access_token)
        result = await action(owner, 'input', 1, sequence=1, keyboard=['w'], mouse=[])
        assert not result['ok'] and not authority.snapshot().keyboard
        assert (await action(owner, 'input', 2, sequence=1, keyboard=[], mouse=[]))['ok']
        await owner.close()

    with ManualWebServer(authority, '127.0.0.1', 0, lambda: status) as server:
        asyncio.run(scenario(server))


def test_focus_away_keeps_session_but_stale_held_input_expires():
    async def focused_away(server, authority):
        origin = f'http://127.0.0.1:{server.port}'
        ws, _ = await claim(f'ws://127.0.0.1:{server.port}/ws', origin, authority.access_token)
        assert (await action(ws, 'input', 1, sequence=1, keyboard=['w'], mouse=[]))['ok']
        assert (await action(ws, 'focus', 2, sequence=2))['ok']
        await asyncio.sleep(.7)
        assert authority.snapshot().status == 'open'
        assert not authority.snapshot().keyboard
        await ws.close()

    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    with ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True}) as server:
        asyncio.run(focused_away(server, authority))

    async def stale_input(server, authority):
        origin = f'http://127.0.0.1:{server.port}'
        ws, _ = await claim(f'ws://127.0.0.1:{server.port}/ws', origin, authority.access_token)
        assert (await action(ws, 'input', 1, sequence=1, keyboard=['w'], mouse=[]))['ok']
        await asyncio.sleep(.5)
        assert authority.snapshot().reason == 'input_timeout'
        await ws.close()

    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    with ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True}) as server:
        asyncio.run(stale_input(server, authority))


def test_ready_to_feedback_failure_revokes_session_without_client_activity():
    async def scenario(server, authority, status):
        origin = f'http://127.0.0.1:{server.port}'
        ws, _ = await claim(f'ws://127.0.0.1:{server.port}/ws', origin, authority.access_token)
        await asyncio.sleep(.08)
        status['ready'] = False
        await asyncio.sleep(.10)
        assert authority.snapshot().reason == 'feedback_unavailable'
        await ws.close()

    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    status = {'ready': True, 'stopped_confirmed': True}
    with ManualWebServer(authority, '127.0.0.1', 0, lambda: status) as server:
        asyncio.run(scenario(server, authority, status))


def test_web_control_rejects_configuration_with_synthetic_feedback(tmp_path):
    path = tmp_path / 'manual.yaml'
    path.write_text("""version: 1
forward_mps: 0.05
reverse_mps: 0.05
turn_degrees_per_second: 5.0
lead_degrees: 10.0
renewal_interval_ms: 100
disconnect_timeout_ms: 1000
stop_timeout_s: 2.0
web_port: 0
""")
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    session = ManualControlSession(authority, ManualConfigSession(path),
                                   feedback_timeout_s=.3, clock=time.monotonic)
    sent = []
    async def pump():
        while True:
            stop_epoch = sent[-1].stop_epoch if sent and sent[-1].mode == STOP else None
            if not sent:
                stop_epoch = 0
            feedback = ManualFeedback((7, 42, 9), time.monotonic(), True,
                                      .5, 0.0, 0.0, stop_epoch)
            session.step(feedback, sent.append)
            await asyncio.sleep(.02)

    async def scenario(server):
        task = asyncio.create_task(pump())
        try:
            await asyncio.sleep(.06)
            origin = f'http://127.0.0.1:{server.port}'
            owner, _ = await claim(f'ws://127.0.0.1:{server.port}/ws', origin,
                                   authority.access_token)
            assert (await action(owner, 'input', 1, sequence=1, keyboard=['w'], mouse=[]))['ok']
            await asyncio.sleep(.08)
            assert any(command.mode == HEADING and command.vx == .05 and
                       abs(command.heading - .5) < 1e-9 for command in sent)
            assert (await action(owner, 'input', 2, sequence=2, keyboard=[], mouse=[]))['ok']
            await asyncio.sleep(.08)
            assert sent[-1].mode == STOP and session.status()['stopped_confirmed']
            values = dict(forward_mps=.08, reverse_mps=.05,
                          turn_degrees_per_second=5.0, lead_degrees=10.0)
            assert not (await action(owner, 'apply', 3, values=values))['ok']
            assert 'forward_mps: 0.05' in path.read_text()
            assert (await action(owner, 'stop', 4))['ok']
            await asyncio.sleep(.08)
            assert session.status()['stopped_confirmed']
            assert session.finish() == 'unchanged'
            assert 'forward_mps: 0.05' in path.read_text()
            await owner.close()
        finally:
            task.cancel()
            try:
                await task
            except asyncio.CancelledError:
                pass

    with ManualWebServer(authority, '127.0.0.1', 0, session.status) as server:
        asyncio.run(scenario(server))


def test_controller_cannot_apply_parameters_over_web():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    status = {'ready': True, 'stopped_confirmed': True, 'reason': ''}

    async def scenario(server):
        origin = f'http://127.0.0.1:{server.port}'
        owner, _ = await claim(f'ws://127.0.0.1:{server.port}/ws',
                               origin, authority.access_token)
        result = await action(owner, 'apply', 1, values={'forward_mps': 0.1})
        assert not result['ok']
        await owner.close()

    with ManualWebServer(authority, '127.0.0.1', 0, lambda: status) as server:
        asyncio.run(scenario(server))



def test_simulation_status_is_clearly_identified():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    status = {'ready': True, 'stopped_confirmed': True, 'reason': '', 'simulated': True}

    async def scenario(server):
        origin = f'http://127.0.0.1:{server.port}'
        ws, _ = await claim(f'ws://127.0.0.1:{server.port}/ws', origin, authority.access_token)
        try:
            while True:
                message = json.loads(await asyncio.wait_for(ws.recv(), 2))
                if message.get('type') == 'state':
                    assert message['status']['simulated'] is True
                    break
        finally:
            await ws.close()

    with ManualWebServer(authority, '127.0.0.1', 0, lambda: status) as server:
        with urllib.request.urlopen(f'http://127.0.0.1:{server.port}/', timeout=2) as response:
            page = response.read()
            assert b'id="simulation-badge"' in page and b'hidden' in page
        asyncio.run(scenario(server))


def test_ping_observes_closed_controller_as_disconnect():
    authority = ManualWebAuthority(renewal_ms=5, timeout_ms=1000)
    grant = authority.connect(authority.access_token, time.monotonic())
    assert grant and grant.role == 'controller'
    server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})

    class ClosedSocket:
        async def ping(self):
            raise websockets.exceptions.ConnectionClosed(None, None)

    asyncio.run(server._pings(ClosedSocket(), grant.role, grant.token))
    assert authority.snapshot().reason == 'controller_disconnected'


def test_ping_closed_observer_does_not_end_owner_session():
    authority = ManualWebAuthority(renewal_ms=5, timeout_ms=1000)
    owner = authority.connect(authority.access_token, time.monotonic())
    observer = authority.connect(authority.access_token, time.monotonic())
    assert owner and observer and observer.role == 'observer'
    server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})

    class ClosedSocket:
        async def ping(self):
            raise websockets.exceptions.ConnectionClosed(None, None)

    asyncio.run(server._pings(ClosedSocket(), observer.role, observer.token))
    assert authority.snapshot().status == 'open'
    assert authority.observe(observer.token, time.monotonic()) is None
    assert authority.submit(owner.token, 1, frozenset('w'), frozenset(), time.monotonic())


def test_ping_without_pong_is_reported_as_timeout():
    authority = ManualWebAuthority(renewal_ms=5, timeout_ms=50)
    grant = authority.connect(authority.access_token, time.monotonic())
    assert grant and grant.role == 'controller'
    server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})

    class SilentSocket:
        async def ping(self):
            return asyncio.get_running_loop().create_future()

    asyncio.run(server._pings(SilentSocket(), grant.role, grant.token))
    assert authority.snapshot().reason == 'lease_timeout'


def test_ping_schedule_survives_consistent_delayed_pongs():
    """A responsive peer can have an RTT longer than the ping interval."""
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    grant = authority.connect(authority.access_token, time.monotonic())
    assert grant and grant.role == 'controller'
    server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})

    class DelayedSocket:
        def __init__(self):
            self.sent = 0
            self.received = 0
            self.handles = []

        async def ping(self):
            loop = asyncio.get_running_loop()
            future = loop.create_future()
            self.sent += 1

            def reply():
                if not future.done():
                    self.received += 1
                    future.set_result(None)

            self.handles.append(loop.call_later(.23, reply))
            return future

    async def scenario():
        socket = DelayedSocket()
        task = asyncio.create_task(server._pings(socket, grant.role, grant.token))
        try:
            await asyncio.sleep(.85)
            state = authority.snapshot()
            assert state.status == 'open', (
                f'continuous delayed pong responses ended session: {state.reason}'
            )
            assert socket.sent >= 6
            assert socket.received >= 4
        finally:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
            for handle in socket.handles:
                handle.cancel()

    asyncio.run(scenario())


def test_missing_pong_expires_even_with_fresh_inputs_and_cannot_revive():
    class SilentSocket:
        def __init__(self):
            self.waiters = []

        async def ping(self):
            waiter = asyncio.get_running_loop().create_future()
            self.waiters.append(waiter)
            return waiter

    async def scenario():
        authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
        grant = authority.connect(authority.access_token, time.monotonic())
        server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})
        socket = SilentSocket()
        started = time.monotonic()

        async def fresh_inputs():
            sequence = 0
            while True:
                sequence += 1
                authority.submit(grant.token, sequence, frozenset(), frozenset(), time.monotonic)
                await asyncio.sleep(.04)

        inputs = asyncio.create_task(fresh_inputs())
        try:
            await asyncio.wait_for(server._pings(socket, grant.role, grant.token), .8)
        finally:
            inputs.cancel()
            await asyncio.gather(inputs, return_exceptions=True)
        elapsed = time.monotonic() - started
        assert .25 <= elapsed < .7
        assert len(socket.waiters) >= 2
        assert all(waiter.cancelled() for waiter in socket.waiters)
        assert authority.snapshot().status == 'ended'
        assert authority.snapshot().reason == 'lease_timeout'
        assert not authority.renew_liveness(grant.token, time.monotonic)
        assert not authority.submit(grant.token, 100, frozenset('w'), frozenset(), time.monotonic)
        assert authority.connect(authority.access_token, time.monotonic()) is None

    asyncio.run(scenario())


def test_ping_send_stall_obeys_disconnect_timeout():
    class BlockedSocket:
        async def ping(self):
            await asyncio.sleep(60)

    async def scenario():
        authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
        grant = authority.connect(authority.access_token, time.monotonic())
        server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})
        started = time.monotonic()
        await asyncio.wait_for(server._pings(BlockedSocket(), grant.role, grant.token), .8)
        assert .25 <= time.monotonic() - started < .7
        assert authority.snapshot().reason == 'lease_timeout'

    asyncio.run(scenario())


def test_pong_older_than_disconnect_timeout_cannot_renew():
    class OutOfOrderSocket:
        def __init__(self):
            self.count = 0
            self.replied = []
            self.handles = []

        async def ping(self):
            loop = asyncio.get_running_loop()
            waiter = loop.create_future()
            self.count += 1
            number = self.count
            delay = .36 if number == 1 else .04 if number == 2 else None
            if delay is not None:
                def reply():
                    if not waiter.done():
                        self.replied.append(number)
                        waiter.set_result(None)
                self.handles.append(loop.call_later(delay, reply))
            return waiter

    async def scenario():
        authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
        grant = authority.connect(authority.access_token, time.monotonic())
        server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})
        socket = OutOfOrderSocket()
        started = time.monotonic()
        try:
            await asyncio.wait_for(server._pings(socket, grant.role, grant.token), .8)
            elapsed = time.monotonic() - started
            assert socket.replied == [2, 1]
            assert .40 <= elapsed < .60
            assert authority.snapshot().reason == 'lease_timeout'
        finally:
            for handle in socket.handles:
                handle.cancel()

    asyncio.run(scenario())


def test_unanswered_pings_are_bounded_and_cleaned_up():
    class SilentSocket:
        def __init__(self):
            self.waiters = []

        async def ping(self):
            waiter = asyncio.get_running_loop().create_future()
            self.waiters.append(waiter)
            return waiter

    async def scenario():
        authority = ManualWebAuthority(renewal_ms=1, timeout_ms=80)
        grant = authority.connect(authority.access_token, time.monotonic())
        server = ManualWebServer(authority, '127.0.0.1', 0, lambda: {'ready': True})
        socket = SilentSocket()
        await asyncio.wait_for(server._pings(socket, grant.role, grant.token), .5)
        assert 1 <= len(socket.waiters) <= 8
        assert all(waiter.cancelled() for waiter in socket.waiters)
        assert authority.snapshot().reason == 'lease_timeout'

    asyncio.run(scenario())
