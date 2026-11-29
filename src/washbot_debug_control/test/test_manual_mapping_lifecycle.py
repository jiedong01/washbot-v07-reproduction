"""P6 release ordering with the shared web loop, without hardware transport."""
from dataclasses import replace
import errno
import socket
import json
import threading
import urllib.request
from types import SimpleNamespace

import pytest

from washbot_debug_control.manual_p6_control import ManualP6Control, P6View
from washbot_debug_control.manual_web_workflow import ManualWebSessionFailure, run_web_session
from washbot_debug_control.model import ControlError, FailureCode


@pytest.fixture
def session():
    clock = SimpleNamespace(now=1.0)
    bridge = SimpleNamespace(
        current=P6View((11, 22, 33), True, True, 'active', 17, 3, 0, 0, True),
        sent=[], releasing=False, release_polls=0, confirm_stop=True,
    )
    bridge.publish = lambda *intent: bridge.sent.append(intent)
    bridge.view = lambda: bridge.current
    bridge.check = lambda: ''
    bridge.drain_events = lambda: ([], 0)
    def begin_release():
        bridge.releasing = True
    def release_step():
        bridge.release_polls += 1
        return 'released' if bridge.release_polls >= 3 else 'pending'
    bridge.begin_release, bridge.release_step = begin_release, release_step
    class Executor:
        def spin_once(self, timeout_sec):
            clock.now += .02
            if bridge.sent and bridge.confirm_stop:
                bridge.current = replace(bridge.current, stop_id=18, stop_state=3)
    class Terminal:
        reads = 0
        def poll(self):
            self.reads += 1
            return 'q' if self.reads == 3 else None
    class Config:
        applied = SimpleNamespace(renewal_interval_ms=200, disconnect_timeout_ms=20000,
                                  stop_timeout_s=2.0, web_port=0)
        closed = None
        def close(self, **values):
            self.closed = values
    class Server:
        port = 12345
        def __init__(self, *args):
            pass
        def __enter__(self):
            return self
        def __exit__(self, *args):
            pass
    machine = ManualP6Control(bridge.publish, timeout_ms=2000, stop_timeout_s=2.0,
                              clock_ns=lambda: round(clock.now * 1e9))
    machine.observe(bridge.view())
    return SimpleNamespace(clock=clock, bridge=bridge, machine=machine, config=Config(),
                           executor=Executor(), terminal=Terminal(), server=Server)


def run(session, **kwargs):
    return run_web_session(
        session.bridge, session.executor, session.config, session.terminal,
        clock=lambda: session.clock.now, machine=session.machine,
        server_factory=kwargs.pop('server_factory', session.server),
        access_factory=lambda *_: {'urls': [], 'ssh_tunnels': [], 'forwarded_url': 'local'},
        output=lambda *_: None, **kwargs)


def test_mapping_health_does_not_interrupt_correlated_stop_and_close(session):
    checks, spins = [], []
    def health():
        checks.append(session.bridge.releasing)
        if session.bridge.releasing:
            raise ControlError(FailureCode.READINESS_FAILED, 'P6 链路状态过期')
    result = run(session, health_check=health, mapping_spin=lambda _: spins.append(1))
    assert result['reason'] == 'terminal_requested_exit'
    assert result['outcome'] == 'stopped' and result['release'] == 'released'
    assert checks and not any(checks)
    assert len(spins) > len(checks)  # Mapping observations continue through CLOSE.
    assert session.bridge.release_polls == 3
    assert session.config.closed == {'normal_exit': True, 'stop_confirmed': True}
    assert session.bridge.sent and all(intent[1] == 0 for intent in session.bridge.sent)


def test_mapping_failure_while_input_is_allowed_still_aborts_and_stops(session):
    def health():
        raise ControlError(FailureCode.READINESS_FAILED, 'RTAB 未持续处理有效观测')
    with pytest.raises(ManualWebSessionFailure) as error:
        run(session, health_check=health)
    assert error.value.result['reason'] == 'mapping_unhealthy'
    assert error.value.result['mapping_failure'] == 'RTAB 未持续处理有效观测'
    assert session.bridge.sent and all(intent[1] == 0 for intent in session.bridge.sent)
    assert session.config.closed == {'normal_exit': False, 'stop_confirmed': True}


def test_missing_stopped_feedback_is_never_completed(session):
    session.bridge.confirm_stop = False
    session.bridge.current = replace(session.bridge.current, stop_state=0, stopped_link=False)
    session.machine.observe(session.bridge.view())
    result = run(session, health_check=lambda: None, mapping_spin=lambda _: None)
    assert result['outcome'] == 'stop_unconfirmed'
    assert session.config.closed['stop_confirmed'] is False
    assert session.clock.now < 6.0


def test_http_bind_failure_records_component_and_never_completes(session):
    class FailedServer(session.server):
        def __enter__(self):
            raise OSError(errno.EADDRINUSE, 'address already in use')
    with pytest.raises(ManualWebSessionFailure) as error:
        run(session, server_factory=FailedServer)
    result = error.value.result
    assert result['reason'] == 'component_failed'
    assert result['failure_component'] == 'manual_web_server'
    assert result['failure_stage'] == 'startup'
    assert result['error_type'] == 'OSError'
    assert session.bridge.sent and all(intent[1] == 0 for intent in session.bridge.sent)


def test_mapping_reads_latest_existing_session_subscription_without_freshening_empty_reader():
    from washbot_debug_control.mapping_p6 import MappingHealth
    latest = SimpleNamespace(host_rx_monotonic_ns=1234, boot_id=22)
    class Reader:
        sample = (latest, object())
        def __enter__(self):
            return self
        def __exit__(self, *args):
            pass
        def take_message(self, message_type, raw):
            assert message_type is SimpleNamespace and raw is False
            sample, self.sample = self.sample, None
            return sample
    health = MappingHealth.__new__(MappingHealth)
    health.samples, health.arrivals, health.stamps, health.headers = {}, {}, {}, {}
    health.session_subscription = SimpleNamespace(handle=Reader(), msg_type=SimpleNamespace)
    health.take_session_state()
    assert health.samples['session'][0] is latest
    received = health.samples['session'][1]
    health.take_session_state()
    assert health.samples['session'][1] == received
    assert latest.host_rx_monotonic_ns == 1234


def test_actual_http_bind_conflict_is_a_failure(session):
    from washbot_debug_control.manual_web_server import ManualWebServer
    with socket.socket() as occupied:
        occupied.bind(('127.0.0.1', 0))
        occupied.listen(1)
        session.config.applied = SimpleNamespace(
            renewal_interval_ms=200, disconnect_timeout_ms=20000, stop_timeout_s=2.0,
            web_port=occupied.getsockname()[1])
        with pytest.raises(ManualWebSessionFailure) as error:
            run(session, server_factory=ManualWebServer)
    assert error.value.result['reason'] == 'component_failed'
    assert error.value.result['failure_component'] == 'manual_web_server'
    assert isinstance(error.value.__cause__.__cause__, OSError)
    assert session.config.closed['normal_exit'] is False


def test_unavailable_page_serves_real_http_and_rejects_driving(session):
    from websockets.sync.client import connect
    from washbot_debug_control.manual_web_workflow import run_unavailable_web_session
    advertised = threading.Event()
    finished = threading.Event()
    access, errors = {}, []
    def location(port, token):
        access.update(port=port, token=token)
        advertised.set()
        return {'urls': [], 'ssh_tunnels': [], 'forwarded_url': 'local'}
    def worker():
        try:
            run_unavailable_web_session(session.config, SimpleNamespace(poll=lambda: 'q' if finished.is_set() else None),
                                        'MCU 未连接', output=lambda *_: None, access_factory=location)
        except Exception as error:
            errors.append(error)
    thread = threading.Thread(target=worker)
    thread.start()
    try:
        assert advertised.wait(5)
        origin = 'http://127.0.0.1:' + str(access['port'])
        opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        with opener.open(origin + '/', timeout=3) as response:
            assert response.status == 200 and b'controller.js' in response.read()
        with connect(origin.replace('http:', 'ws:')+'/ws', origin=origin, open_timeout=3) as ws:
            ws.send(json.dumps({'type': 'claim', 'access_token': access['token']}))
            assert json.loads(ws.recv(timeout=3))['type'] == 'claimed'
            state = json.loads(ws.recv(timeout=3))['status']
            assert state['ready'] is False and state['accepting_input'] is False
            assert state['stopped_confirmed'] is False and 'MCU 未连接' in state['reason']
            ws.send(json.dumps({'type': 'input', 'id': 1, 'sequence': 1,
                                'keyboard': ['w'], 'mouse': []}))
            while (message := json.loads(ws.recv(timeout=3)))['type'] != 'result':
                pass
            assert message['ok'] is False and message['reason'] == 'not_ready'
            ws.send(json.dumps({'type': 'stop', 'id': 2}))
    finally:
        finished.set()
        thread.join(timeout=5)
    assert not thread.is_alive() and not errors
    assert not session.bridge.sent
    assert session.config.closed == {'normal_exit': False, 'stop_confirmed': False}
