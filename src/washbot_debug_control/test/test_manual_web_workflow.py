from pathlib import Path

from washbot_debug_control.manual_config import ManualConfigSession
from washbot_debug_control.manual_control_session import ManualFeedback
from washbot_debug_control.manual_heading_inputs import STOP
from washbot_debug_control.manual_web_workflow import run_web_session


class Clock:
    now = 10.
    def __call__(self): return self.now


class Executor:
    def __init__(self, clock): self.clock = clock
    def spin_once(self, timeout_sec): self.clock.now += .02


class Terminal:
    def __init__(self): self.reads = 0
    def poll(self):
        self.reads += 1
        return 'q' if self.reads == 3 else None


class Bridge:
    def __init__(self, clock): self.clock, self.failure, self.stopped = clock, '', 0
    def feedback(self): return ManualFeedback((7, 42, 9), self.clock(), True, .5, 0., 0., self.stopped)
    def send_decision(self, decision):
        if decision.mode == STOP: self.stopped = decision.stop_epoch


class Server:
    def __init__(self, *args): self.port = 12345
    def __enter__(self): return self
    def __exit__(self, *args): pass


def test_terminal_quit_waits_for_stop_and_does_not_log_access_token(tmp_path):
    path = tmp_path / 'manual.yaml'
    path.write_text(Path(__file__).resolve().parents[1].joinpath('config/manual_heading.yaml').read_text())
    clock = Clock()
    printed = []
    result = run_web_session(Bridge(clock), Executor(clock), ManualConfigSession(path),
                             Terminal(), feedback_timeout_s=.2, clock=clock,
                             output=printed.append, server_factory=Server,
                             access_factory=lambda port, token: {
                                 'urls':[f'http://127.0.0.1:{port}/#{token}'],
                                 'ssh_tunnels':[], 'forwarded_url':f'http://127.0.0.1:{port}/#{token}'})
    assert result['outcome'] == 'stopped'
    assert result['reason'] == 'terminal_requested_exit'
    assert result['configuration'] == 'unchanged'
    assert result['events'] and all('feedback_fresh' in e and 'feedback_age_s' in e for e in result['events'])
    token = printed[0].split('#')[1]
    assert token and token not in repr(result)


def test_terminal_read_error_is_treated_as_disconnect(monkeypatch):
    from washbot_debug_control.manual_web_workflow import TerminalInput
    class ClosedStream:
        def read(self, count): raise OSError('terminal gone')
    stream = ClosedStream()
    monkeypatch.setattr('washbot_debug_control.manual_web_workflow.select.select',
                        lambda *args: ([stream], [], []))
    assert TerminalInput(stream).poll() == 'closed'


def test_terminal_restore_does_not_mask_a_disconnected_pty():
    import os
    from washbot_debug_control.manual_web_workflow import terminal_input
    master, slave = os.openpty()
    with os.fdopen(slave, 'r', buffering=1) as stream:
        with terminal_input(stream) as terminal:
            os.close(master)
            assert terminal.poll() == 'closed'


def test_workflow_exception_attempts_stop_even_when_normal_relay_failed(tmp_path):
    import pytest
    path = tmp_path / 'manual.yaml'
    path.write_text(Path(__file__).resolve().parents[1].joinpath('config/manual_heading.yaml').read_text())
    clock = Clock()
    class BrokenBridge(Bridge):
        emergency_stops = 0
        def send_decision(self, decision): raise RuntimeError('relay failed')
        def attempt_emergency_stop(self):
            self.emergency_stops += 1
            return True
    bridge = BrokenBridge(clock)
    from washbot_debug_control.manual_web_workflow import ManualWebSessionFailure
    with pytest.raises(ManualWebSessionFailure) as captured:
        run_web_session(bridge, Executor(clock), ManualConfigSession(path), Terminal(),
                        feedback_timeout_s=.2, clock=clock, output=lambda _: None,
                        server_factory=Server,
                        access_factory=lambda port, token: {'urls': [], 'ssh_tunnels': [],
                                                            'forwarded_url': 'local'})
    assert bridge.emergency_stops >= 1
    assert str(captured.value.__cause__) == 'relay failed'
    assert captured.value.result['outcome'] == 'stop_unconfirmed'
    assert captured.value.result['cleanup_error_type'] == 'RuntimeError'
    assert captured.value.result['events']
    assert captured.value.result['events'][-1]['stopped_confirmed'] is False
