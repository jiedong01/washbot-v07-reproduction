from pathlib import Path

from washbot_debug_control.manual_config import ManualConfigSession
from washbot_debug_control.manual_control_session import ManualFeedback
from washbot_debug_control.manual_heading_inputs import HEADING, STOP
from washbot_debug_control.manual_web_runtime import ManualWebRuntime


class Clock:
    now = 10.
    def __call__(self): return self.now


class FakeBridge:
    def __init__(self, clock):
        self.clock, self.sent, self.ready, self.stopped = clock, [], True, 0
        self.failure = ''
    def feedback(self):
        if not self.ready: return None
        return ManualFeedback((7, 42, 9), self.clock(), True, .5, 0., 0., self.stopped)
    def send_decision(self, decision): self.sent.append(decision)


def config(tmp_path):
    path = tmp_path / 'manual.yaml'
    path.write_text(Path(__file__).resolve().parents[1].joinpath('config/manual_heading.yaml').read_text())
    return ManualConfigSession(path)


def test_operator_exit_waits_for_matching_stop_confirmation(tmp_path):
    clock = Clock(); bridge = FakeBridge(clock)
    runtime = ManualWebRuntime(bridge, config(tmp_path), feedback_timeout_s=.2, clock=clock)
    grant = runtime.authority.connect(runtime.authority.access_token, clock)
    assert grant.role == 'controller'
    assert runtime.authority.submit(grant.token, 1, frozenset('w'), frozenset(), clock)
    assert runtime.tick() == 'running'
    assert bridge.sent[-1].mode == HEADING
    assert runtime.authority.stop(grant.token, clock)
    clock.now += .01
    assert runtime.tick() == 'stopping'
    requested = bridge.sent[-1]
    assert requested.mode == STOP and requested.stop_epoch > 0
    assert runtime.finish_if_ready() is None
    bridge.stopped = requested.stop_epoch
    clock.now += .01
    assert runtime.tick() == 'stopped'
    assert runtime.finish_if_ready() == 'unchanged'


def test_missing_feedback_aborts_and_stop_timeout_is_not_success(tmp_path):
    clock = Clock(); bridge = FakeBridge(clock)
    runtime = ManualWebRuntime(bridge, config(tmp_path), feedback_timeout_s=.2, clock=clock)
    grant = runtime.authority.connect(runtime.authority.access_token, clock)
    assert runtime.authority.submit(grant.token, 1, frozenset('w'), frozenset(), clock)
    assert runtime.tick() == 'running'
    bridge.ready = False
    clock.now += .01
    assert runtime.tick() == 'stopping'
    assert bridge.sent[-1].mode == STOP
    assert runtime.authority.snapshot().reason == 'feedback_unavailable'
    clock.now += 2.
    assert runtime.tick() == 'stop_unconfirmed'
    assert runtime.finish_if_ready() == 'discarded'


def test_driver_latched_stop_reason_survives_web_session_shutdown(tmp_path):
    clock = Clock(); bridge = FakeBridge(clock)
    runtime = ManualWebRuntime(bridge, config(tmp_path), feedback_timeout_s=.2, clock=clock)
    grant = runtime.authority.connect(runtime.authority.access_token, clock)
    assert runtime.authority.submit(grant.token, 1, frozenset('w'), frozenset(), clock)
    runtime.tick()
    bridge.failure = 'heading_input_latched_stop'
    bridge.ready = False
    clock.now += .01
    runtime.tick()
    assert bridge.sent[-1].mode == STOP
    assert runtime.authority.snapshot().reason == 'heading_input_latched_stop'
