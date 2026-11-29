"""Integrated authority and P6 decision tests without ROS or sockets."""
from dataclasses import replace
from types import SimpleNamespace

from washbot_debug_control.manual_p6_control import ManualP6Control, P6View
from washbot_debug_control.manual_p6_web_runtime import ManualP6WebRuntime


class Config:
    def __init__(self):
        self.applied = SimpleNamespace(renewal_interval_ms=100, disconnect_timeout_ms=300,
                                       stop_timeout_s=2.0)
        self.closed = []
    def close(self, **values):
        self.closed.append(values)
        return False


class FakeBridge:
    def __init__(self):
        self.now = 1_000_000_000
        self.sent = []
        self.value = P6View((1, 2, 3), True, True, 'active', 17, 3, 0, 0, True)
        self.releases = 0
    def publish(self, sequence, direction, issued, valid):
        self.sent.append((sequence, direction, issued, valid))
    def check(self):
        return ''
    def view(self):
        return self.value
    def begin_release(self):
        self.releases += 1
    def release_step(self):
        return 'released'


def setup():
    bridge = FakeBridge()
    config = Config()
    machine = ManualP6Control(bridge.publish, timeout_ms=300, stop_timeout_s=2,
                              clock_ns=lambda: bridge.now)
    machine.observe(bridge.view())
    runtime = ManualP6WebRuntime(bridge, config, machine, clock=lambda: bridge.now / 1e9)
    owner = runtime.authority.connect(runtime.authority.access_token, 1.0)
    viewer = runtime.authority.connect(runtime.authority.access_token, 1.0)
    return bridge, config, runtime, owner, viewer


def send(runtime, owner, sequence, keyboard='', mouse='', when=1.0):
    runtime.bridge.now = max(runtime.bridge.now, round(when * 1e9))
    return runtime.authority.submit(owner.token, sequence, frozenset(keyboard),
                                    frozenset(mouse), when)


def test_same_direction_mouse_keyboard_do_not_conflict_and_observer_cannot_stop():
    bridge, _, runtime, owner, viewer = setup()
    assert send(runtime, owner, 1, 'w', 'w', 1.01)
    assert bridge.sent[-1][1] == 1
    assert not runtime.authority.stop(viewer.token, 1.02)
    assert not send(runtime, viewer, 2, 's', '', 1.02)
    assert [x[1] for x in bridge.sent] == [1]
    assert send(runtime, owner, 2, 'w', 'a', 1.03)
    assert bridge.sent[-1][1] == 0
    assert runtime.session.status()['phase'] == 'conflict'


def test_stop_button_waits_for_current_stop_and_release():
    bridge, config, runtime, owner, _ = setup()
    assert send(runtime, owner, 1, 'w', '', 1.0)
    bridge.now += 1_000_000
    assert runtime.authority.stop(owner.token, 1.001)
    assert [x[1] for x in bridge.sent] == [1, 0]
    assert runtime.tick() == 'stopping'
    assert bridge.releases == 0
    bridge.value = replace(bridge.value, stop_id=18, stop_state=3)
    assert runtime.tick() == 'stopped'
    assert bridge.releases == 1
    assert runtime.finish_if_ready() == 'unchanged'
    assert config.closed == [{'normal_exit': True, 'stop_confirmed': True}]


def test_terminal_q_sends_stop_and_old_stop_cannot_complete():
    bridge, _, runtime, owner, _ = setup()
    assert send(runtime, owner, 1, 'w')
    assert runtime.terminal_quit()
    assert bridge.sent[-1][1] == 0
    assert runtime.tick() == 'stopping'
    assert bridge.releases == 0
    bridge.value = replace(bridge.value, stop_id=18, stop_state=3)
    assert runtime.tick() == 'stopped'


def test_focus_requires_neutral_and_new_press():
    bridge, _, runtime, owner, _ = setup()
    assert send(runtime, owner, 1, 'w')
    bridge.now = 1_010_000_000
    assert runtime.authority.focus_lost(owner.token, 2, 1.01)
    assert bridge.sent[-1][1] == 0
    assert not send(runtime, owner, 3, 'w', '', 1.02)
    assert send(runtime, owner, 4, '', '', 1.03)
    bridge.value = replace(bridge.value, stop_id=18, stop_state=3)
    runtime.tick()
    bridge.now += 40_000_000
    assert send(runtime, owner, 5, 'a', '', 1.04)
    assert bridge.sent[-1][1] == 3


def test_disconnect_or_expiry_ends_without_handoff_or_replay():
    for expire in (False, True):
        bridge, _, runtime, owner, viewer = setup()
        assert send(runtime, owner, 1, 'w')
        if expire:
            bridge.now += 301_000_000
            runtime.tick()
        else:
            assert runtime.authority.disconnect(owner.token, 1.01)
        assert bridge.sent[-1][1] == 0
        assert runtime.authority.snapshot().status == 'ended'
        assert not send(runtime, owner, 2, 'w', '', 1.02)
        assert not send(runtime, viewer, 1, 's', '', 1.02)
        assert runtime.authority.connect(runtime.authority.access_token, 1.02) is None

