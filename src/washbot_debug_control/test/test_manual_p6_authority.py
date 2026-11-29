"""Verify every accepted page transition reaches the command boundary in order."""
from washbot_debug_control.manual_web_authority import ManualWebAuthority


def test_fast_release_and_repress_are_delivered_in_order():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    events = []
    authority.set_listener(lambda kind, snapshot, issued: events.append(
        (kind, snapshot.keyboard | snapshot.mouse, issued)))
    controller = authority.connect(authority.access_token, 1.0)
    assert authority.submit(controller.token, 1, frozenset('w'), frozenset(), 1.01)
    assert authority.submit(controller.token, 2, frozenset(), frozenset(), 1.02)
    assert authority.submit(controller.token, 3, frozenset('w'), frozenset(), 1.03)
    assert events == [('input', frozenset('w'), 1_010_000_000),
                      ('input', frozenset(), 1_020_000_000),
                      ('input', frozenset('w'), 1_030_000_000)]


def test_focus_and_disconnect_reach_stop_boundary_observer_cannot_control():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    events = []
    authority.set_listener(lambda kind, snapshot, issued: events.append((kind, issued)))
    controller = authority.connect(authority.access_token, 2.0)
    observer = authority.connect(authority.access_token, 2.0)
    assert not authority.stop(observer.token, 2.01)
    assert not authority.submit(observer.token, 1, frozenset('w'), frozenset(), 2.01)
    assert authority.focus_lost(controller.token, 1, 2.02)
    assert authority.disconnect(controller.token, 2.03)
    assert events == [('focus', 2_020_000_000), ('end', 2_030_000_000)]
    assert authority.connect(authority.access_token, 2.04) is None

