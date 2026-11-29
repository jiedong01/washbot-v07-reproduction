import pytest

from washbot_debug_control.manual_web_authority import ManualWebAuthority


def test_first_page_is_controller_and_others_are_read_only():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1.0)
    spectator = authority.connect(authority.access_token, 1.01)
    assert control.role == 'controller'
    assert spectator.role == 'observer'
    assert authority.submit(spectator.token, 1, frozenset('w'), frozenset(), 1.02) is False
    assert authority.stop(spectator.token, 1.03) is False
    assert authority.submit(control.token, 1, frozenset('w'), frozenset(), 1.04)
    assert authority.snapshot().keyboard == frozenset('w')
    assert authority.disconnect(spectator.token, 1.05)
    assert authority.snapshot().status == 'open'


def test_late_renewal_ends_session_and_old_pages_never_regain_control():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1)
    observer = authority.connect(authority.access_token, 1.1)
    assert authority.submit(control.token, 1, frozenset('w'), frozenset(), 1.2)
    assert not authority.submit(control.token, 2, frozenset('w'), frozenset(), 1.501)
    state = authority.snapshot()
    assert state.status == 'ended' and state.reason == 'lease_timeout'
    assert not state.keyboard and not state.mouse
    assert authority.connect(authority.access_token, 1.6) is None
    assert not authority.submit(observer.token, 3, frozenset('w'), frozenset(), 1.6)


def test_old_or_invalid_input_does_not_renew_control_lease():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1)
    assert authority.submit(control.token, 1, frozenset('w'), frozenset(), 1.1)
    assert not authority.submit(control.token, 1, frozenset('d'), frozenset(), 1.3)
    assert not authority.submit(control.token, 2, frozenset('x'), frozenset(), 1.35)
    authority.poll(1.401)
    assert authority.snapshot().reason == 'lease_timeout'


def test_disconnect_and_refresh_of_controller_ends_session():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1)
    assert authority.disconnect(control.token, 1.1)
    assert authority.snapshot().reason == 'controller_disconnected'
    assert authority.connect(authority.access_token, 1.2) is None


def test_operator_stop_or_terminal_quit_requests_normal_exit_only():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1)
    assert authority.stop(control.token, 1.1)
    assert authority.snapshot().status == 'ended'
    assert authority.snapshot().reason == 'operator_requested_exit'
    assert not authority.submit(control.token, 1, frozenset('w'), frozenset(), 1.2)
    other = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    assert other.terminal_quit()
    assert other.snapshot().reason == 'terminal_requested_exit'


def test_unverified_access_and_invalid_timing_are_rejected():
    with pytest.raises(ValueError):
        ManualWebAuthority(renewal_ms=300, timeout_ms=300)
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    assert authority.connect('wrong', 1) is None
    assert authority.snapshot().status == 'open'
    control = authority.connect(authority.access_token, 1)
    assert not authority.submit(control.token, 1, frozenset('w'), frozenset(), 0.9)
    assert authority.snapshot().status == 'ended'
    assert authority.snapshot().reason == 'invalid_monotonic_time'


def test_focus_loss_clears_inputs_without_ending_session():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1)
    assert authority.submit(control.token, 1, frozenset('w'), frozenset('a'), 1.1)
    assert authority.focus_lost(control.token, 2, 1.15)
    assert authority.snapshot().status == 'open'
    assert not authority.snapshot().keyboard and not authority.snapshot().mouse


def test_malformed_credentials_are_rejected_without_leaking_them_in_repr():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    assert authority.connect('不是有效凭据', 1) is None
    control = authority.connect(authority.access_token, 1)
    assert control.token not in repr(control)
    assert not authority.submit([], 1, frozenset('w'), frozenset(), 1.1)
    assert not authority.disconnect([], 1.1)
    assert authority.snapshot().status == 'open'


def test_only_one_concurrent_claim_can_become_controller():
    from concurrent.futures import ThreadPoolExecutor
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    with ThreadPoolExecutor(max_workers=8) as pool:
        grants = list(pool.map(lambda _: authority.connect(authority.access_token, 1), range(20)))
    assert sum(grant.role == 'controller' for grant in grants) == 1
    assert sum(grant.role == 'observer' for grant in grants) == 19


def test_focus_loss_rejects_held_input_until_neutral():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    control = authority.connect(authority.access_token, 1)
    assert authority.submit(control.token, 1, frozenset('w'), frozenset(), 1.1)
    assert authority.focus_lost(control.token, 2, 1.15)
    assert not authority.submit(control.token, 3, frozenset('w'), frozenset(), 1.2)
    assert authority.snapshot().keyboard == frozenset()
    assert authority.submit(control.token, 4, frozenset(), frozenset(), 1.21)
    assert authority.submit(control.token, 5, frozenset('w'), frozenset(), 1.22)


def test_required_component_failure_revokes_owner_and_clears_inputs():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    owner = authority.connect(authority.access_token, 1)
    assert authority.submit(owner.token, 1, frozenset('w'), frozenset(), 1.1)
    assert authority.abort('feedback_unavailable')
    assert authority.snapshot().reason == 'feedback_unavailable'
    assert not authority.snapshot().keyboard
    assert not authority.submit(owner.token, 2, frozenset('w'), frozenset(), 1.2)
    assert not authority.abort('identity_changed')


def test_abort_reason_must_not_include_unbounded_external_text():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    with pytest.raises(ValueError):
        authority.abort('credential_like_arbitrary_text')
    assert authority.snapshot().status == 'open'


def test_observers_can_read_final_status_but_cannot_reclaim_control():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    owner = authority.connect(authority.access_token, 1)
    observer = authority.connect(authority.access_token, 1.01)
    assert authority.observe(observer.token, 1.02)[0] == 'observer'
    assert authority.observe('invalid', 1.02) is None
    assert authority.stop(owner.token, 1.03)
    role, snapshot = authority.observe(observer.token, 1.04)
    assert role == 'observer' and snapshot.reason == 'operator_requested_exit'
    assert authority.connect(authority.access_token, 1.05) is None
    assert not authority.stop(observer.token, 1.05)


def test_transport_pongs_keep_neutral_focused_away_session_alive():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    owner = authority.connect(authority.access_token, 1)
    assert authority.submit(owner.token, 1, frozenset('w'), frozenset(), 1.1)
    assert authority.focus_lost(owner.token, 2, 1.15)
    for now in (1.25, 1.35, 1.45, 1.55, 1.65):
        assert authority.renew_liveness(owner.token, now)
    assert authority.snapshot().status == 'open'
    assert not authority.snapshot().keyboard


def test_transport_pongs_do_not_keep_stale_held_motion_alive():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    owner = authority.connect(authority.access_token, 1)
    assert authority.submit(owner.token, 1, frozenset('w'), frozenset(), 1.1)
    assert authority.renew_liveness(owner.token, 1.2)
    assert authority.renew_liveness(owner.token, 1.3)
    assert not authority.renew_liveness(owner.token, 1.401)
    assert authority.snapshot().status == 'ended'
    assert authority.snapshot().reason == 'input_timeout'


def test_observer_pong_cannot_renew_operator_liveness():
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=300)
    owner = authority.connect(authority.access_token, 1)
    observer = authority.connect(authority.access_token, 1.1)
    assert not authority.renew_liveness(observer.token, 1.2)
    authority.poll(1.301)
    assert authority.snapshot().reason == 'lease_timeout'
    assert not authority.submit(owner.token, 1, frozenset(), frozenset(), 1.4)
