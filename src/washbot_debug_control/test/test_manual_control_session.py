"""Coordinator checks with synthetic feedback and an in-memory command sink."""
import threading

import pytest

from washbot_debug_control.manual_config import ManualConfigSession
from washbot_debug_control.manual_control_session import ManualControlSession, ManualFeedback
from washbot_debug_control.manual_heading_inputs import HEADING, STOP
from washbot_debug_control.manual_web_authority import ManualWebAuthority


DEFAULT = """version: 1
forward_mps: 0.05
reverse_mps: 0.05
turn_degrees_per_second: 5.0
lead_degrees: 10.0
renewal_interval_ms: 100
disconnect_timeout_ms: 1000
stop_timeout_s: 2.0
web_port: 0
"""
IDENTITY = (7, 42, 9)


def create(tmp_path):
    path = tmp_path / 'manual.yaml'
    path.write_text(DEFAULT)
    authority = ManualWebAuthority(renewal_ms=100, timeout_ms=1000)
    now = [10.0]
    session = ManualControlSession(authority, ManualConfigSession(path),
                                   feedback_timeout_s=0.2, clock=lambda: now[0])
    owner = authority.connect(authority.access_token, now[0])
    sent = []
    return path, authority, now, session, owner.token, sent


def feedback(now, *, identity=IDENTITY, yaw=0.0, stop_epoch=0, ready=True):
    return ManualFeedback(identity, now, ready, yaw, 0.0, 0.0, stop_epoch)


def submit(authority, token, sequence, now, keys=''):
    assert authority.submit(token, sequence, frozenset(keys), frozenset(), now)


def test_running_session_uses_original_config_and_preserves_external_edit(tmp_path):
    path, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    changed = DEFAULT.replace('forward_mps: 0.05', 'forward_mps: 0.08')
    path.write_text(changed)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0], yaw=.2), sent.append)
    assert sent[-1].mode == HEADING and sent[-1].vx == .05
    assert authority.stop(token, now[0])
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    epoch = sent[-1].stop_epoch
    now[0] += .01
    session.step(feedback(now[0], stop_epoch=epoch), sent.append)
    assert session.finish() == 'unchanged'
    assert path.read_text() == changed
    assert ManualConfigSession(path).applied.forward_mps == .08


def test_identity_change_ends_session_and_does_not_save(tmp_path):
    path, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    now[0] += .01
    session.step(feedback(now[0], identity=(8, 42, 9)), sent.append)
    assert sent[-1].mode == STOP and authority.snapshot().reason == 'identity_changed'
    assert session.finish() == 'discarded'
    assert path.read_text() == DEFAULT


def test_feedback_timeout_does_not_resume_old_inputs(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    now[0] += .21
    session.step(feedback(now[0] - .21), sent.append)
    assert sent[-1].mode == STOP and authority.snapshot().reason == 'feedback_unavailable'
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == STOP
    assert session.finish() == 'discarded'


def test_stop_is_ordered_after_inflight_command_and_no_late_command_follows(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    entered, release = threading.Event(), threading.Event()
    def sink(command):
        entered.set()
        assert release.wait(1)
        sent.append(command)
    worker = threading.Thread(target=session.step, args=(feedback(now[0]), sink))
    worker.start()
    assert entered.wait(1)
    attempted, stopped = threading.Event(), threading.Event()
    def request_stop():
        attempted.set()
        authority.stop(token, now[0])
        stopped.set()
    stopper = threading.Thread(target=request_stop)
    stopper.start()
    assert attempted.wait(1) and not stopped.wait(.05)
    release.set()
    worker.join(1)
    stopper.join(1)
    assert not worker.is_alive() and not stopper.is_alive()
    session.step(feedback(now[0]), sent.append)
    assert sent[-2].mode == HEADING and sent[-1].mode == STOP
    assert session.finish() == 'discarded'  # no fresh STOP confirmation for this epoch


def test_exit_while_idle_requires_new_stop_confirmation(tmp_path):
    path, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    assert authority.stop(token, now[0])
    now[0] += .01
    session.step(feedback(now[0], stop_epoch=0), sent.append)
    assert sent[-1].mode == STOP and sent[-1].stop_epoch == 1
    assert not session.status()['stopped_confirmed']
    assert session.finish() == 'discarded'
    assert path.read_text() == DEFAULT


def test_conflicting_input_requires_neutral_before_resuming(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    assert authority.submit(token, 2, frozenset('w'), frozenset('s'), now[0])
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == STOP and sent[-1].reason == 'direction_conflict'
    assert authority.submit(token, 3, frozenset('w'), frozenset(), now[0])
    now[0] += .01
    session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
    assert sent[-1].mode == STOP
    submit(authority, token, 4, now[0])
    now[0] += .01
    session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
    submit(authority, token, 5, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0], yaw=.6, stop_epoch=sent[-1].stop_epoch), sent.append)
    assert sent[-1].mode == HEADING and sent[-1].heading == pytest.approx(.6)
    authority.abort('terminal_closed')
    assert session.finish() == 'discarded'


def test_focus_loss_stops_and_requires_a_new_neutral_input(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    assert authority.focus_lost(token, 2, now[0])
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == STOP and authority.snapshot().status == 'open'
    assert not authority.submit(token, 3, frozenset('w'), frozenset(), now[0])
    submit(authority, token, 4, now[0])
    submit(authority, token, 5, now[0], 'w')
    now[0] += .01
    session.step(feedback(now[0], yaw=.7, stop_epoch=sent[-1].stop_epoch), sent.append)
    assert sent[-1].mode == HEADING and sent[-1].heading == pytest.approx(.7)
    authority.abort('terminal_closed')
    assert session.finish() == 'discarded'


def test_failed_command_sink_revokes_session_and_preserves_config(tmp_path):
    path, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    def failed_sink(_command):
        raise OSError('simulated publication failure')
    with pytest.raises(OSError):
        session.step(feedback(now[0]), failed_sink)
    assert authority.snapshot().reason == 'component_failed'
    now[0] += .01
    session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == STOP
    assert session.finish() == 'discarded' and path.read_text() == DEFAULT


def test_command_owner_conflict_is_reported_as_such_and_ends_session(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    class OwnershipError(RuntimeError):
        reason = 'ownership_conflict'
    def failed(_):
        raise OwnershipError('another command publisher')
    now[0] += .01
    with pytest.raises(OwnershipError):
        session.step(feedback(now[0]), failed)
    assert authority.snapshot().reason == 'ownership_conflict'


def test_quick_conflict_and_release_between_control_ticks_still_sends_stop(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == HEADING
    submit(authority, token, 2, now[0], 'wa')
    submit(authority, token, 3, now[0], '')
    submit(authority, token, 4, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == STOP and sent[-1].reason == 'direction_conflict'
    now[0] += .01; session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
    assert sent[-1].mode == STOP
    now[0] += .01; session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
    assert sent[-1].mode == HEADING


def test_quick_release_and_repress_between_control_ticks_still_sends_stop(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    submit(authority, token, 2, now[0], '')
    submit(authority, token, 3, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    assert sent[-1].mode == STOP


def test_release_before_new_conflict_cannot_clear_that_conflict(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    submit(authority, token, 2, now[0], '')
    submit(authority, token, 3, now[0], 'wa')
    submit(authority, token, 4, now[0], 'w')
    for _ in range(3):
        now[0] += .01
        session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
        assert sent[-1].mode == STOP
    submit(authority, token, 5, now[0], '')
    now[0] += .01; session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
    submit(authority, token, 6, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0], stop_epoch=sent[-1].stop_epoch), sent.append)
    assert sent[-1].mode == HEADING


def test_exit_during_conflict_keeps_end_stop_instead_of_replaying_input(tmp_path):
    _, authority, now, session, token, sent = create(tmp_path)
    session.step(feedback(now[0]), sent.append)
    submit(authority, token, 1, now[0], 'w')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    submit(authority, token, 2, now[0], 'wa')
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    assert authority.stop(token, now[0])
    now[0] += .01; session.step(feedback(now[0]), sent.append)
    epoch = sent[-1].stop_epoch
    now[0] += .01; session.step(feedback(now[0], stop_epoch=epoch), sent.append)
    assert sent[-1].mode == STOP and sent[-1].phase != 'conflict'
    assert session.finish() == 'unchanged'



def test_status_reports_feedback_freshness_without_inventing_values(tmp_path):
    _, _, now, session, _, sent = create(tmp_path)
    unknown = session.status()
    assert unknown['feedback_fresh'] is False and unknown['feedback_age_s'] is None
    session.step(feedback(now[0], yaw=.4), sent.append)
    now[0] += .1
    fresh = session.status()
    assert fresh['feedback_fresh'] is True
    assert fresh['feedback_age_s'] == pytest.approx(.1)
    assert fresh['actual_heading_rad'] == pytest.approx(.4)
    now[0] += .2
    stale = session.status()
    assert stale['feedback_fresh'] is False
    assert stale['feedback_age_s'] == pytest.approx(.3)
    assert stale['actual_heading_rad'] is None
