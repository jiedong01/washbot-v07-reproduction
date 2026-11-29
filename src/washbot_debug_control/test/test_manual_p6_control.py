"""P6 manual input contract; no ROS or network is used in these tests."""
from dataclasses import replace
import pytest

from washbot_debug_control.manual_p6_control import ManualP6Control, P6View


class Rig:
    def __init__(self):
        self.now = 1_000_000_000
        self.sent = []
        self.view = P6View(identity=(11, 22, 33), active=True, healthy=True,
                           reason='active', stop_id=17, stop_state=3,
                           goal_id=0, goal_direction=0, stopped_link=True)
        self.control = ManualP6Control(self.publish, timeout_ms=300,
                                       stop_timeout_s=2, clock_ns=lambda: self.now)
        self.control.observe(self.view)
    def publish(self, sequence, direction, issued, valid):
        self.sent.append((sequence, direction, issued, valid))
    def inputs(self, *keys):
        self.control.input(frozenset(keys), self.now)
    def advance(self, ms):
        self.now += ms * 1_000_000
    def update(self, **changes):
        self.view = replace(self.view, **changes)
        self.control.observe(self.view)
    def confirmed(self, stop_id=18):
        self.update(stop_id=stop_id, stop_state=3)


@pytest.mark.parametrize(('key', 'direction'), [('w', 1), ('s', 2), ('a', 3), ('d', 4)])
def test_each_direction_uses_confirmed_input_time_and_consecutive_sequence(key, direction):
    r = Rig()
    r.inputs(key)
    r.advance(100)
    r.inputs(key)
    r.advance(1)
    r.inputs()
    assert r.sent == [(1, direction, 1_000_000_000, 300),
                      (2, direction, 1_100_000_000, 300),
                      (3, 0, 1_101_000_000, 300)]


def test_no_stale_stop_snapshot_confirms_later_stop():
    r = Rig()
    r.inputs('w')
    r.inputs()
    r.update(stop_id=17, stop_state=3)
    assert r.control.status()['stopped_confirmed'] is False
    r.update(stop_id=18, stop_state=2)
    assert r.control.status()['stopped_confirmed'] is False
    r.confirmed()
    assert r.control.status()['stopped_confirmed'] is True


def test_normal_direction_change_waits_for_this_stop_and_uses_held_fresh_input():
    r = Rig()
    r.inputs('w')
    r.advance(10)
    r.inputs('s')
    assert [m[1] for m in r.sent] == [1, 0]
    r.advance(100)
    r.inputs('s')
    r.update(stop_id=17, stop_state=3)
    assert [m[1] for m in r.sent] == [1, 0]
    r.confirmed()
    assert r.sent[-1] == (3, 2, 1_110_000_000, 300)


def test_release_while_waiting_cancels_pending_direction():
    r = Rig()
    r.inputs('w')
    r.inputs('a')
    r.advance(30)
    r.inputs()
    r.confirmed()
    assert [m[1] for m in r.sent] == [1, 0, 0]


def test_conflict_needs_all_released_then_new_press():
    r = Rig()
    r.inputs('w')
    r.inputs('w', 'a')
    r.inputs('a')
    assert [m[1] for m in r.sent] == [1, 0]
    assert r.control.status()['reason'] in ('direction_conflict', 'release_all_inputs')
    r.inputs()
    r.confirmed()
    assert [m[1] for m in r.sent] == [1, 0, 0]
    r.inputs('a')
    assert r.sent[-1][1] == 3


def test_release_and_repress_between_ticks_cannot_consume_stop():
    r = Rig()
    r.inputs('w')
    r.inputs()
    r.inputs('w')
    assert [m[1] for m in r.sent] == [1, 0]
    r.confirmed()
    assert [m[1] for m in r.sent] == [1, 0, 1]
    assert [m[0] for m in r.sent] == [1, 2, 3]


def test_waiting_input_expiry_does_not_revive_motion():
    r = Rig()
    r.inputs('w')
    r.inputs('d')
    r.advance(301)
    r.confirmed()
    assert [m[1] for m in r.sent] == [1, 0]
    assert r.control.status()['reason'] == 'input_timeout'


def test_identity_change_stops_and_old_confirmation_cannot_complete():
    r = Rig()
    r.inputs('w')
    r.update(identity=(11, 99, 33))
    assert r.sent[-1][1] == 0
    assert r.control.status()['reason'] == 'identity_changed'
    r.confirmed()
    assert r.control.status()['stopped_confirmed'] is False


def test_feedback_failure_stops_and_never_replays_held_direction():
    r = Rig()
    r.inputs('w')
    r.update(healthy=False, reason='fault')
    assert r.sent[-1][1] == 0
    r.update(healthy=True, reason='active')
    r.inputs('w')
    assert [m[1] for m in r.sent] == [1, 0]
    assert r.control.status()['reason'] == 'feedback_unavailable'


def test_stop_timeout_is_not_reported_as_confirmed():
    r = Rig()
    r.inputs('w')
    r.inputs()
    r.advance(2001)
    r.control.tick()
    assert r.control.status()['stopped_confirmed'] is False
    assert r.control.status()['reason'] == 'stop_not_confirmed'


def test_queued_new_goal_never_displays_previous_goal_as_accepted():
    r = Rig()
    r.update(goal_id=70, goal_direction=1, target=50, progress=20,
             action_id=3, revision=2, motion_phase=1)
    r.inputs('w')
    assert r.control.status()['goal_accepted'] is False
    r.update(goal_id=70, goal_direction=1, motion_phase=2)
    assert r.control.status()['request_id'] is None
    r.update(goal_id=71, goal_direction=1, motion_phase=2)
    assert r.control.status()['request_id'] == 71
    r.advance(10)
    r.inputs('a')
    r.confirmed()
    assert r.control.status()['request_id'] is None


def test_motion_fault_stops_even_when_session_reason_is_active():
    r = Rig()
    r.inputs('w')
    r.update(motion_phase=5, reason='active')
    assert r.sent[-1][1] == 0
    assert r.control.status()['ready'] is False
    assert r.control.status()['reason'] == 'feedback_unavailable'


def test_timer_does_not_renew_held_input():
    r = Rig()
    r.inputs('w')
    r.advance(100)
    r.control.tick()
    assert [x[1] for x in r.sent] == [1]


def test_sequence_exhaustion_reserves_last_value_for_stop_without_wrap():
    from washbot_debug_control.manual_p6_control import MAX_SEQUENCE
    r = Rig()
    r.control._sequence = MAX_SEQUENCE - 1
    r.inputs('w')
    assert [(m[0], m[1]) for m in r.sent] == [(MAX_SEQUENCE, 0)]
    r.inputs('w')
    assert len(r.sent) == 1
    assert r.control.status()['reason'] == 'sequence_exhausted'


def test_expected_switch_wait_is_not_ready_but_retains_fresh_new_direction():
    r = Rig()
    r.inputs('w')
    r.advance(10)
    r.inputs('s')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2)
    status = r.control.status()
    assert not status['ready'] and status['accepting_input']
    r.advance(60)
    r.inputs('s')
    r.update(stop_id=18, stop_state=3)
    assert [m[1] for m in r.sent] == [1, 0]
    r.update(reason='active', motion_phase=1)
    assert r.sent[-1][1] == 2


def test_unexplained_stop_or_health_wait_discards_old_hold():
    r = Rig()
    r.inputs('w')
    r.update(reason='awaiting_stop_confirmation_or_health', motion_phase=0)
    assert r.sent[-1][1] == 0
    assert not r.control.status()['ready']
    r.update(reason='active', motion_phase=1, stop_id=18, stop_state=3)
    assert [m[1] for m in r.sent] == [1, 0]



def test_fault_latch_needs_fresh_neutral_after_stopped_and_healthy_then_new_press():
    r = Rig()
    r.inputs('w')
    r.advance(5)
    r.update(reason='awaiting_stop_confirmation_or_health', motion_phase=0,
             stop_id=18, stop_state=2)
    assert r.sent[-1][1:] == (0, 0, 0)
    r.advance(10)
    r.inputs()  # too early to release the owner's fault latch
    r.update(reason='awaiting_release', motion_phase=0, stop_id=18, stop_state=3)
    r.advance(100)
    r.inputs()  # fresh neutral confirmation after STOPPED and health
    assert r.sent[-1][1:] == (0, r.now, 300)
    r.update(reason='active', motion_phase=1)
    assert [m[1] for m in r.sent if m[1] != 0] == [1]
    r.advance(10)
    r.inputs('a')
    assert r.sent[-1][1] == 3


@pytest.mark.parametrize('changes', [
    {'identity': (11, 99, 33)},
    {'healthy': False},
    {'motion_phase': 5},
    {'reason': 'awaiting_stop_confirmation_or_health', 'motion_phase': 0},
    {'stop_id': 19},
])
def test_switch_wait_cannot_revive_old_hold_after_fault(changes):
    r = Rig()
    r.inputs('w')
    r.advance(10)
    r.inputs('s')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2)
    r.update(**changes)
    r.update(reason='active', motion_phase=1, stop_id=18, stop_state=3)
    assert [m[1] for m in r.sent if m[1] == 2] == []


def test_normal_stop_transient_interlock_retains_fresh_input_but_never_moves_until_clear():
    r = Rig()
    r.inputs('w')
    r.advance(10)
    r.inputs('s')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2,
             healthy=False, feedback_valid=True, blocked=True)
    assert not r.control.status()['ready']
    assert r.control.status()['accepting_input']
    r.advance(100)
    r.inputs('s')
    r.update(stop_state=3)
    assert [m[1] for m in r.sent] == [1, 0]
    r.update(reason='active', motion_phase=1, healthy=True, blocked=False)
    assert r.sent[-1][1] == 2


def test_stop_wait_persistent_block_ends_without_replaying_held_input():
    r = Rig()
    r.inputs('w')
    r.inputs('s')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2,
             healthy=False, feedback_valid=True, blocked=True)
    r.update(stop_state=3)
    r.advance(2001)
    r.control.tick()
    assert r.control.status()['phase'] == 'failed'
    r.update(reason='active', motion_phase=1, healthy=True, blocked=False)
    assert [m[1] for m in r.sent if m[1] == 2] == []


def test_interlock_before_stop_snapshot_never_publishes_new_direction():
    r = Rig()
    r.inputs('w')
    r.inputs('s')
    r.update(reason='active_motion_locked', motion_phase=2, stop_id=17, stop_state=3,
             healthy=False, feedback_valid=True, blocked=True)
    r.advance(100)
    r.inputs('s')
    assert [m[1] for m in r.sent] == [1, 0]
    r.update(motion_phase=3, stop_id=18, stop_state=2)
    r.update(motion_phase=1, stop_state=3, healthy=True, blocked=False, reason='active')
    assert r.sent[-1][1] == 2



def test_explicit_fault_during_expected_stop_cancels_old_hold():
    r = Rig()
    r.inputs('w')
    r.inputs('s')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2,
             healthy=False, feedback_valid=True, blocked=True)
    r.update(fault=True, feedback_valid=False)
    r.update(fault=False, feedback_valid=True, blocked=False, healthy=True,
             reason='active', motion_phase=1, stop_id=18, stop_state=3)
    assert r.control.status()['phase'] == 'failed'
    assert [m[1] for m in r.sent if m[1] == 2] == []



def test_conflict_stop_can_wait_through_local_interlock_without_old_input_replay():
    r = Rig()
    r.inputs('w')
    r.inputs('w', 'a')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2,
             healthy=False, feedback_valid=True, blocked=True)
    r.inputs('a')
    assert [m[1] for m in r.sent if m[1] == 3] == []
    r.inputs()
    r.update(reason='active', motion_phase=1, stop_id=18, stop_state=3,
             healthy=True, feedback_valid=True, blocked=False)
    r.inputs('a')
    assert r.sent[-1][1] == 3


def test_terminal_stop_waits_through_local_interlock_for_matching_stopped():
    r = Rig()
    r.inputs('w')
    r.control.end('terminal_requested_exit')
    r.update(reason='active_motion_locked', motion_phase=3, stop_id=18, stop_state=2,
             healthy=False, feedback_valid=True, blocked=True)
    assert r.control.status()['phase'] == 'stopping'
    r.update(reason='active', motion_phase=1, stop_id=18, stop_state=3,
             healthy=True, feedback_valid=True, blocked=False)
    assert r.control.status()['stopped_confirmed']

