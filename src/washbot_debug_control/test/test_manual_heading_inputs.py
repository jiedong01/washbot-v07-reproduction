import math

import pytest

from washbot_debug_control.manual_heading_inputs import (
    ManualHeadingController,
    ManualSettings,
    STOP,
    HEADING,
)


def step(control, t, keys='', mouse='', yaw=0.0, stopped_epoch=None, valid=True):
    return control.update(
        now=t,
        keyboard=frozenset(keys),
        mouse=frozenset(mouse),
        measured_heading=yaw,
        heading_valid=valid,
        stopped_epoch=stopped_epoch,
    )


def test_release_and_restart_uses_measured_yaw():
    c = ManualHeadingController(ManualSettings())
    first = step(c, 0.0, 'w', yaw=1.0)
    assert (first.mode, first.vx, first.heading) == (HEADING, 0.05, 1.0)
    stopped = step(c, 0.1, yaw=1.1)
    assert stopped.mode == STOP and stopped.heading is None
    restarted = step(c, 0.2, 'w', yaw=1.2)
    assert restarted.mode == HEADING and restarted.heading == pytest.approx(1.2)


def test_turn_release_stops_and_restart_uses_measured_heading():
    c = ManualHeadingController(ManualSettings())
    step(c, 0.0, 'a')
    turning = step(c, 1.0, 'a')
    assert turning.vx == 0 and turning.heading == pytest.approx(math.radians(5))
    assert step(c, 1.1, yaw=0.01).mode == STOP
    restarted = step(c, 1.2, 'a', yaw=0.02)
    assert restarted.mode == HEADING and restarted.heading == pytest.approx(0.02)

@pytest.mark.parametrize(('key', 'sign'), [('a', 1), ('d', -1)])
def test_turn_keys_set_vehicle_front_direction(key, sign):
    c = ManualHeadingController(ManualSettings())
    step(c, 0.0, key)
    result = step(c, 1.0, key)
    assert result.vx == 0
    assert result.heading == pytest.approx(sign * math.radians(5))

def test_keyboard_mouse_merge_without_doubling():
    c = ManualHeadingController(ManualSettings())
    a = step(c, 0, 'w', 'w')
    assert a.vx == 0.05
    b = step(c, 0.1, '', 'w')
    assert b.mode == HEADING and b.vx == 0.05
    assert step(c, 0.2).mode == STOP


def test_opposite_inputs_stop_until_all_released():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'w')
    conflict = step(c, 0.1, 'w', 's')
    assert conflict.mode == STOP and conflict.phase == 'conflict'
    assert step(c, 0.2, 'w').mode == STOP
    assert step(c, 0.3).mode == STOP
    assert step(c, 0.4, 'w').mode == HEADING


def test_reversal_needs_fresh_stop_and_still_held():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'w')
    waiting = step(c, 0.1, 's')
    assert waiting.mode == STOP and waiting.phase == 'waiting_stop'
    assert step(c, 0.2, 's', stopped_epoch=waiting.stop_epoch - 1).mode == STOP
    accepted = step(c, 0.3, 's', yaw=1.2, stopped_epoch=waiting.stop_epoch)
    assert accepted.mode == HEADING and accepted.vx == -0.05
    assert accepted.heading == pytest.approx(1.2)


def test_release_reversal_during_wait_never_queues_motion():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'w')
    waiting = step(c, 0.1, 's')
    assert step(c, 0.2).mode == STOP
    assert step(c, 0.3, stopped_epoch=waiting.stop_epoch).mode == STOP
    assert step(c, 0.4).mode == STOP


def test_switch_turn_direction_restarts_from_actual_heading():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'a', yaw=1)
    step(c, 1, 'a', yaw=1)
    pending = step(c, 1.1, 'd', yaw=1.03)
    assert pending.mode == STOP and pending.phase == 'waiting_stop'
    switched = step(c, 1.2, 'd', yaw=1.04, stopped_epoch=pending.stop_epoch)
    assert switched.mode == HEADING and switched.vx == 0
    assert switched.heading == pytest.approx(1.04)
    next_command = step(c, 1.3, 'd', yaw=1.04)
    assert next_command.heading < 1.04

def test_heading_limit_wrap_and_no_accumulated_turn():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'a', yaw=math.radians(179))
    limited = step(c, 10, 'a', yaw=math.radians(179))
    error = math.atan2(math.sin(limited.heading-math.radians(179)),
                       math.cos(limited.heading-math.radians(179)))
    assert error == pytest.approx(math.radians(10))
    assert limited.heading < 0
    same = step(c, 20, 'a', yaw=math.radians(179))
    assert same.heading == pytest.approx(limited.heading)
    followed = step(c, 21, 'a', yaw=math.radians(-178))
    diff = math.atan2(math.sin(followed.heading-math.radians(-178)),
                      math.cos(followed.heading-math.radians(-178)))
    assert diff == pytest.approx(math.radians(10))


def test_focus_loss_requires_all_inputs_release_and_repress():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'w')
    assert c.focus_lost(0.1).mode == STOP
    assert step(c, 0.2, 'w').mode == STOP
    assert step(c, 0.3).mode == STOP
    assert step(c, 0.4, 'w', yaw=0.6).heading == pytest.approx(0.6)


def test_feedback_failure_latches_and_stop_timeout_ends_session():
    c = ManualHeadingController(ManualSettings())
    step(c, 0, 'w')
    bad = step(c, 0.1, 'w', valid=False)
    assert bad.mode == STOP and bad.phase == 'failed'
    assert step(c, 0.2, 'w').phase == 'failed'
    other = ManualHeadingController(ManualSettings(stop_timeout=2.0))
    step(other, 0, 'w')
    assert step(other, 0.1, 's').phase == 'waiting_stop'
    assert step(other, 2.1, 's').phase == 'failed'


def test_rejects_invalid_settings_and_non_monotonic_time():
    with pytest.raises(ValueError):
        ManualSettings(lead_degrees=180)
    with pytest.raises(ValueError):
        ManualSettings(turn_degrees_per_second=True)
    c = ManualHeadingController(ManualSettings())
    step(c, 1, 'w')
    result = step(c, 0.9, 'w')
    assert result.mode == STOP and result.phase == 'failed'


@pytest.mark.parametrize(
    ('keyboard', 'mouse'),
    [('wa', ''), ('w', 'd'), ('sa', ''), ('s', 'd'), ('ws', ''), ('ad', '')],
)
def test_any_two_distinct_directions_stop_until_released(keyboard, mouse):
    control = ManualHeadingController(ManualSettings())
    conflict = step(control, 0.0, keys=keyboard, mouse=mouse)
    assert conflict.mode == STOP and conflict.phase == 'conflict'
    assert step(control, 0.1, keys=keyboard[:1]).mode == STOP
    assert step(control, 0.2).mode == STOP
    assert step(control, 0.3, keys='w').mode == HEADING


@pytest.mark.parametrize(('previous', 'new'), [
    ('w', 'a'), ('w', 'd'), ('s', 'a'), ('s', 'd'),
    ('a', 'w'), ('a', 's'), ('d', 'w'), ('d', 's'),
    ('w', 's'), ('s', 'w'), ('a', 'd'), ('d', 'a'),
])
def test_single_direction_change_waits_for_current_stop(previous, new):
    control = ManualHeadingController(ManualSettings())
    assert step(control, 0.0, previous, yaw=0.3).mode == HEADING
    waiting = step(control, 0.1, new, yaw=0.4)
    assert waiting.mode == STOP and waiting.phase == 'waiting_stop'
    assert step(control, 0.2, new, yaw=0.5, stopped_epoch=waiting.stop_epoch - 1).mode == STOP
    result = step(control, 0.3, new, yaw=1.1, stopped_epoch=waiting.stop_epoch)
    assert result.mode == HEADING and result.heading == pytest.approx(1.1)


def test_release_while_stop_pending_cancels_direction_change():
    control = ManualHeadingController(ManualSettings())
    step(control, 0.0, 'w')
    pending = step(control, 0.1, 'a')
    assert pending.mode == STOP and pending.phase == 'waiting_stop'
    assert step(control, 0.2).mode == STOP
    assert step(control, 0.3, stopped_epoch=pending.stop_epoch).mode == STOP
