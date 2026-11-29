"""Unit tests for five-lap TaskStateMachine."""

from washbot_decision import task_state_machine as tsm


def test_admission_false_rejects_start():
    machine = tsm.TaskStateMachine()
    ok, reason = machine.start(admitted=False, reason='gate_denied')
    assert not ok
    assert machine.snapshot.state == tsm.FAILED
    assert reason == 'gate_denied'


def test_five_lap_order_and_progress():
    machine = tsm.TaskStateMachine()
    ok, _ = machine.start(admitted=True)
    assert ok
    assert machine.snapshot.state == tsm.PREPARING

    states = []
    first = machine.begin_laps()
    states.append(first[0])
    machine.set_lap_progress(1.0)
    while True:
        nxt = machine.advance_after_lap()
        if nxt is None:
            break
        states.append(nxt[0])
        machine.set_lap_progress(1.0)

    assert states == [
        tsm.MAPPING,
        tsm.PRE_WASH,
        tsm.RINSE_1,
        tsm.MAIN_WASH,
        tsm.RINSE_2,
    ]
    machine.begin_navigating_home()
    assert machine.snapshot.state == tsm.NAVIGATING_HOME
    assert machine.snapshot.target_waypoint == 'HOME'
    machine.complete()
    assert machine.snapshot.state == tsm.COMPLETED
    assert machine.snapshot.progress == 1.0


def test_pause_resume_preserves_lap():
    machine = tsm.TaskStateMachine()
    machine.start(admitted=True)
    machine.begin_laps()
    machine.advance_after_lap()  # PRE_WASH
    assert machine.snapshot.state == tsm.PRE_WASH
    assert machine.snapshot.lap_index == 2
    ok, reason = machine.pause()
    assert ok and reason == 'paused'
    assert machine.snapshot.state == tsm.PAUSED
    ok, reason, restored = machine.resume()
    assert ok and restored == tsm.PRE_WASH
    assert machine.snapshot.lap_index == 2


def test_cancel_returns_idle():
    machine = tsm.TaskStateMachine()
    machine.start(admitted=True)
    machine.begin_laps()
    machine.cancel()
    assert machine.snapshot.state == tsm.IDLE
    assert machine.snapshot.error == 'cancelled'


def test_progress_formula():
    machine = tsm.TaskStateMachine()
    machine.start(admitted=True)
    machine.begin_laps()  # lap 1
    machine.set_lap_progress(0.5)
    assert abs(machine.snapshot.progress - 0.5 / 5.0) < 1e-6
    machine.advance_after_lap()  # lap 2
    machine.set_lap_progress(0.0)
    assert abs(machine.snapshot.progress - 1.0 / 5.0) < 1e-6
