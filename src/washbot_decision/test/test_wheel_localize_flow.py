"""Unit tests for mapping-complete -> wheel localize gate helpers."""

from washbot_decision import task_state_machine as tsm


def test_pre_wash_is_second_lap_stage():
    machine = tsm.TaskStateMachine()
    machine.begin_laps()
    # lap 0 is mapping
    nxt = machine.advance_after_lap()
    assert nxt is not None
    state, lap_index, stage, executor = nxt
    assert state == tsm.PRE_WASH
    assert lap_index == 2
    assert stage == '预洗'
    assert executor == 'patrol'
