import pytest
from washbot_debug_control.session.state import State, transition


def test_normal_lifecycle():
    state = State.CREATED
    for target in (State.PLANNED, State.PREFLIGHT, State.STARTING, State.READY, State.RUNNING, State.COMPLETING, State.COMPLETED, State.CLEANING, State.CLEANED):
        state = transition(state, target)
    assert state == State.CLEANED


@pytest.mark.parametrize("source,target", [(State.CREATED, State.RUNNING), (State.WAITING_USER, State.COMPLETED), (State.CLEANED, State.STARTING)])
def test_invalid_transition(source, target):
    with pytest.raises(ValueError):
        transition(source, target)
