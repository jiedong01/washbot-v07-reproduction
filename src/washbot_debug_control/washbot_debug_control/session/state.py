from enum import Enum


class State(str, Enum):
    CREATED = "CREATED"
    PLANNED = "PLANNED"
    PREFLIGHT = "PREFLIGHT"
    STARTING = "STARTING"
    READY = "READY"
    WAITING_USER = "WAITING_USER"
    RUNNING = "RUNNING"
    COMPLETING = "COMPLETING"
    COMPLETED = "COMPLETED"
    ABORTING = "ABORTING"
    ABORTED = "ABORTED"
    FAILED = "FAILED"
    CLEANING = "CLEANING"
    CLEANED = "CLEANED"
    CLEANUP_FAILED = "CLEANUP_FAILED"


NEXT = {
    State.CREATED: {State.PLANNED, State.FAILED},
    State.PLANNED: {State.PREFLIGHT, State.FAILED, State.ABORTING},
    State.PREFLIGHT: {State.STARTING, State.FAILED, State.ABORTING},
    State.STARTING: {State.READY, State.FAILED, State.ABORTING},
    State.READY: {State.WAITING_USER, State.RUNNING, State.FAILED, State.ABORTING},
    State.WAITING_USER: {State.RUNNING, State.ABORTING, State.FAILED},
    State.RUNNING: {State.COMPLETING, State.ABORTING, State.FAILED},
    State.COMPLETING: {State.COMPLETED, State.CLEANING, State.FAILED, State.ABORTING},
    State.ABORTING: {State.ABORTED, State.FAILED},
    State.COMPLETED: {State.CLEANING}, State.ABORTED: {State.CLEANING},
    State.FAILED: {State.CLEANING}, State.CLEANING: {State.CLEANED, State.FAILED, State.COMPLETED, State.CLEANUP_FAILED},
    State.CLEANED: set(),
    State.CLEANUP_FAILED: set(),
}


def transition(current, target):
    current, target = State(current), State(target)
    if target not in NEXT[current]:
        raise ValueError(f"Illegal session transition {current.value} -> {target.value}")
    return target
