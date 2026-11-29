"""Pure wash task state machine for the five-lap product flow."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# Keep numeric values aligned with washbot_msgs/msg/TaskState.msg.
IDLE = 0
PREPARING = 1
NAVIGATING_TO_START = 2
MAPPING = 10
PRE_WASH = 11
RINSE_1 = 12
MAIN_WASH = 13
RINSE_2 = 14
PAUSED = 20
NAVIGATING_HOME = 30
COMPLETED = 40
FAILED = 50

LAP_TOTAL = 5

LAP_SEQUENCE: List[Tuple[int, int, str, str]] = [
    # state, lap_index, stage, executor_key
    (MAPPING, 1, '建图', 'mapping'),
    (PRE_WASH, 2, '预洗', 'patrol'),
    (RINSE_1, 3, '冲水', 'patrol'),
    (MAIN_WASH, 4, '正洗', 'patrol'),
    (RINSE_2, 5, '冲水', 'patrol'),
]

STAGE_BY_STATE: Dict[int, str] = {
    IDLE: '空闲',
    PREPARING: '准备中',
    NAVIGATING_TO_START: '前往起点',
    MAPPING: '建图',
    PRE_WASH: '预洗',
    RINSE_1: '冲水',
    MAIN_WASH: '正洗',
    RINSE_2: '冲水',
    PAUSED: '暂停',
    NAVIGATING_HOME: '返回HOME',
    COMPLETED: '完成',
    FAILED: '失败',
}

ACTIVE_LAP_STATES = {MAPPING, PRE_WASH, RINSE_1, MAIN_WASH, RINSE_2}
PAUSABLE_STATES = ACTIVE_LAP_STATES | {NAVIGATING_TO_START, NAVIGATING_HOME}


@dataclass
class TaskSnapshot:
    state: int = IDLE
    task_type: str = ''
    progress: float = 0.0
    lap_index: int = 0
    lap_total: int = LAP_TOTAL
    stage: str = STAGE_BY_STATE[IDLE]
    target_waypoint: str = ''
    error: str = ''
    after_finish: str = 'HOME'
    lap_progress: float = 0.0
    paused_from: Optional[int] = None
    lap_cursor: int = 0


@dataclass
class TaskStateMachine:
    """Product-layer lifecycle only; does not evaluate hardware safety."""

    snapshot: TaskSnapshot = field(default_factory=TaskSnapshot)

    def start(self, admitted: bool, reason: str = '') -> Tuple[bool, str]:
        if self.snapshot.state not in (IDLE, COMPLETED, FAILED):
            return False, 'busy'
        if not admitted:
            self.snapshot.state = FAILED
            self.snapshot.error = reason or 'admission_denied'
            self.snapshot.stage = STAGE_BY_STATE[FAILED]
            return False, self.snapshot.error
        self.snapshot = TaskSnapshot(
            state=PREPARING,
            task_type='wash',
            stage=STAGE_BY_STATE[PREPARING],
            after_finish=self.snapshot.after_finish or 'HOME',
        )
        return True, 'preparing'

    def set_after_finish(self, action: str) -> None:
        self.snapshot.after_finish = str(action or 'HOME')

    def begin_navigating_to_start(self, waypoint: str = 'WASH_START') -> None:
        self.snapshot.state = NAVIGATING_TO_START
        self.snapshot.target_waypoint = waypoint
        self.snapshot.stage = STAGE_BY_STATE[NAVIGATING_TO_START]
        self._recompute_progress()

    def begin_laps(self) -> Tuple[int, int, str, str]:
        self.snapshot.lap_cursor = 0
        return self._enter_lap(0)

    def current_lap(self) -> Optional[Tuple[int, int, str, str]]:
        if not (0 <= self.snapshot.lap_cursor < len(LAP_SEQUENCE)):
            return None
        return LAP_SEQUENCE[self.snapshot.lap_cursor]

    def _enter_lap(self, cursor: int) -> Tuple[int, int, str, str]:
        state, lap_index, stage, executor = LAP_SEQUENCE[cursor]
        self.snapshot.lap_cursor = cursor
        self.snapshot.state = state
        self.snapshot.lap_index = lap_index
        self.snapshot.stage = stage
        self.snapshot.lap_progress = 0.0
        self.snapshot.target_waypoint = ''
        self.snapshot.error = ''
        self._recompute_progress()
        return state, lap_index, stage, executor

    def set_lap_progress(self, value: float) -> None:
        self.snapshot.lap_progress = max(0.0, min(1.0, float(value)))
        self._recompute_progress()

    def advance_after_lap(self) -> Optional[Tuple[int, int, str, str]]:
        next_cursor = self.snapshot.lap_cursor + 1
        if next_cursor >= len(LAP_SEQUENCE):
            return None
        return self._enter_lap(next_cursor)

    def begin_navigating_home(self) -> None:
        self.snapshot.state = NAVIGATING_HOME
        self.snapshot.target_waypoint = self.snapshot.after_finish or 'HOME'
        self.snapshot.stage = STAGE_BY_STATE[NAVIGATING_HOME]
        self.snapshot.lap_index = LAP_TOTAL
        self.snapshot.lap_progress = 1.0
        self._recompute_progress()

    def complete(self) -> None:
        self.snapshot.state = COMPLETED
        self.snapshot.stage = STAGE_BY_STATE[COMPLETED]
        self.snapshot.progress = 1.0
        self.snapshot.lap_progress = 1.0
        self.snapshot.error = ''
        self.snapshot.target_waypoint = ''

    def fail(self, error: str) -> None:
        self.snapshot.state = FAILED
        self.snapshot.error = error
        self.snapshot.stage = STAGE_BY_STATE[FAILED]

    def pause(self) -> Tuple[bool, str]:
        if self.snapshot.state not in PAUSABLE_STATES:
            return False, 'not_pausable'
        self.snapshot.paused_from = self.snapshot.state
        self.snapshot.state = PAUSED
        self.snapshot.stage = STAGE_BY_STATE[PAUSED]
        return True, 'paused'

    def resume(self) -> Tuple[bool, str, Optional[int]]:
        if self.snapshot.state != PAUSED or self.snapshot.paused_from is None:
            return False, 'not_paused', None
        restored = self.snapshot.paused_from
        self.snapshot.state = restored
        self.snapshot.stage = STAGE_BY_STATE.get(
            restored, self.snapshot.stage
        )
        self.snapshot.paused_from = None
        return True, 'resumed', restored

    def cancel(self) -> None:
        self.snapshot.state = IDLE
        self.snapshot.stage = STAGE_BY_STATE[IDLE]
        self.snapshot.task_type = ''
        self.snapshot.progress = 0.0
        self.snapshot.lap_index = 0
        self.snapshot.lap_progress = 0.0
        self.snapshot.target_waypoint = ''
        self.snapshot.error = 'cancelled'
        self.snapshot.paused_from = None
        self.snapshot.lap_cursor = 0

    def _recompute_progress(self) -> None:
        if self.snapshot.state in (IDLE, PREPARING):
            self.snapshot.progress = 0.0
            return
        if self.snapshot.state == COMPLETED:
            self.snapshot.progress = 1.0
            return
        lap_index = max(1, int(self.snapshot.lap_index or 1))
        if self.snapshot.state == NAVIGATING_TO_START:
            lap_index = 1
            lap_progress = 0.0
        elif self.snapshot.state == NAVIGATING_HOME:
            self.snapshot.progress = (
                (LAP_TOTAL - 1) + self.snapshot.lap_progress
            ) / float(LAP_TOTAL)
            return
        else:
            lap_progress = self.snapshot.lap_progress
        self.snapshot.progress = (
            (lap_index - 1) + lap_progress
        ) / float(LAP_TOTAL)
