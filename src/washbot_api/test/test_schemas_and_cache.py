"""Unit tests for stable schemas, validation and the ROS-thread cache."""

import threading

import pytest

from washbot_api.ros_mapper import (
    RobotStateMappingError,
    map_robot_state_message,
)
from washbot_api.schemas import (
    GotoWaypointRequest,
    RobotState,
    StartTaskRequest,
)
from washbot_api.state_cache import LatestStateCache


def state() -> RobotState:
    return RobotState(
        robot_id='washbot-001',
        robot_name='WashBot',
        online=True,
        robot_mode='IDLE',
        task_state='IDLE',
        task_type=None,
        motion_allowed=True,
        current_waypoint=None,
    )


def test_auto_and_manual_program_validation():
    assert StartTaskRequest(
        mode='AUTO', program='AUTO_FULL', after_finish='HOME'
    ).program.value == 'AUTO_FULL'
    assert StartTaskRequest(
        mode='MANUAL', program='RINSE', after_finish='HOME'
    ).program.value == 'RINSE'
    with pytest.raises(ValueError):
        StartTaskRequest(mode='AUTO', program='RINSE')
    with pytest.raises(ValueError):
        StartTaskRequest(mode='MANUAL', program='AUTO_FULL')
    with pytest.raises(ValueError):
        StartTaskRequest(
            mode='AUTO', program='AUTO_FULL', after_finish='FRONT_LEFT'
        )


def test_invalid_waypoint_is_rejected():
    with pytest.raises(ValueError):
        GotoWaypointRequest(waypoint='NOT_A_WAYPOINT')


def test_state_cache_is_thread_safe_and_keeps_latest_state():
    cache = LatestStateCache()
    values = [
        state().model_copy(update={'task_state': str(index)})
        for index in range(30)
    ]
    threads = [
        threading.Thread(target=cache.update, args=(value,))
        for value in values
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert cache.ready
    assert cache.get() is not None
    assert cache.get().sequence == len(values)


def test_mapper_uses_explicit_fields_and_rejects_incomplete_message():
    class Task:
        state = 0
        task_type = ''
        target_waypoint = ''

    class Message:
        task = Task()
        communication_ready = True
        motion_allowed = True
        navigation_state = 'idle'

    mapped = map_robot_state_message(
        Message(), default_robot_id='washbot-001', default_robot_name='WashBot'
    )
    assert mapped == state()

    class Incomplete:
        communication_ready = True

    with pytest.raises(RobotStateMappingError):
        map_robot_state_message(
            Incomplete(),
            default_robot_id='washbot-001',
            default_robot_name='WashBot',
        )
