"""Explicit mapping from the real product RobotState message."""

from typing import Any

from .schemas import RobotState


class RobotStateMappingError(ValueError):
    """Raised when the upstream product RobotState is incomplete."""


def _required(message: Any, field: str) -> Any:
    """Read one named ROS field without serializing the message internals."""
    if not hasattr(message, field):
        raise RobotStateMappingError(
            f'RobotState message is missing required field: {field}'
        )
    return getattr(message, field)


def _optional(message: Any, field: str, default: Any = None) -> Any:
    """Read an optional ROS field explicitly."""
    return getattr(message, field, default)


_TASK_STATE_NAMES = {
    0: 'IDLE',
    1: 'PREPARING',
    2: 'NAVIGATING_TO_START',
    10: 'MAPPING',
    11: 'PRE_WASH',
    12: 'RINSE_1',
    13: 'MAIN_WASH',
    14: 'RINSE_2',
    20: 'PAUSED',
    30: 'NAVIGATING_HOME',
    40: 'COMPLETED',
    50: 'FAILED',
}


def _task_state_name(value: Any) -> str:
    return _TASK_STATE_NAMES.get(int(value), 'UNKNOWN')


def _robot_mode(
    communication_ready: bool,
    task_state: str,
    navigation_state: str,
) -> str:
    if not communication_ready:
        return 'OFFLINE'
    if task_state in {
        'MAPPING', 'PRE_WASH', 'RINSE_1', 'MAIN_WASH', 'RINSE_2'
    }:
        return 'WASHING'
    if task_state in {'NAVIGATING_TO_START', 'NAVIGATING_HOME'}:
        return 'NAVIGATING'
    if navigation_state.startswith(('mapping:', 'patrol:')):
        return 'NAVIGATING'
    if task_state == 'FAILED':
        return 'ERROR'
    if task_state == 'PAUSED':
        return 'PAUSED'
    return 'IDLE'


def map_robot_state_message(
    message: Any,
    *,
    default_robot_id: str,
    default_robot_name: str,
) -> RobotState:
    """Map the real nested ``washbot_msgs/RobotState`` into API v1.

    The upstream message intentionally contains a nested ``TaskState`` and
    validity flags.  API v1 keeps a small stable product schema; it does not
    expose ROS message layout or copy ``__dict__``.
    """
    robot_id = _optional(message, 'robot_id', default_robot_id)
    robot_name = _optional(message, 'robot_name', default_robot_name)
    task = _required(message, 'task')
    communication_ready = bool(_required(message, 'communication_ready'))
    task_state = _task_state_name(_required(task, 'state'))
    task_type = _optional(task, 'task_type', '')
    target_waypoint = _optional(task, 'target_waypoint', '')
    navigation_state = str(_optional(message, 'navigation_state', '') or '')
    return RobotState(
        robot_id=str(robot_id),
        robot_name=str(robot_name),
        online=communication_ready,
        robot_mode=_robot_mode(
            communication_ready, task_state, navigation_state
        ),
        task_state=task_state,
        task_type=(
            None
            if task_type in (None, '')
            else str(task_type)
        ),
        motion_allowed=bool(_required(message, 'motion_allowed')),
        current_waypoint=(
            None
            if target_waypoint in (None, '')
            else str(target_waypoint)
        ),
    )
