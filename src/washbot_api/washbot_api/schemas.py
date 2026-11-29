"""Stable HTTP and WebSocket schemas for API v1."""

from datetime import datetime
from enum import Enum
from typing import Optional

from pydantic import BaseModel, ConfigDict, Field, model_validator


class TaskMode(str, Enum):
    """Product task selection mode."""

    AUTO = 'AUTO'
    MANUAL = 'MANUAL'


class TaskProgram(str, Enum):
    """Product task program names exposed to the app."""

    AUTO_FULL = 'AUTO_FULL'
    RINSE = 'RINSE'
    PREWASH_FOAM = 'PREWASH_FOAM'
    WASH_FOAM = 'WASH_FOAM'


class AfterFinish(str, Enum):
    """The only supported first-version task destination."""

    HOME = 'HOME'


class WaypointName(str, Enum):
    """Fixed product waypoint names."""

    FRONT_LEFT = 'FRONT_LEFT'
    REAR_LEFT = 'REAR_LEFT'
    FRONT_RIGHT = 'FRONT_RIGHT'
    REAR_RIGHT = 'REAR_RIGHT'
    HOME = 'HOME'


class StartTaskRequest(BaseModel):
    """Request to start a product-level wash program."""

    model_config = ConfigDict(extra='forbid')

    mode: TaskMode
    program: TaskProgram
    after_finish: AfterFinish = AfterFinish.HOME

    @model_validator(mode='after')
    def validate_program_for_mode(self) -> 'StartTaskRequest':
        if (
            self.mode is TaskMode.AUTO
            and self.program is not TaskProgram.AUTO_FULL
        ):
            raise ValueError('AUTO mode only supports AUTO_FULL')
        if (
            self.mode is TaskMode.MANUAL
            and self.program is TaskProgram.AUTO_FULL
        ):
            raise ValueError('MANUAL mode does not support AUTO_FULL')
        return self


class GotoWaypointRequest(BaseModel):
    """Request to navigate to one fixed product waypoint."""

    model_config = ConfigDict(extra='forbid')

    waypoint: WaypointName


class RobotState(BaseModel):
    """Stable API v1 robot snapshot, independent of ROS message layout."""

    model_config = ConfigDict(extra='forbid', frozen=True)

    robot_id: str = Field(min_length=1)
    robot_name: str = Field(min_length=1)
    online: bool
    robot_mode: str
    task_state: str
    task_type: Optional[str] = None
    motion_allowed: bool
    current_waypoint: Optional[str] = None


class HealthResponse(BaseModel):
    """Service health response."""

    service: str = 'washbot-api'
    api_version: str = 'v1'
    robot_id: str
    robot_name: str
    ros_ready: bool


class AcceptedResponse(BaseModel):
    """Acknowledgement for asynchronous product commands."""

    accepted: bool


class RobotStateEvent(BaseModel):
    """WebSocket event envelope."""

    model_config = ConfigDict(extra='forbid')

    type: str = 'robot_state'
    timestamp: datetime
    data: RobotState


class ApiErrorBody(BaseModel):
    """Uniform error body shown to the mini program."""

    code: str
    message: str
