"""Stable product-facing error model."""


ERROR_STATUS = {
    'ROBOT_NOT_READY': 503,
    'ROS_NOT_READY': 503,
    'MOTION_NOT_ALLOWED': 423,
    'TASK_ALREADY_RUNNING': 409,
    'INVALID_TASK_MODE': 400,
    'INVALID_PROGRAM': 400,
    'INVALID_WAYPOINT': 400,
    'COMMAND_TIMEOUT': 504,
    'COMMAND_REJECTED': 409,
    'INTERNAL_ERROR': 500,
    'INVALID_REQUEST': 400,
}


class ApiError(Exception):
    """Exception translated into a stable JSON response."""

    def __init__(
        self, code: str, message: str, status_code: int | None = None
    ):
        self.code = code
        self.message = message
        self.status_code = status_code or ERROR_STATUS.get(code, 500)
        super().__init__(message)

    def body(self) -> dict[str, str]:
        return {'code': self.code, 'message': self.message}
