"""Thread-safe latest RobotState cache shared by HTTP and WebSocket paths."""

from dataclasses import dataclass
from datetime import datetime, timezone
import threading
from typing import Optional

from .schemas import RobotState


@dataclass(frozen=True)
class CachedRobotState:
    """A state snapshot and the time it entered the cache."""

    state: RobotState
    received_at: datetime
    sequence: int


class LatestStateCache:
    """Small lock-protected cache; ROS callbacks never perform network I/O."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._latest: Optional[CachedRobotState] = None
        self._sequence = 0

    def update(self, state: RobotState) -> CachedRobotState:
        """Publish one immutable state snapshot to readers."""
        if not isinstance(state, RobotState):
            raise TypeError('state must be a RobotState')
        with self._lock:
            self._sequence += 1
            self._latest = CachedRobotState(
                state=state,
                received_at=datetime.now(timezone.utc),
                sequence=self._sequence,
            )
            return self._latest

    def get(self) -> Optional[CachedRobotState]:
        """Return the latest snapshot without exposing mutable cache state."""
        with self._lock:
            return self._latest

    def clear(self) -> None:
        """Clear cached state during shutdown or an explicit reset."""
        with self._lock:
            self._latest = None

    @property
    def ready(self) -> bool:
        """Whether at least one valid RobotState has been received."""
        with self._lock:
            return self._latest is not None
