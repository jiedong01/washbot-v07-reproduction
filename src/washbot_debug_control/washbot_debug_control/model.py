"""Serializable control-plane data, never motion-control algorithms."""
from dataclasses import asdict, dataclass, field
from enum import Enum
from typing import Any


class CheckStatus(str, Enum):
    PASS = "PASS"
    WARN = "WARN"
    FAIL = "FAIL"
    SKIP = "SKIP"


class FailureCode(str, Enum):
    CONFIG_ERROR = "CONFIG_ERROR"
    DEPENDENCY_MISSING = "DEPENDENCY_MISSING"
    PROCESS_START_FAILED = "PROCESS_START_FAILED"
    READINESS_FAILED = "READINESS_FAILED"
    SAFETY_NOT_READY = "SAFETY_NOT_READY"
    USER_ABORT = "USER_ABORT"
    RUNTIME_PROCESS_DIED = "RUNTIME_PROCESS_DIED"
    RUNTIME_ERROR = "RUNTIME_ERROR"
    TIMEOUT = "TIMEOUT"
    ARTIFACT_INVALID = "ARTIFACT_INVALID"
    CLEANUP_FAILED = "CLEANUP_FAILED"
    HANDOFF_FAILED = "HANDOFF_FAILED"
    LEGACY_FAILURE = "LEGACY_FAILURE"


class ControlError(RuntimeError):
    def __init__(self, code: FailureCode, reason: str):
        self.code, self.reason = code, reason
        super().__init__(f"{code.value}: {reason}")


@dataclass(frozen=True)
class CheckResult:
    name: str
    status: CheckStatus
    reason: str = ""
    observed: dict[str, Any] = field(default_factory=dict)

    def __post_init__(self):
        if not isinstance(self.status, CheckStatus):
            raise ValueError("CheckResult requires a CheckStatus, not log text")

    def to_dict(self):
        return asdict(self)


@dataclass(frozen=True)
class PlanStep:
    action: str
    component: str = ""
    details: dict[str, Any] = field(default_factory=dict)
    condition: str = "always"
    evidence: str = ""


@dataclass(frozen=True)
class CommandPlan:
    mode: str
    resolved_mode: str
    runner: str
    implementation: str
    motion_capable: bool
    steps: tuple[PlanStep, ...]
    readiness: tuple[str, ...] = ()
    environment: dict[str, str] = field(default_factory=dict)
    cleanup_policy: str = "session_owned_only"
    parity: str = "NOT_YET_MIGRATED"
    runtime_supported: bool = False
    warnings: tuple[str, ...] = ()
    runtime_program: dict | None = None
    static_contract: dict | None = None

    def to_dict(self):
        return asdict(self)
