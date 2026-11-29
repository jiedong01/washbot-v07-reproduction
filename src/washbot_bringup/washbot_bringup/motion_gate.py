#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""ROS-independent policy for the final Protocol 4.4 velocity safety gate."""

import math
from dataclasses import dataclass
from enum import Enum, IntEnum, IntFlag
from functools import partial
from typing import Optional, Tuple


class SafetyState(IntEnum):
    """Protocol 4 BASE_STATE safety values."""

    NORMAL = 0
    SPEED_LIMITED = 1
    OBSTACLE_STOP = 2
    CMD_TIMEOUT_STOP = 3
    FAULT_STOP = 4
    ESTOP = 5
    DISABLED = 6


class LinkState(IntEnum):
    """Protocol 4.4 BaseLinkState values used by the gate."""

    DISCONNECTED = 0
    ESTABLISHING_STOP = 1
    VERIFYING = 2
    READY = 3
    BOOT_CHANGED = 4
    LOST = 5
    HARD_TIMEOUT_LOCKED = 6
    SAFETY_LOCKED = 7
    SESSION_MISMATCH = 8
    UNSUPPORTED = 255


class SensorAvailability(IntEnum):
    """Protocol 5 sensor availability values."""

    UNKNOWN = 0
    AVAILABLE = 1
    STALE = 2
    FAULT = 3
    UNAVAILABLE = 4


class ControlMode(IntEnum):
    """Protocol 4.4 explicit lower-controller modes."""

    STOP = 0
    VELOCITY = 1
    QUICK_STOP = 2
    DISABLE = 3
    UNKNOWN = 255


class StatusFlag(IntFlag):
    """Protocol 4 BASE_STATE status bits used by the upper safety policy."""

    MOTOR_ENABLED = 1 << 0
    CMD_TIMEOUT = 1 << 1
    COMM_HARD_TIMEOUT = 1 << 2
    ESTOP_ACTIVE = 1 << 3
    ULTRASONIC_LIMITED = 1 << 4
    ULTRASONIC_STOP = 1 << 5
    ULTRASONIC_FAULT = 1 << 6
    LEFT_ENCODER_FAULT = 1 << 7
    RIGHT_ENCODER_FAULT = 1 << 8
    LEFT_DRIVER_FAULT = 1 << 9
    RIGHT_DRIVER_FAULT = 1 << 10
    OVERCURRENT = 1 << 11
    UNDERVOLTAGE = 1 << 12
    OVERTEMP = 1 << 13
    CRC_ERROR_RECENT = 1 << 14
    FRAME_ERROR_RECENT = 1 << 15
    ODOM_INVALID = 1 << 16
    BRAKE_ACTIVE = 1 << 17
    LOWER_RESTARTED = 1 << 18
    COMMAND_REJECTED = 1 << 19
    CONTROL_LOOP_OVERRUN = 1 << 20
    ULTRASONIC_STALE = 1 << 21
    ULTRASONIC_CROSSTALK = 1 << 22
    SESSION_INVALID = 1 << 23
    IMU_FAULT = 1 << 24
    SERVO_FAULT = 1 << 25
    OVERVOLTAGE = 1 << 26
    SAFETY_SENSOR_FAULT = 1 << 27
    INTERNAL_FAULT = 1 << 28
    WATCHDOG_RESET_LATCHED = 1 << 29
    UNKNOWN_30 = 1 << 30
    UNKNOWN_31 = 1 << 31


DEFAULT_BLOCKING_STATUS_MASK = int(
    StatusFlag.CMD_TIMEOUT
    | StatusFlag.COMM_HARD_TIMEOUT
    | StatusFlag.ESTOP_ACTIVE
    | StatusFlag.ULTRASONIC_STOP
    | StatusFlag.ULTRASONIC_FAULT
    | StatusFlag.LEFT_ENCODER_FAULT
    | StatusFlag.RIGHT_ENCODER_FAULT
    | StatusFlag.LEFT_DRIVER_FAULT
    | StatusFlag.RIGHT_DRIVER_FAULT
    | StatusFlag.OVERCURRENT
    | StatusFlag.UNDERVOLTAGE
    | StatusFlag.OVERTEMP
    | StatusFlag.ODOM_INVALID
    | StatusFlag.CONTROL_LOOP_OVERRUN
    | StatusFlag.ULTRASONIC_STALE
    | StatusFlag.ULTRASONIC_CROSSTALK
)
PROTOCOL5_SENSOR_STATUS_MASK = int(
    StatusFlag.ULTRASONIC_STOP
    | StatusFlag.ULTRASONIC_FAULT
    | StatusFlag.ODOM_INVALID
    | StatusFlag.ULTRASONIC_STALE
    | StatusFlag.ULTRASONIC_CROSSTALK
)
PROTOCOL5_BLOCKING_STATUS_MASK = (
    (DEFAULT_BLOCKING_STATUS_MASK & ~PROTOCOL5_SENSOR_STATUS_MASK)
    | int(
        StatusFlag.SESSION_INVALID
        | StatusFlag.OVERVOLTAGE
        | StatusFlag.SAFETY_SENSOR_FAULT
        | StatusFlag.INTERNAL_FAULT
        | StatusFlag.WATCHDOG_RESET_LATCHED
        | StatusFlag.UNKNOWN_30
        | StatusFlag.UNKNOWN_31
    )
)
PROTOCOL5_COMMUNICATION_REARM_INHIBIT = 1 << 1
SAFETY_COHERENCE_STATUS_MASK = int(
    StatusFlag.CMD_TIMEOUT
    | StatusFlag.COMM_HARD_TIMEOUT
    | StatusFlag.ESTOP_ACTIVE
    | StatusFlag.ULTRASONIC_LIMITED
    | StatusFlag.ULTRASONIC_STOP
    | StatusFlag.ULTRASONIC_FAULT
    | StatusFlag.ULTRASONIC_STALE
)
MAX_SELECTED_TIMEOUT_S = 0.25
MAX_COLLISION_TIMEOUT_S = 0.25
MAX_BASE_STATE_TIMEOUT_S = 0.50
MAX_LINK_STATE_TIMEOUT_S = 0.50
MAX_LINEAR_X = 0.30
MAX_ANGULAR_Z = 0.60


class InhibitReason(IntEnum):
    """Stable reason codes for future upper-layer consumers."""

    NONE = 0
    STARTUP = 1
    DEPLOYMENT_LOCKED = 2
    LINK_NOT_READY = 3
    LINK_STALE = 4
    BOOT_CHANGED = 5
    HARD_TIMEOUT = 6
    LINK_INHIBIT = 7
    LINK_INCONSISTENT = 8
    BASE_STATE_STALE = 9
    BASE_SAFETY = 10
    ESTOP = 11
    BASE_FAULT = 12
    SPEED_LIMIT_INCONSISTENT = 13
    EXTERNAL_INHIBIT = 14
    REARM_REQUIRED = 15
    WAITING_FOR_COMMAND = 16
    SELECTED_TIMEOUT = 17
    COLLISION_TIMEOUT = 18
    INVALID_COMMAND = 19


class GateState(Enum):
    """Externally reportable reason for the current gate decision."""

    STARTUP_BLOCKED = "startup_blocked"
    WAITING_FOR_FRESH_COMMAND = "waiting_for_fresh_command"
    ALLOWED = "allowed"
    BLOCKED_SELECTED_TIMEOUT = "blocked_selected_timeout"
    BLOCKED_COLLISION_TIMEOUT = "blocked_collision_timeout"
    BLOCKED_BASE_STATE_TIMEOUT = "blocked_base_state_timeout"
    BLOCKED_LINK_STATE_TIMEOUT = "blocked_link_state_timeout"
    BLOCKED_LINK_NOT_READY = "blocked_link_not_ready"
    BLOCKED_LINK_INHIBIT = "blocked_link_inhibit"
    BLOCKED_LINK_INCONSISTENT = "blocked_link_inconsistent"
    BLOCKED_BOOT_CHANGED = "blocked_boot_changed"
    BLOCKED_HARD_TIMEOUT = "blocked_hard_timeout"
    BLOCKED_BASE_SAFETY = "blocked_base_safety"
    BLOCKED_SPEED_LIMIT_INCONSISTENT = (
        "blocked_speed_limit_inconsistent"
    )
    BLOCKED_ESTOP = "blocked_estop"
    BLOCKED_BASE_FAULT = "blocked_base_fault"
    BLOCKED_EXTERNAL_INHIBIT = "blocked_external_inhibit"
    BLOCKED_REARM_REQUIRED = "blocked_rearm_required"
    BLOCKED_INVALID_COMMAND = "blocked_invalid_command"


_REASON_BY_GATE_STATE = {
    GateState.STARTUP_BLOCKED: InhibitReason.STARTUP,
    GateState.WAITING_FOR_FRESH_COMMAND: InhibitReason.WAITING_FOR_COMMAND,
    GateState.ALLOWED: InhibitReason.NONE,
    GateState.BLOCKED_SELECTED_TIMEOUT: InhibitReason.SELECTED_TIMEOUT,
    GateState.BLOCKED_COLLISION_TIMEOUT: InhibitReason.COLLISION_TIMEOUT,
    GateState.BLOCKED_BASE_STATE_TIMEOUT: InhibitReason.BASE_STATE_STALE,
    GateState.BLOCKED_LINK_STATE_TIMEOUT: InhibitReason.LINK_STALE,
    GateState.BLOCKED_LINK_NOT_READY: InhibitReason.LINK_NOT_READY,
    GateState.BLOCKED_LINK_INHIBIT: InhibitReason.LINK_INHIBIT,
    GateState.BLOCKED_LINK_INCONSISTENT: InhibitReason.LINK_INCONSISTENT,
    GateState.BLOCKED_BOOT_CHANGED: InhibitReason.BOOT_CHANGED,
    GateState.BLOCKED_HARD_TIMEOUT: InhibitReason.HARD_TIMEOUT,
    GateState.BLOCKED_BASE_SAFETY: InhibitReason.BASE_SAFETY,
    GateState.BLOCKED_SPEED_LIMIT_INCONSISTENT: (
        InhibitReason.SPEED_LIMIT_INCONSISTENT
    ),
    GateState.BLOCKED_ESTOP: InhibitReason.ESTOP,
    GateState.BLOCKED_BASE_FAULT: InhibitReason.BASE_FAULT,
    GateState.BLOCKED_EXTERNAL_INHIBIT: InhibitReason.EXTERNAL_INHIBIT,
    GateState.BLOCKED_REARM_REQUIRED: InhibitReason.REARM_REQUIRED,
    GateState.BLOCKED_INVALID_COMMAND: InhibitReason.INVALID_COMMAND,
}


@dataclass(frozen=True)
class VelocityCommand:
    """Transport-neutral equivalent of all six geometry_msgs/Twist fields."""

    linear_x: float = 0.0
    linear_y: float = 0.0
    linear_z: float = 0.0
    angular_x: float = 0.0
    angular_y: float = 0.0
    angular_z: float = 0.0


@dataclass(frozen=True)
class LinkStateSnapshot:
    """ROS-independent subset of washbot_msgs/BaseLinkState."""

    state: int = int(LinkState.READY)
    transport_connected: bool = True
    base_state_fresh: bool = True
    ultrasonic_state_fresh: bool = True
    session_ready: bool = True
    motion_allowed: bool = True
    upper_layer_inhibit: bool = False
    session_id: int = 1
    boot_id: int = 1
    requested_control_mode: int = int(ControlMode.VELOCITY)
    observed_control_mode: int = int(ControlMode.VELOCITY)
    mode_override_active: bool = False
    mode_request_pending: bool = False
    safety_state: int = int(SafetyState.NORMAL)
    status_flags: int = 0
    communication_ready: bool = True
    motion_inhibited: bool = False
    motion_inhibit_reasons: int = 0
    fresh_twist_required: bool = False
    communication_rearm_required: bool = False
    odom_availability: int = int(SensorAvailability.AVAILABLE)
    ultrasonic_availability: int = int(SensorAvailability.AVAILABLE)
    imu_availability: int = int(SensorAvailability.UNKNOWN)
    command_generation: int = 0
    reason: str = "ready"

    def __post_init__(self) -> None:
        """Reject malformed identifiers and status fields."""
        bounded_values = (
            ("state", self.state, 0xFF),
            ("session_id", self.session_id, 0xFFFF),
            ("boot_id", self.boot_id, 0xFFFF),
            ("requested_control_mode", self.requested_control_mode, 0xFF),
            ("observed_control_mode", self.observed_control_mode, 0xFF),
            ("safety_state", self.safety_state, 0xFF),
            ("status_flags", self.status_flags, 0xFFFFFFFF),
            ("motion_inhibit_reasons", self.motion_inhibit_reasons, 0xFFFFFFFF),
            ("odom_availability", self.odom_availability, 0xFF),
            ("ultrasonic_availability", self.ultrasonic_availability, 0xFF),
            ("imu_availability", self.imu_availability, 0xFF),
            ("command_generation", self.command_generation, 0xFFFFFFFFFFFFFFFF),
        )
        for name, value, maximum in bounded_values:
            if not 0 <= int(value) <= maximum:
                raise ValueError(f"{name} is outside its wire range")
        if not isinstance(self.reason, str):
            raise ValueError("link reason must be a string")


@dataclass(frozen=True)
class MotionGateConfig:
    """Fail-closed timing and velocity limits for the policy."""

    selected_timeout_s: float = MAX_SELECTED_TIMEOUT_S
    collision_timeout_s: float = MAX_COLLISION_TIMEOUT_S
    base_state_timeout_s: float = MAX_BASE_STATE_TIMEOUT_S
    link_state_timeout_s: float = MAX_LINK_STATE_TIMEOUT_S
    max_linear_x: float = MAX_LINEAR_X
    max_angular_z: float = MAX_ANGULAR_Z
    unsupported_component_tolerance: float = 0.001
    allowed_safety_states: Tuple[int, ...] = (
        int(SafetyState.NORMAL),
        int(SafetyState.SPEED_LIMITED),
    )
    blocking_status_mask: int = DEFAULT_BLOCKING_STATUS_MASK
    protocol_profile: str = "4.4"

    def __post_init__(self) -> None:
        """Reject values that could disable a required safety check."""
        positive_values = (
            self.selected_timeout_s,
            self.collision_timeout_s,
            self.base_state_timeout_s,
            self.link_state_timeout_s,
            self.max_linear_x,
            self.max_angular_z,
        )
        if not all(
            math.isfinite(value) and value > 0.0
            for value in positive_values
        ):
            raise ValueError(
                "motion gate timeouts and limits must be positive"
            )
        if (
            self.selected_timeout_s > MAX_SELECTED_TIMEOUT_S
            or self.collision_timeout_s > MAX_COLLISION_TIMEOUT_S
            or self.base_state_timeout_s > MAX_BASE_STATE_TIMEOUT_S
            or self.link_state_timeout_s > MAX_LINK_STATE_TIMEOUT_S
        ):
            raise ValueError("motion gate timeouts exceed Protocol 4.4 limits")
        if (
            self.max_linear_x > MAX_LINEAR_X
            or self.max_angular_z > MAX_ANGULAR_Z
        ):
            raise ValueError("velocity limits exceed Protocol 4.4 limits")
        tolerance = self.unsupported_component_tolerance
        if not math.isfinite(tolerance) or tolerance < 0.0:
            raise ValueError(
                "unsupported_component_tolerance must be finite and "
                "non-negative"
            )
        expected_states = (
            int(SafetyState.NORMAL),
            int(SafetyState.SPEED_LIMITED),
        )
        if self.allowed_safety_states != expected_states:
            raise ValueError(
                "Protocol 4.4 gate requires NORMAL and checked SPEED_LIMITED"
            )
        if self.protocol_profile not in ("4.4", "5.0", "6.0"):
            raise ValueError("protocol_profile must be '4.4' or '5.0'")
        if self.protocol_profile in ("5.0", "6.0") and self.base_state_timeout_s > 0.20:
            raise ValueError("Protocol 5 BASE_STATE timeout cannot exceed 200 ms")
        if self.blocking_status_mask < 0:
            raise ValueError("blocking_status_mask must be non-negative")
        if self.protocol_profile == "4.4":
            if (
                self.blocking_status_mask & DEFAULT_BLOCKING_STATUS_MASK
                != DEFAULT_BLOCKING_STATUS_MASK
            ):
                raise ValueError(
                    "blocking_status_mask cannot remove Protocol 4.4 bits"
                )
        else:
            if (
                self.blocking_status_mask & PROTOCOL5_BLOCKING_STATUS_MASK
                != PROTOCOL5_BLOCKING_STATUS_MASK
            ):
                raise ValueError(
                    "blocking_status_mask cannot remove Protocol 5 "
                    "communication or base-safety bits"
                )
            if self.blocking_status_mask & PROTOCOL5_SENSOR_STATUS_MASK:
                raise ValueError(
                    "Protocol 5 sensor and odom bits require decoupled state"
                )


@dataclass(frozen=True)
class GateDecision:
    """One immutable result returned to the ROS node wrapper."""

    allowed: bool
    state: GateState
    command: Optional[VelocityCommand] = None
    safety_state: Optional[int] = None
    status_flags: int = 0
    blocking_status_flags: int = 0
    reason_code: InhibitReason = InhibitReason.STARTUP
    detail: str = ""
    link_state: Optional[int] = None
    boot_id: int = 0
    session_id: int = 0
    external_inhibit: bool = False
    rearm_required: bool = False
    speed_limited: bool = False


@dataclass(frozen=True)
class RearmResult:
    """Result of one explicit upper-layer rearm request."""

    accepted: bool
    reason: str
    generation: int

    def __bool__(self) -> bool:
        """Allow direct truth checks without losing the diagnostic reason."""
        return self.accepted


@dataclass
class _TimedCommand:
    """One validated command and its monotonic receive time."""

    value: VelocityCommand
    received_at: float


class MotionGatePolicy:
    """Evaluate final velocity permission without depending on ROS runtime."""

    def __init__(self, config: MotionGateConfig = MotionGateConfig()) -> None:
        self.config = config
        self._selected: Optional[_TimedCommand] = None
        self._selected_changed_at = None
        self._collision_safe: Optional[_TimedCommand] = None
        self._base_received_at: Optional[float] = None
        self._link_received_at: Optional[float] = None
        self._link_snapshot: Optional[LinkStateSnapshot] = None
        self._safety_state: Optional[int] = None
        self._status_flags = 0
        self._base_was_blocking = True
        self._base_has_been_safe = False
        self._link_was_safe = False
        self._link_has_been_safe = False
        self._communication_has_been_safe = False
        self._known_boot_id: Optional[int] = None
        self._boot_change_latched = False
        self._rearm_required = False
        self._rearm_generation = 0
        self._external_inhibit = False
        self._external_inhibit_reason = ""
        self._invalid_command_pending = False

    @property
    def rearm_required(self) -> bool:
        """Whether recovery is waiting for an explicit rearm request."""
        return self._rearm_required

    @property
    def rearm_generation(self) -> int:
        """Return the number of accepted explicit rearm requests."""
        return self._rearm_generation

    @property
    def boot_id(self) -> int:
        """Latest non-zero lower boot identifier, if known."""
        return self._known_boot_id or 0

    @property
    def link_command_generation(self) -> int:
        """Latest Protocol 5 command generation advertised by the driver."""
        if self._link_snapshot is None:
            return 0
        return self._link_snapshot.command_generation

    def observe_selected(
        self, command: VelocityCommand, received_at: float
    ) -> bool:
        """Validate and store the latest arbiter output."""
        return self._observe_command("selected", command, received_at)

    def observe_collision_safe(
        self, command: VelocityCommand, received_at: float
    ) -> bool:
        """Validate and store the latest collision-checked output."""
        return self._observe_command("collision", command, received_at)

    def observe_base_state(
        self, safety_state: int, status_flags: int, received_at: float
    ) -> None:
        """Store BASE_STATE and invalidate commands on safety transitions."""
        self._validate_time(received_at)
        if status_flags < 0:
            raise ValueError("status_flags must be non-negative")

        safety_state = int(safety_state)
        status_flags = int(status_flags)
        blocking = self._base_values_block_motion(
            safety_state, status_flags
        ) or self._base_semantics_inconsistent(safety_state, status_flags)
        telemetry_gap = (
            self._base_received_at is not None
            and (
                received_at < self._base_received_at
                or received_at - self._base_received_at
                > self.config.base_state_timeout_s
            )
        )
        requires_rearm = (
            not self._protocol5_enabled()
            or self._protocol5_base_requires_rearm(
                safety_state, status_flags
            )
        )
        if telemetry_gap or (blocking and requires_rearm):
            if self._base_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
        elif blocking:
            self._clear_commands()
        elif self._base_was_blocking:
            self._clear_commands()

        self._base_was_blocking = blocking
        self._base_received_at = received_at
        self._safety_state = safety_state
        self._status_flags = status_flags
        if not blocking:
            self._base_has_been_safe = True
        else:
            self._invalid_command_pending = False

    def observe_link_state(
        self, link_state: LinkStateSnapshot, received_at: float
    ) -> bool:
        """Store link state and latch boot or recovered-link rearm events."""
        self._validate_time(received_at)
        snapshot = self._coerce_link_state(link_state)
        telemetry_gap = (
            self._link_received_at is not None
            and (
                received_at < self._link_received_at
                or received_at - self._link_received_at
                > self.config.link_state_timeout_s
            )
        )

        boot_changed = False
        if snapshot.boot_id != 0:
            if (
                self._known_boot_id is not None
                and snapshot.boot_id != self._known_boot_id
            ):
                boot_changed = True
                self._boot_change_latched = True
                self._latch_rearm()
            self._known_boot_id = snapshot.boot_id

        link_safe = self._link_message_nominal(snapshot)
        communication_safe = self._communication_message_nominal(snapshot)
        generation_changed = (
            self._link_snapshot is not None
            and snapshot.command_generation
            != self._link_snapshot.command_generation
        )
        if generation_changed:
            self._clear_commands()
        if telemetry_gap:
            if self._communication_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
        if self._protocol5_enabled():
            if not communication_safe:
                if self._communication_has_been_safe:
                    self._latch_rearm()
                else:
                    self._clear_commands()
            elif snapshot.communication_rearm_required:
                self._latch_rearm()
            if not link_safe:
                self._clear_commands()
            elif not self._link_was_safe:
                self._clear_commands()
        elif not link_safe:
            if self._link_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
        elif not self._link_was_safe:
            self._clear_commands()

        self._link_snapshot = snapshot
        self._link_received_at = received_at
        self._link_was_safe = link_safe
        if link_safe:
            self._link_has_been_safe = True
        if communication_safe:
            self._communication_has_been_safe = True
        return boot_changed

    def observe_external_inhibit(
        self, inhibited: bool, reason: str = "external_inhibit"
    ) -> bool:
        """Apply or release an external inhibit without automatic rearm."""
        if not isinstance(reason, str):
            raise ValueError("external inhibit reason must be a string")
        inhibited = bool(inhibited)
        changed = inhibited != self._external_inhibit
        if inhibited:
            changed = changed or reason != self._external_inhibit_reason
            self._external_inhibit = True
            self._external_inhibit_reason = reason or "external_inhibit"
            self._latch_rearm()
        else:
            self._external_inhibit = False
            self._external_inhibit_reason = ""
            if changed:
                self._latch_rearm()
        return changed

    def set_external_inhibit(
        self, inhibited: bool, reason: str = "external_inhibit"
    ) -> bool:
        """Compatibility alias for observe_external_inhibit."""
        return self.observe_external_inhibit(inhibited, reason)

    def request_rearm(self, now: Optional[float] = None) -> RearmResult:
        """Rearm only while all current safety inputs are healthy."""
        if now is None:
            samples = [
                value for value in (
                    self._base_received_at,
                    self._link_received_at,
                ) if value is not None
            ]
            now = max(samples) if samples else 0.0
        self._validate_time(now)
        blocked = self._safety_decision(
            now,
            include_rearm=False,
            include_boot_latch=False,
        )
        if blocked is not None:
            return RearmResult(
                False,
                f"{blocked.state.value}:{blocked.detail}".rstrip(":"),
                self._rearm_generation,
            )

        self._clear_commands()
        self._invalid_command_pending = False
        self._boot_change_latched = False
        self._rearm_required = False
        self._rearm_generation += 1
        return RearmResult(
            True,
            "rearm_accepted_waiting_for_fresh_commands",
            self._rearm_generation,
        )

    def rearm(self, now: Optional[float] = None) -> RearmResult:
        """Compatibility alias for request_rearm."""
        return self.request_rearm(now)

    def evaluate(self, now: float) -> GateDecision:
        """Return the fail-closed decision and optional final command."""
        self._validate_time(now)
        blocked = self._safety_decision(now)
        if blocked is not None:
            return blocked

        if self._invalid_command_pending:
            self._invalid_command_pending = False
            return self._blocked(GateState.BLOCKED_INVALID_COMMAND)

        if self._selected is None or self._collision_safe is None:
            return self._blocked(GateState.WAITING_FOR_FRESH_COMMAND)

        if self._is_stale(self._selected, now, self.config.selected_timeout_s):
            self._clear_commands()
            return self._blocked(GateState.BLOCKED_SELECTED_TIMEOUT)
        if self._is_stale(
            self._collision_safe,
            now,
            self.config.collision_timeout_s,
        ):
            self._clear_commands()
            return self._blocked(GateState.BLOCKED_COLLISION_TIMEOUT)
        selected_barrier = (self._selected_changed_at if self.config.protocol_profile == "6.0"
                            else self._selected.received_at)
        if selected_barrier is None or self._collision_safe.received_at < selected_barrier:
            return self._blocked(GateState.WAITING_FOR_FRESH_COMMAND)

        snapshot = self._link_snapshot
        return GateDecision(
            allowed=True,
            state=GateState.ALLOWED,
            command=self._collision_safe.value,
            safety_state=self._safety_state,
            status_flags=self._status_flags,
            reason_code=InhibitReason.NONE,
            link_state=int(snapshot.state) if snapshot is not None else None,
            boot_id=self.boot_id,
            session_id=snapshot.session_id if snapshot is not None else 0,
            external_inhibit=self._external_inhibit,
            rearm_required=self._rearm_required,
            speed_limited=(
                self._safety_state == int(SafetyState.SPEED_LIMITED)
            ),
        )

    def _safety_decision(
        self,
        now: float,
        include_rearm: bool = True,
        include_boot_latch: bool = True,
    ) -> Optional[GateDecision]:
        snapshot = self._link_snapshot
        if snapshot is None or self._link_received_at is None:
            return self._blocked(
                GateState.STARTUP_BLOCKED,
                detail="link_state_unavailable",
            )

        link_age = now - self._link_received_at
        if link_age < 0.0 or link_age > self.config.link_state_timeout_s:
            if self._link_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_LINK_STATE_TIMEOUT,
                detail="link_state_stale",
            )

        if include_boot_latch and self._boot_change_latched:
            self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_BOOT_CHANGED,
                detail="boot_id_changed_rearm_required",
            )

        if self._base_received_at is None:
            self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_BASE_STATE_TIMEOUT,
                detail="base_state_unavailable",
            )
        base_age = now - self._base_received_at
        if base_age < 0.0 or base_age > self.config.base_state_timeout_s:
            if self._base_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_BASE_STATE_TIMEOUT,
                detail="base_state_stale",
            )

        estop = int(StatusFlag.ESTOP_ACTIVE)
        if self._safety_state == int(SafetyState.ESTOP) or (
            self._status_flags & estop
        ):
            self._latch_rearm()
            return self._blocked(GateState.BLOCKED_ESTOP)

        hard_timeout = int(StatusFlag.COMM_HARD_TIMEOUT)
        if (
            snapshot.state == int(LinkState.HARD_TIMEOUT_LOCKED)
            or self._status_flags & hard_timeout
        ):
            self._latch_rearm()
            return self._blocked(
                GateState.BLOCKED_HARD_TIMEOUT,
                detail=snapshot.reason or "COMM_HARD_TIMEOUT",
            )

        blocking_flags = (
            self._status_flags & self.config.blocking_status_mask
        )
        if blocking_flags:
            self._latch_rearm()
            return self._blocked(
                GateState.BLOCKED_BASE_FAULT,
                blocking_status_flags=blocking_flags,
            )

        if self._safety_state not in self.config.allowed_safety_states:
            if (
                not self._protocol5_enabled()
                or self._protocol5_base_requires_rearm(
                    self._safety_state, self._status_flags
                )
            ):
                self._latch_rearm()
            else:
                self._clear_commands()
            return self._blocked(GateState.BLOCKED_BASE_SAFETY)

        consistency_error = self._coherence_error(snapshot)
        if consistency_error is not None:
            if self._protocol5_enabled():
                self._clear_commands()
            else:
                self._latch_rearm()
            state, detail = consistency_error
            return self._blocked(state, detail=detail)

        if snapshot.state == int(LinkState.BOOT_CHANGED):
            self._latch_rearm()
            return self._blocked(
                GateState.BLOCKED_BOOT_CHANGED,
                detail=snapshot.reason,
            )
        if snapshot.state == int(LinkState.SAFETY_LOCKED):
            self._latch_rearm()
            return self._blocked(
                GateState.BLOCKED_BASE_SAFETY,
                detail=snapshot.reason,
            )
        if self._protocol5_enabled():
            if not self._communication_message_nominal(snapshot):
                if self._link_has_been_safe:
                    self._latch_rearm()
                else:
                    self._clear_commands()
                return self._blocked(
                    GateState.BLOCKED_LINK_NOT_READY,
                    detail=snapshot.reason or "communication_not_ready",
                )
            if (
                include_rearm
                and snapshot.communication_rearm_required
                and self._rearm_required
            ):
                self._clear_commands()
                return self._blocked(
                    GateState.BLOCKED_REARM_REQUIRED,
                    detail="communication_rearm_required",
                )
            effective_inhibit_reasons = snapshot.motion_inhibit_reasons
            if not include_rearm:
                effective_inhibit_reasons &= (
                    ~PROTOCOL5_COMMUNICATION_REARM_INHIBIT
                )
            if (
                (
                    snapshot.motion_inhibited
                    and effective_inhibit_reasons != 0
                )
                or snapshot.ultrasonic_availability
                != int(SensorAvailability.AVAILABLE)
                or snapshot.odom_availability
                != int(SensorAvailability.AVAILABLE)
            ):
                self._clear_commands()
                return self._blocked(
                    GateState.BLOCKED_LINK_INHIBIT,
                    detail=snapshot.reason or "protocol5_motion_inhibited",
                )
        elif (
            snapshot.state != int(LinkState.READY)
            or not snapshot.transport_connected
            or not snapshot.session_ready
        ):
            if self._link_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_LINK_NOT_READY,
                detail=snapshot.reason or "link_not_ready",
            )
        if not self._protocol5_enabled() and (
            not snapshot.base_state_fresh
            or not snapshot.ultrasonic_state_fresh
            or not snapshot.motion_allowed
            or snapshot.upper_layer_inhibit
            or snapshot.requested_control_mode
            != int(ControlMode.VELOCITY)
            or snapshot.observed_control_mode
            != int(ControlMode.VELOCITY)
            or snapshot.mode_override_active
            or snapshot.mode_request_pending
        ):
            if self._link_has_been_safe:
                self._latch_rearm()
            else:
                self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_LINK_INHIBIT,
                detail=snapshot.reason or "link_motion_inhibited",
            )

        if self._external_inhibit:
            self._latch_rearm()
            return self._blocked(
                GateState.BLOCKED_EXTERNAL_INHIBIT,
                detail=self._external_inhibit_reason,
            )

        if include_rearm and self._rearm_required:
            self._clear_commands()
            return self._blocked(
                GateState.BLOCKED_REARM_REQUIRED,
                detail="explicit_rearm_required",
            )
        return None

    def _coherence_error(
        self, snapshot: LinkStateSnapshot
    ) -> Optional[Tuple[GateState, str]]:
        if snapshot.session_id == 0 or snapshot.boot_id == 0:
            return (
                GateState.BLOCKED_LINK_INCONSISTENT,
                "ready_link_requires_nonzero_session_and_boot",
            )
        if snapshot.safety_state != self._safety_state:
            return (
                GateState.BLOCKED_LINK_INCONSISTENT,
                "base_and_link_safety_state_mismatch",
            )
        changed_flags = (
            snapshot.status_flags ^ self._status_flags
        ) & SAFETY_COHERENCE_STATUS_MASK
        if changed_flags:
            return (
                GateState.BLOCKED_LINK_INCONSISTENT,
                "base_and_link_status_flags_mismatch",
            )

        limited = int(StatusFlag.ULTRASONIC_LIMITED)
        conflicting = int(
            StatusFlag.ULTRASONIC_STOP
            | StatusFlag.ULTRASONIC_FAULT
            | StatusFlag.ULTRASONIC_STALE
        )
        if self._safety_state == int(SafetyState.SPEED_LIMITED):
            protocol5_inhibit = (
                snapshot.motion_inhibited
                if self._protocol5_enabled()
                else (
                    not snapshot.motion_allowed
                    or snapshot.upper_layer_inhibit
                )
            )
            if (
                not self._status_flags & limited
                or self._status_flags & conflicting
                or not snapshot.base_state_fresh
                or not snapshot.ultrasonic_state_fresh
                or protocol5_inhibit
            ):
                return (
                    GateState.BLOCKED_SPEED_LIMIT_INCONSISTENT,
                    "speed_limited_requires_coherent_base_ultrasonic_state",
                )
        elif self._status_flags & limited:
            return (
                GateState.BLOCKED_SPEED_LIMIT_INCONSISTENT,
                "ultrasonic_limited_flag_requires_speed_limited_state",
            )
        return None

    def _observe_command(
        self,
        source: str,
        command: VelocityCommand,
        received_at: float,
    ) -> bool:
        self._validate_time(received_at)
        if not self._command_is_valid(command):
            self._clear_commands()
            self._invalid_command_pending = True
            return False
        if self._commands_must_be_discarded(received_at):
            return True

        timed = _TimedCommand(command, received_at)
        if source == "selected":
            # Repeated identical P6 intent refreshes its lease, not the semantic
            # change barrier. A changed command still requires a NEW collision
            # result; all sensor leases, faults and explicit rearm remain intact.
            if self._selected is None or self._selected.value != command:
                self._selected_changed_at = received_at
            self._selected = timed
        else:
            self._collision_safe = timed
        return True

    def _commands_must_be_discarded(self, received_at: float) -> bool:
        if (
            self._rearm_required
            or self._boot_change_latched
            or self._external_inhibit
            or self._link_snapshot is None
            or self._link_received_at is None
            or self._base_received_at is None
        ):
            return True
        if (
            received_at < self._link_received_at
            or received_at - self._link_received_at
            > self.config.link_state_timeout_s
            or received_at < self._base_received_at
            or received_at - self._base_received_at
            > self.config.base_state_timeout_s
        ):
            return True
        if self._protocol5_enabled():
            if not self._communication_message_nominal(self._link_snapshot):
                return True
            if (
                self._link_snapshot.motion_inhibited
                or self._link_snapshot.ultrasonic_availability
                != int(SensorAvailability.AVAILABLE)
                or self._link_snapshot.odom_availability
                != int(SensorAvailability.AVAILABLE)
            ):
                return True
        elif not self._link_message_nominal(self._link_snapshot):
            return True
        if self._base_values_block_motion(
            self._safety_state, self._status_flags
        ):
            return True
        return self._coherence_error(self._link_snapshot) is not None

    def _command_is_valid(self, command: VelocityCommand) -> bool:
        values = (
            command.linear_x,
            command.linear_y,
            command.linear_z,
            command.angular_x,
            command.angular_y,
            command.angular_z,
        )
        if not all(math.isfinite(value) for value in values):
            return False
        unsupported = (
            command.linear_y,
            command.linear_z,
            command.angular_x,
            command.angular_y,
        )
        if any(
            abs(value) > self.config.unsupported_component_tolerance
            for value in unsupported
        ):
            return False
        return (
            abs(command.linear_x) <= self.config.max_linear_x
            and abs(command.angular_z) <= self.config.max_angular_z
        )

    def _link_message_nominal(self, snapshot: LinkStateSnapshot) -> bool:
        if self._protocol5_enabled():
            return (
                self._communication_message_nominal(snapshot)
                and not snapshot.motion_inhibited
                and snapshot.ultrasonic_availability
                == int(SensorAvailability.AVAILABLE)
                and snapshot.odom_availability
                == int(SensorAvailability.AVAILABLE)
                and snapshot.safety_state
                in self.config.allowed_safety_states
                and not snapshot.status_flags
                & self.config.blocking_status_mask
            )
        if (
            snapshot.state != int(LinkState.READY)
            or not snapshot.transport_connected
            or not snapshot.base_state_fresh
            or not snapshot.ultrasonic_state_fresh
            or not snapshot.session_ready
            or not snapshot.motion_allowed
            or snapshot.upper_layer_inhibit
            or snapshot.session_id == 0
            or snapshot.boot_id == 0
            or snapshot.requested_control_mode
            != int(ControlMode.VELOCITY)
            or snapshot.observed_control_mode
            != int(ControlMode.VELOCITY)
            or snapshot.mode_override_active
            or snapshot.mode_request_pending
            or snapshot.safety_state not in self.config.allowed_safety_states
            or snapshot.status_flags & self.config.blocking_status_mask
        ):
            return False
        return not self._base_semantics_inconsistent(
            snapshot.safety_state,
            snapshot.status_flags,
        )

    def _communication_message_nominal(
        self, snapshot: LinkStateSnapshot
    ) -> bool:
        if not self._protocol5_enabled():
            return self._link_message_nominal(snapshot)
        return (
            snapshot.state == int(LinkState.READY)
            and snapshot.transport_connected
            and snapshot.base_state_fresh
            and snapshot.session_ready
            and snapshot.communication_ready
            and snapshot.session_id != 0
            and snapshot.boot_id != 0
        )

    def _protocol5_base_requires_rearm(
        self, safety_state: int, status_flags: int
    ) -> bool:
        if status_flags & self.config.blocking_status_mask:
            return True
        if safety_state in (
            int(SafetyState.CMD_TIMEOUT_STOP),
            int(SafetyState.ESTOP),
            int(SafetyState.DISABLED),
        ):
            return True
        if safety_state == int(SafetyState.FAULT_STOP):
            ultrasonic_fault = bool(
                status_flags & int(
                    StatusFlag.ULTRASONIC_FAULT
                    | StatusFlag.ULTRASONIC_STALE
                    | StatusFlag.ULTRASONIC_CROSSTALK
                )
            )
            return not ultrasonic_fault
        return False

    def _protocol5_enabled(self) -> bool:
        return self.config.protocol_profile in ("5.0", "6.0")

    def _base_values_block_motion(
        self, safety_state: Optional[int], status_flags: int
    ) -> bool:
        return (
            safety_state not in self.config.allowed_safety_states
            or bool(status_flags & self.config.blocking_status_mask)
        )

    @staticmethod
    def _base_semantics_inconsistent(
        safety_state: int, status_flags: int
    ) -> bool:
        limited = bool(status_flags & int(StatusFlag.ULTRASONIC_LIMITED))
        return (
            safety_state == int(SafetyState.SPEED_LIMITED) and not limited
        ) or (
            safety_state == int(SafetyState.NORMAL) and limited
        )

    @staticmethod
    def _coerce_link_state(value: LinkStateSnapshot) -> LinkStateSnapshot:
        if isinstance(value, LinkStateSnapshot):
            return value
        if isinstance(value, dict):
            read = value.get
        else:
            read = partial(getattr, value)
        return LinkStateSnapshot(
            state=int(read("state", int(LinkState.UNSUPPORTED))),
            transport_connected=bool(read("transport_connected", False)),
            base_state_fresh=bool(read("base_state_fresh", False)),
            ultrasonic_state_fresh=bool(
                read("ultrasonic_state_fresh", False)
            ),
            session_ready=bool(read("session_ready", False)),
            motion_allowed=bool(read("motion_allowed", False)),
            upper_layer_inhibit=bool(read("upper_layer_inhibit", True)),
            session_id=int(read("session_id", 0)),
            boot_id=int(read("boot_id", 0)),
            requested_control_mode=int(
                read("requested_control_mode", int(ControlMode.UNKNOWN))
            ),
            observed_control_mode=int(
                read("observed_control_mode", int(ControlMode.UNKNOWN))
            ),
            mode_override_active=bool(
                read("mode_override_active", False)
            ),
            mode_request_pending=bool(
                read("mode_request_pending", False)
            ),
            safety_state=int(read("safety_state", int(SafetyState.DISABLED))),
            status_flags=int(read("status_flags", 0)),
            communication_ready=bool(read("communication_ready", False)),
            motion_inhibited=bool(read("motion_inhibited", True)),
            motion_inhibit_reasons=int(read("motion_inhibit_reasons", 0)),
            fresh_twist_required=bool(read("fresh_twist_required", True)),
            communication_rearm_required=bool(
                read("communication_rearm_required", False)
            ),
            odom_availability=int(
                read("odom_availability", int(SensorAvailability.UNKNOWN))
            ),
            ultrasonic_availability=int(
                read(
                    "ultrasonic_availability",
                    int(SensorAvailability.UNKNOWN),
                )
            ),
            imu_availability=int(
                read("imu_availability", int(SensorAvailability.UNKNOWN))
            ),
            command_generation=int(read("command_generation", 0)),
            reason=str(read("reason", "")),
        )

    @staticmethod
    def _validate_time(value: float) -> None:
        if not math.isfinite(value) or value < 0.0:
            raise ValueError(
                "receive and evaluation times must be non-negative"
            )

    @staticmethod
    def _is_stale(
        command: _TimedCommand, now: float, timeout_s: float
    ) -> bool:
        age = now - command.received_at
        return age < 0.0 or age > timeout_s

    def _latch_rearm(self) -> None:
        self._rearm_required = True
        self._clear_commands()

    def _clear_commands(self) -> None:
        self._selected = None
        self._selected_changed_at = None
        self._collision_safe = None

    def _blocked(
        self,
        state: GateState,
        blocking_status_flags: int = 0,
        detail: str = "",
    ) -> GateDecision:
        snapshot = self._link_snapshot
        return GateDecision(
            allowed=False,
            state=state,
            safety_state=self._safety_state,
            status_flags=self._status_flags,
            blocking_status_flags=blocking_status_flags,
            reason_code=_REASON_BY_GATE_STATE[state],
            detail=detail,
            link_state=int(snapshot.state) if snapshot is not None else None,
            boot_id=self.boot_id,
            session_id=snapshot.session_id if snapshot is not None else 0,
            external_inhibit=self._external_inhibit,
            rearm_required=self._rearm_required,
            speed_limited=(
                self._safety_state == int(SafetyState.SPEED_LIMITED)
            ),
        )
