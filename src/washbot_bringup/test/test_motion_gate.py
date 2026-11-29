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

"""Unit tests for the Protocol 4.4 motion gate policy."""

import math

import pytest

from washbot_bringup.motion_gate import (
    ControlMode,
    DEFAULT_BLOCKING_STATUS_MASK,
    GateState,
    InhibitReason,
    LinkState,
    LinkStateSnapshot,
    MotionGateConfig,
    MotionGatePolicy,
    PROTOCOL5_BLOCKING_STATUS_MASK,
    SafetyState,
    SensorAvailability,
    StatusFlag,
    VelocityCommand,
)


def command(linear_x=0.05, angular_z=0.0, **values):
    """Build a differential-drive command with optional extra components."""
    return VelocityCommand(
        linear_x=linear_x,
        angular_z=angular_z,
        **values,
    )


def link_snapshot(**values):
    """Build a healthy READY link snapshot with optional overrides."""
    fields = {
        "state": int(LinkState.READY),
        "transport_connected": True,
        "base_state_fresh": True,
        "ultrasonic_state_fresh": True,
        "session_ready": True,
        "motion_allowed": True,
        "upper_layer_inhibit": False,
        "session_id": 11,
        "boot_id": 21,
        "requested_control_mode": int(ControlMode.VELOCITY),
        "observed_control_mode": int(ControlMode.VELOCITY),
        "mode_override_active": False,
        "mode_request_pending": False,
        "safety_state": int(SafetyState.NORMAL),
        "status_flags": 0,
        "reason": "ready",
    }
    fields.update(values)
    return LinkStateSnapshot(**fields)


def observe_health(
    policy,
    now,
    safety_state=SafetyState.NORMAL,
    status_flags=0,
    **link_values,
):
    """Publish mutually consistent BASE and BaseLinkState samples."""
    policy.observe_base_state(safety_state, status_flags, now)
    link_values.setdefault("safety_state", int(safety_state))
    link_values.setdefault("status_flags", int(status_flags))
    policy.observe_link_state(link_snapshot(**link_values), now)


def healthy_policy(now=1.0):
    """Return a policy with fresh, mutually consistent safety inputs."""
    policy = MotionGatePolicy()
    observe_health(policy, now)
    return policy


def healthy_protocol5_policy(now=1.0, command_generation=1):
    """Return a healthy Protocol 5 policy with decoupled runtime state."""
    policy = MotionGatePolicy(
        MotionGateConfig(
            protocol_profile="5.0",
            blocking_status_mask=PROTOCOL5_BLOCKING_STATUS_MASK,
            base_state_timeout_s=0.20,
        )
    )
    observe_health(
        policy,
        now,
        communication_ready=True,
        motion_inhibited=False,
        motion_inhibit_reasons=0,
        fresh_twist_required=False,
        communication_rearm_required=False,
        odom_availability=int(SensorAvailability.AVAILABLE),
        ultrasonic_availability=int(SensorAvailability.AVAILABLE),
        imu_availability=int(SensorAvailability.UNKNOWN),
        command_generation=command_generation,
    )
    return policy


def send_both(policy, value, now):
    """Send matching arbiter and collision-safe commands."""
    assert policy.observe_selected(value, now)
    assert policy.observe_collision_safe(value, now)


def test_startup_requires_base_ready_link_and_both_commands():
    """READY link is mandatory in addition to BASE and both command paths."""
    policy = MotionGatePolicy()

    assert policy.evaluate(1.0).state is GateState.STARTUP_BLOCKED
    policy.observe_base_state(SafetyState.NORMAL, 0, 1.1)
    assert policy.evaluate(1.1).state is GateState.STARTUP_BLOCKED

    policy.observe_link_state(link_snapshot(), 1.2)
    assert (
        policy.evaluate(1.2).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert policy.observe_selected(command(), 1.3)
    assert (
        policy.evaluate(1.3).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert policy.observe_collision_safe(command(), 1.4)

    decision = policy.evaluate(1.4)
    assert decision.allowed
    assert decision.state is GateState.ALLOWED
    assert decision.reason_code is InhibitReason.NONE


def test_new_selected_command_waits_for_new_collision_output():
    """A previous collision output cannot authorize a newer source command."""
    policy = healthy_policy()
    send_both(policy, command(), 1.1)
    assert policy.evaluate(1.1).allowed

    assert policy.observe_selected(command(linear_x=0.0), 1.2)
    assert (
        policy.evaluate(1.2).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert policy.observe_collision_safe(command(linear_x=0.0), 1.21)
    assert policy.evaluate(1.21).allowed


def test_selected_and_collision_timeouts_are_distinct():
    """Each upstream path has an independent freshness reason."""
    selected = healthy_policy()
    send_both(selected, command(), 1.1)
    selected.observe_collision_safe(command(), 1.35)
    decision = selected.evaluate(1.36)
    assert decision.state is GateState.BLOCKED_SELECTED_TIMEOUT

    collision = healthy_policy()
    send_both(collision, command(), 1.1)
    collision.observe_selected(command(), 1.35)
    decision = collision.evaluate(1.36)
    assert decision.state is GateState.BLOCKED_COLLISION_TIMEOUT


def test_link_stale_closes_gate_and_recovery_needs_explicit_rearm():
    """Fresh BASE cannot conceal a stale BaseLinkState stream."""
    policy = healthy_policy()
    send_both(policy, command(), 1.1)
    assert policy.evaluate(1.1).allowed

    policy.observe_base_state(SafetyState.NORMAL, 0, 1.5)
    decision = policy.evaluate(1.51)
    assert decision.state is GateState.BLOCKED_LINK_STATE_TIMEOUT
    assert decision.reason_code is InhibitReason.LINK_STALE
    assert decision.rearm_required

    observe_health(policy, 1.6)
    send_both(policy, command(), 1.61)
    assert (
        policy.evaluate(1.61).state
        is GateState.BLOCKED_REARM_REQUIRED
    )

    assert policy.request_rearm(1.62)
    assert (
        policy.evaluate(1.62).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert policy.observe_selected(command(), 1.63)
    assert not policy.evaluate(1.63).allowed
    assert policy.observe_collision_safe(command(), 1.64)
    assert policy.evaluate(1.64).allowed


def test_base_stale_closes_gate_and_discards_commands_before_rearm():
    """A recovered BASE stream cannot reuse pre-timeout commands."""
    policy = healthy_policy()
    send_both(policy, command(), 1.1)
    assert policy.evaluate(1.1).allowed

    policy.observe_link_state(link_snapshot(), 1.5)
    decision = policy.evaluate(1.51)
    assert decision.state is GateState.BLOCKED_BASE_STATE_TIMEOUT
    send_both(policy, command(), 1.52)

    observe_health(policy, 1.6)
    assert (
        policy.evaluate(1.6).state
        is GateState.BLOCKED_REARM_REQUIRED
    )
    assert policy.request_rearm(1.61)
    assert (
        policy.evaluate(1.61).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )


def test_boot_change_in_normal_state_immediately_clears_both_caches():
    """A changed boot_id blocks even if every visible safety bit is normal."""
    policy = healthy_policy()
    send_both(policy, command(), 1.1)
    assert policy.evaluate(1.1).allowed

    changed = policy.observe_link_state(
        link_snapshot(boot_id=22, reason="ready_after_reboot"),
        1.2,
    )
    assert changed
    decision = policy.evaluate(1.2)
    assert decision.state is GateState.BLOCKED_BOOT_CHANGED
    assert decision.reason_code is InhibitReason.BOOT_CHANGED
    assert decision.boot_id == 22
    assert decision.rearm_required

    send_both(policy, command(), 1.21)
    observe_health(policy, 1.22, boot_id=22)
    assert policy.evaluate(1.22).state is GateState.BLOCKED_BOOT_CHANGED

    result = policy.request_rearm(1.23)
    assert result.accepted
    assert result.generation == 1
    assert (
        policy.evaluate(1.23).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert policy.observe_selected(command(), 1.24)
    assert not policy.evaluate(1.24).allowed
    assert policy.observe_collision_safe(command(), 1.25)
    assert policy.evaluate(1.25).allowed


def test_same_boot_id_does_not_create_a_false_edge():
    """Repeated READY samples from one boot remain ordinary health updates."""
    policy = healthy_policy()
    assert not policy.observe_link_state(link_snapshot(), 1.1)
    assert not policy.rearm_required


def test_consistent_speed_limited_state_allows_bounded_command():
    """Limited motion needs coherent BASE/link state and limited status."""
    limited = int(StatusFlag.ULTRASONIC_LIMITED)
    policy = MotionGatePolicy()
    observe_health(
        policy,
        1.0,
        SafetyState.SPEED_LIMITED,
        limited,
        reason="ultrasonic_speed_limited",
    )
    send_both(policy, command(linear_x=0.04), 1.1)

    decision = policy.evaluate(1.1)
    assert decision.allowed
    assert decision.speed_limited
    assert decision.safety_state == int(SafetyState.SPEED_LIMITED)


@pytest.mark.parametrize(
    "base_state,base_flags,link_values",
    [
        (
            SafetyState.SPEED_LIMITED,
            0,
            {"safety_state": 1, "status_flags": 0},
        ),
        (
            SafetyState.SPEED_LIMITED,
            int(StatusFlag.ULTRASONIC_LIMITED),
            {"motion_allowed": False, "upper_layer_inhibit": True},
        ),
        (
            SafetyState.SPEED_LIMITED,
            int(StatusFlag.ULTRASONIC_LIMITED),
            {"safety_state": 0, "status_flags": 0},
        ),
        (
            SafetyState.NORMAL,
            0,
            {
                "safety_state": 1,
                "status_flags": int(StatusFlag.ULTRASONIC_LIMITED),
            },
        ),
    ],
)
def test_inconsistent_speed_limited_or_base_link_state_fails_closed(
    base_state, base_flags, link_values
):
    """Refuse limited motion based only on an allowed-state list."""
    policy = MotionGatePolicy()
    policy.observe_base_state(base_state, base_flags, 1.0)
    policy.observe_link_state(link_snapshot(**link_values), 1.0)

    decision = policy.evaluate(1.0)
    assert not decision.allowed
    assert decision.state in (
        GateState.BLOCKED_SPEED_LIMIT_INCONSISTENT,
        GateState.BLOCKED_LINK_INCONSISTENT,
    )


def test_external_inhibit_release_does_not_automatically_rearm():
    """An upper-layer release still requires explicit acknowledgement."""
    policy = healthy_policy()
    send_both(policy, command(), 1.1)
    assert policy.evaluate(1.1).allowed

    assert policy.observe_external_inhibit(True, "task_pause")
    decision = policy.evaluate(1.2)
    assert decision.state is GateState.BLOCKED_EXTERNAL_INHIBIT
    assert decision.detail == "task_pause"

    assert policy.observe_external_inhibit(False)
    send_both(policy, command(), 1.21)
    assert policy.evaluate(1.21).state is GateState.BLOCKED_REARM_REQUIRED

    assert policy.request_rearm(1.22)
    send_both(policy, command(), 1.23)
    assert policy.evaluate(1.23).allowed


def test_rearm_is_rejected_while_external_or_link_inhibit_remains():
    """The service cannot override an active safety condition."""
    policy = healthy_policy()
    policy.observe_external_inhibit(True, "operator_hold")
    result = policy.request_rearm(1.1)
    assert not result
    assert GateState.BLOCKED_EXTERNAL_INHIBIT.value in result.reason

    policy.observe_external_inhibit(False)
    policy.observe_link_state(
        link_snapshot(
            state=int(LinkState.LOST),
            transport_connected=False,
            motion_allowed=False,
            upper_layer_inhibit=True,
            reason="transport_disconnected",
        ),
        1.2,
    )
    result = policy.request_rearm(1.2)
    assert not result
    assert GateState.BLOCKED_LINK_NOT_READY.value in result.reason


def test_hard_timeout_link_state_has_stable_reason():
    """A hard-timeout lock is not flattened into generic link loss."""
    policy = healthy_policy()
    policy.observe_link_state(
        link_snapshot(
            state=int(LinkState.HARD_TIMEOUT_LOCKED),
            motion_allowed=False,
            upper_layer_inhibit=True,
            reason="COMM_HARD_TIMEOUT",
        ),
        1.1,
    )

    decision = policy.evaluate(1.1)
    assert decision.state is GateState.BLOCKED_HARD_TIMEOUT
    assert decision.reason_code is InhibitReason.HARD_TIMEOUT


def test_estop_and_obstacle_stop_have_fail_closed_priority():
    """ESTOP remains specific while obstacle stop remains safety-blocked."""
    estop = healthy_policy()
    estop.observe_base_state(
        SafetyState.ESTOP,
        int(StatusFlag.ESTOP_ACTIVE),
        1.1,
    )
    decision = estop.evaluate(1.1)
    assert decision.state is GateState.BLOCKED_ESTOP
    assert decision.reason_code is InhibitReason.ESTOP

    obstacle = healthy_policy()
    obstacle.observe_base_state(SafetyState.OBSTACLE_STOP, 0, 1.1)
    decision = obstacle.evaluate(1.1)
    assert decision.state is GateState.BLOCKED_BASE_SAFETY


@pytest.mark.parametrize(
    "flag",
    [
        StatusFlag.ULTRASONIC_STOP,
        StatusFlag.ULTRASONIC_FAULT,
        StatusFlag.LEFT_ENCODER_FAULT,
        StatusFlag.RIGHT_DRIVER_FAULT,
        StatusFlag.OVERCURRENT,
        StatusFlag.UNDERVOLTAGE,
        StatusFlag.OVERTEMP,
        StatusFlag.ODOM_INVALID,
        StatusFlag.CONTROL_LOOP_OVERRUN,
        StatusFlag.ULTRASONIC_STALE,
    ],
)
def test_blocking_status_flags_close_the_gate(flag):
    """Required Protocol 4.4 fault bits always close the gate."""
    policy = healthy_policy()
    policy.observe_base_state(SafetyState.NORMAL, int(flag), 1.1)

    decision = policy.evaluate(1.1)
    assert decision.state is GateState.BLOCKED_BASE_FAULT
    assert decision.blocking_status_flags == int(flag)


@pytest.mark.parametrize("bad_value", [math.nan, math.inf, -math.inf])
def test_non_finite_commands_are_rejected(bad_value):
    """Non-finite values never enter the final velocity output."""
    policy = healthy_policy()

    assert not policy.observe_selected(
        command(linear_x=bad_value),
        1.1,
    )
    assert (
        policy.evaluate(1.1).state
        is GateState.BLOCKED_INVALID_COMMAND
    )


@pytest.mark.parametrize(
    "value",
    [
        command(linear_y=0.01),
        command(linear_x=0.31),
        command(angular_z=0.61),
    ],
)
def test_unsupported_or_excessive_commands_are_rejected(value):
    """The gate rejects unsafe Twist content instead of clipping silently."""
    policy = healthy_policy()

    assert not policy.observe_collision_safe(value, 1.1)
    assert (
        policy.evaluate(1.1).state
        is GateState.BLOCKED_INVALID_COMMAND
    )


def test_invalid_command_recovery_requires_both_new_inputs():
    """Replacing only one input cannot recover invalid motion data."""
    policy = healthy_policy()
    send_both(policy, command(), 1.1)
    assert policy.evaluate(1.1).allowed

    assert not policy.observe_selected(command(angular_z=math.nan), 1.2)
    assert (
        policy.evaluate(1.2).state
        is GateState.BLOCKED_INVALID_COMMAND
    )
    assert policy.observe_selected(command(), 1.3)
    assert (
        policy.evaluate(1.3).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert policy.observe_collision_safe(command(), 1.4)
    assert policy.evaluate(1.4).allowed


def test_link_snapshot_accepts_message_like_mapping_and_validates_ranges():
    """The policy remains ROS-independent while accepting wrapper data."""
    policy = MotionGatePolicy()
    policy.observe_base_state(SafetyState.NORMAL, 0, 1.0)
    assert not policy.observe_link_state(
        {
            "state": int(LinkState.READY),
            "transport_connected": True,
            "base_state_fresh": True,
            "ultrasonic_state_fresh": True,
            "session_ready": True,
            "motion_allowed": True,
            "upper_layer_inhibit": False,
            "session_id": 12,
            "boot_id": 23,
            "requested_control_mode": int(ControlMode.VELOCITY),
            "observed_control_mode": int(ControlMode.VELOCITY),
            "safety_state": int(SafetyState.NORMAL),
            "status_flags": 0,
            "reason": "ready",
        },
        1.0,
    )
    assert (
        policy.evaluate(1.0).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    with pytest.raises(ValueError):
        LinkStateSnapshot(boot_id=0x10000)


def test_configuration_rejects_weakened_protocol44_contract():
    """Timing, limits, states, and blocking bits cannot be weakened."""
    invalid_values = [
        {"selected_timeout_s": 0.0},
        {"base_state_timeout_s": -1.0},
        {"link_state_timeout_s": 0.51},
        {"max_linear_x": 0.0},
        {"max_linear_x": 0.31},
        {"max_angular_z": 0.61},
        {"allowed_safety_states": ()},
        {"allowed_safety_states": (0,)},
        {"allowed_safety_states": (1, 0)},
        {"blocking_status_mask": 0},
    ]
    for values in invalid_values:
        with pytest.raises(ValueError):
            MotionGateConfig(**values)


def test_configuration_may_be_more_conservative_or_block_more_flags():
    """Configuration can tighten policy without removing required checks."""
    config = MotionGateConfig(
        selected_timeout_s=0.10,
        collision_timeout_s=0.10,
        base_state_timeout_s=0.20,
        link_state_timeout_s=0.20,
        max_linear_x=0.05,
        max_angular_z=0.10,
        blocking_status_mask=(
            MotionGateConfig().blocking_status_mask
            | int(StatusFlag.COMMAND_REJECTED)
        ),
    )

    assert config.max_linear_x == 0.05
    assert config.link_state_timeout_s == 0.20


def test_protocol5_odom_unavailable_blocks_motion():
    """Protocol 5 localization loss closes the final motion gate."""
    policy = healthy_protocol5_policy()
    observe_health(
        policy,
        1.1,
        status_flags=int(StatusFlag.ODOM_INVALID),
        odom_availability=int(SensorAvailability.UNAVAILABLE),
        communication_ready=True,
        ultrasonic_availability=int(SensorAvailability.AVAILABLE),
        command_generation=1,
    )
    send_both(policy, command(), 1.11)

    decision = policy.evaluate(1.11)
    assert not decision.allowed
    assert decision.state is GateState.BLOCKED_LINK_INHIBIT
    assert not policy.rearm_required


def test_protocol5_ultrasonic_recovery_discards_old_without_rearm():
    """Sensor recovery requires only commands received after its generation."""
    policy = healthy_protocol5_policy()
    send_both(policy, command(), 1.01)
    assert policy.evaluate(1.01).allowed

    observe_health(
        policy,
        1.1,
        safety_state=SafetyState.OBSTACLE_STOP,
        status_flags=int(StatusFlag.ULTRASONIC_STOP),
        communication_ready=True,
        motion_inhibited=True,
        motion_inhibit_reasons=8,
        fresh_twist_required=True,
        ultrasonic_availability=int(SensorAvailability.AVAILABLE),
        command_generation=2,
        motion_allowed=False,
        upper_layer_inhibit=True,
        reason="ultrasonic_danger",
    )
    assert policy.evaluate(1.1).state is GateState.BLOCKED_BASE_SAFETY
    assert not policy.rearm_required

    observe_health(
        policy,
        1.2,
        communication_ready=True,
        motion_inhibited=False,
        motion_inhibit_reasons=0,
        fresh_twist_required=True,
        ultrasonic_availability=int(SensorAvailability.AVAILABLE),
        command_generation=2,
        motion_allowed=False,
        upper_layer_inhibit=True,
        reason="fresh_twist_required_after_ultrasonic_recovery",
    )
    assert (
        policy.evaluate(1.2).state
        is GateState.WAITING_FOR_FRESH_COMMAND
    )
    assert not policy.rearm_required

    send_both(policy, command(linear_x=0.06), 1.21)
    assert policy.evaluate(1.21).allowed


def test_protocol5_ultrasonic_stale_and_fault_keep_communication():
    """Protocol 5 sensor loss blocks motion without a communication rearm."""
    for availability, reason_mask in (
        (SensorAvailability.STALE, 16),
        (SensorAvailability.FAULT, 32),
    ):
        policy = healthy_protocol5_policy()
        observe_health(
            policy,
            1.1,
            communication_ready=True,
            motion_inhibited=True,
            motion_inhibit_reasons=reason_mask,
            fresh_twist_required=True,
            ultrasonic_availability=int(availability),
            command_generation=2,
            motion_allowed=False,
            upper_layer_inhibit=True,
            reason=f"ultrasonic_{availability.name.lower()}",
        )
        decision = policy.evaluate(1.1)
        assert decision.state is GateState.BLOCKED_LINK_INHIBIT
        assert not policy.rearm_required


def test_protocol5_communication_rebuild_still_requires_explicit_rearm():
    """A recovered communication context keeps the inherited manual barrier."""
    policy = healthy_protocol5_policy()
    policy.observe_link_state(
        link_snapshot(
            communication_ready=False,
            session_ready=False,
            motion_inhibited=True,
            motion_inhibit_reasons=3,
            fresh_twist_required=True,
            communication_rearm_required=True,
            command_generation=2,
            state=int(LinkState.LOST),
            motion_allowed=False,
            upper_layer_inhibit=True,
            reason="BASE_STATE_timeout",
        ),
        1.1,
    )
    assert policy.rearm_required

    observe_health(
        policy,
        1.2,
        communication_ready=True,
        motion_inhibited=True,
        motion_inhibit_reasons=2,
        fresh_twist_required=True,
        communication_rearm_required=True,
        ultrasonic_availability=int(SensorAvailability.AVAILABLE),
        command_generation=2,
        motion_allowed=False,
        upper_layer_inhibit=True,
        reason="communication_ready_rearm_required",
    )
    assert (
        policy.evaluate(1.2).state
        is GateState.BLOCKED_REARM_REQUIRED
    )
    result = policy.request_rearm(1.2)
    assert result.accepted
    assert policy.link_command_generation == 2


def test_protocol5_inertial_unavailable_does_not_block_motion():
    """Step 3 availability entries do not invent an inertial motion gate."""
    policy = healthy_protocol5_policy()
    observe_health(
        policy,
        1.1,
        communication_ready=True,
        ultrasonic_availability=int(SensorAvailability.AVAILABLE),
        imu_availability=int(SensorAvailability.FAULT),
        command_generation=1,
    )
    send_both(policy, command(), 1.11)
    assert policy.evaluate(1.11).allowed


def test_protocol5_configuration_rejects_legacy_sensor_blocking_bits():
    """P5 cannot silently restore ODOM or ultrasonic generic blocking."""
    with pytest.raises(ValueError):
        MotionGateConfig(
            protocol_profile="5.0",
            blocking_status_mask=DEFAULT_BLOCKING_STATUS_MASK,
        )


def test_protocol5_configuration_caps_base_state_timeout():
    with pytest.raises(ValueError):
        MotionGateConfig(
            protocol_profile="5.0",
            base_state_timeout_s=0.21,
            blocking_status_mask=PROTOCOL5_BLOCKING_STATUS_MASK,
        )


def test_p6_identical_intent_retains_collision_barrier_but_all_leases_apply():
    from dataclasses import replace
    policy=healthy_protocol5_policy()
    policy.config=replace(policy.config,protocol_profile="6.0")
    policy.observe_selected(command(),1.01)
    policy.observe_collision_safe(command(),1.02)
    assert policy.evaluate(1.03).allowed
    policy.observe_selected(command(),1.04)
    assert policy.evaluate(1.05).allowed
    policy.observe_selected(command(angular_z=.1),1.06)
    assert not policy.evaluate(1.07).allowed
    policy.observe_collision_safe(command(angular_z=.1),1.08)
    assert policy.evaluate(1.09).allowed
    assert not policy.evaluate(1.40).allowed
