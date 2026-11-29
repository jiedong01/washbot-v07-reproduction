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

"""Unit tests for the Protocol 4.4 motion gate ROS wrapper helpers."""

import pytest

from geometry_msgs.msg import Twist
from washbot_msgs.msg import BaseLinkState, MotionInhibit

from washbot_bringup.motion_gate import (
    GateDecision,
    GateState,
    InhibitReason,
    LinkState,
    VelocityCommand,
)
from washbot_bringup.motion_gate_node import (
    DEPLOYMENT_LOCKED_REASON,
    MotionGateNodeConfig,
    MotionGateOutputPolicy,
    MotionInhibitTracker,
    twist_from_velocity_command,
    velocity_command_from_twist,
)


def allowed_decision(command=None):
    """Build an allowed policy result for output-planning tests."""
    return GateDecision(
        allowed=True,
        state=GateState.ALLOWED,
        command=command or VelocityCommand(linear_x=0.05),
        safety_state=0,
        status_flags=0,
        reason_code=InhibitReason.NONE,
        link_state=int(LinkState.READY),
        boot_id=21,
        session_id=11,
    )


def blocked_decision(
    state=GateState.BLOCKED_ESTOP,
    reason_code=InhibitReason.ESTOP,
    **values,
):
    """Build a blocked policy result for output-planning tests."""
    fields = {
        "allowed": False,
        "state": state,
        "safety_state": 5,
        "status_flags": 8,
        "reason_code": reason_code,
        "link_state": int(LinkState.SAFETY_LOCKED),
        "boot_id": 21,
        "session_id": 11,
    }
    fields.update(values)
    return GateDecision(**fields)


def test_default_node_configuration_is_deployment_locked():
    """Installing the executable cannot enable final velocity output."""
    config = MotionGateNodeConfig()

    assert config.output_enabled is False
    assert config.protocol44_base_acceptance_authorized is False
    assert config.output_topic == "/cmd_vel_final"
    assert config.base_state_topic == "/base/state"
    assert config.link_state_topic == "/base/link_state"
    assert config.external_inhibit_topic == "/motion_gate/external_inhibit"
    assert config.inhibit_topic == "/motion_gate/inhibit"
    assert config.rearm_service == "/motion_gate/rearm"
    assert config.communication_rearm_ack_topic == (
        "/base/communication_rearm_ack"
    )
    assert config.protocol_profile == "4.4"
    assert config.policy_reason_topic == "/motion_gate/policy_reason"
    assert 1.0 / config.evaluation_rate_hz <= 0.02


def test_locked_output_policy_never_emits_velocity_or_allow_true():
    """The deployment lock overrides an otherwise allowed decision."""
    output = MotionGateOutputPolicy(output_enabled=False, stop_burst_count=3)

    plan = output.plan(allowed_decision())

    assert not plan.allowed
    assert plan.reason == DEPLOYMENT_LOCKED_REASON
    assert plan.command is None


def test_enabled_output_policy_forwards_only_allowed_command():
    """An isolated enabled policy forwards a validated command."""
    output = MotionGateOutputPolicy(output_enabled=True, stop_burst_count=3)
    value = VelocityCommand(linear_x=0.05, angular_z=-0.1)

    plan = output.plan(allowed_decision(value))

    assert plan.allowed
    assert plan.reason == GateState.ALLOWED.value
    assert plan.command == value


def test_allowed_decision_without_command_fails_closed():
    """A malformed allowed result cannot reach the ROS velocity topic."""
    output = MotionGateOutputPolicy(output_enabled=True, stop_burst_count=3)
    decision = GateDecision(
        allowed=True,
        state=GateState.ALLOWED,
        reason_code=InhibitReason.NONE,
    )

    plan = output.plan(decision)

    assert not plan.allowed
    assert plan.reason == "allowed_without_command"
    assert plan.command is None


def test_allowed_to_blocked_transition_has_finite_zero_burst():
    """A block edge emits exactly the configured number of zeroes."""
    output = MotionGateOutputPolicy(output_enabled=True, stop_burst_count=3)
    assert output.plan(allowed_decision()).allowed

    plans = [output.plan(blocked_decision()) for _ in range(5)]

    assert [plan.command for plan in plans] == [
        VelocityCommand(),
        VelocityCommand(),
        VelocityCommand(),
        None,
        None,
    ]
    assert all(not plan.allowed for plan in plans)
    assert all(plan.reason == GateState.BLOCKED_ESTOP.value for plan in plans)


def test_blocked_startup_does_not_publish_zero_forever():
    """A gate that was never allowed remains silent on velocity output."""
    output = MotionGateOutputPolicy(output_enabled=True, stop_burst_count=3)

    plans = [output.plan(blocked_decision()) for _ in range(5)]

    assert all(plan.command is None for plan in plans)


def test_structured_inhibit_edges_are_repeatable_under_deployment_lock():
    """Keep generation stable until effective or policy state changes."""
    tracker = MotionInhibitTracker()
    output = MotionGateOutputPolicy(output_enabled=False, stop_burst_count=3)
    decision = blocked_decision()

    first = tracker.observe(decision, output.plan(decision))
    repeated = tracker.observe(decision, output.plan(decision))
    boot = blocked_decision(
        state=GateState.BLOCKED_BOOT_CHANGED,
        reason_code=InhibitReason.BOOT_CHANGED,
        safety_state=0,
        status_flags=0,
        link_state=int(LinkState.READY),
        boot_id=22,
        rearm_required=True,
        detail="boot_id_changed_rearm_required",
    )
    changed = tracker.observe(boot, output.plan(boot))

    assert first.edge
    assert first.generation == 1
    assert first.reason_code is InhibitReason.DEPLOYMENT_LOCKED
    assert first.reason == DEPLOYMENT_LOCKED_REASON
    assert not repeated.edge
    assert repeated.generation == 1
    assert changed.edge
    assert changed.generation == 2
    assert changed.reason_code is InhibitReason.DEPLOYMENT_LOCKED


def test_enabled_structured_inhibit_preserves_policy_reason_code():
    """Without deployment lock the typed reason is the policy reason."""
    tracker = MotionInhibitTracker()
    output = MotionGateOutputPolicy(output_enabled=True, stop_burst_count=0)
    decision = blocked_decision(
        state=GateState.BLOCKED_HARD_TIMEOUT,
        reason_code=InhibitReason.HARD_TIMEOUT,
        detail="COMM_HARD_TIMEOUT",
    )

    event = tracker.observe(decision, output.plan(decision))

    assert event.edge
    assert event.reason_code is InhibitReason.HARD_TIMEOUT
    assert event.reason == GateState.BLOCKED_HARD_TIMEOUT.value
    assert event.detail == "COMM_HARD_TIMEOUT"


def test_twist_conversion_preserves_every_component():
    """The wrapper cannot hide unsupported components from validation."""
    message = Twist()
    message.linear.x = 1.0
    message.linear.y = 2.0
    message.linear.z = 3.0
    message.angular.x = 4.0
    message.angular.y = 5.0
    message.angular.z = 6.0

    command = velocity_command_from_twist(message)
    rebuilt = twist_from_velocity_command(command)

    assert command == VelocityCommand(1.0, 2.0, 3.0, 4.0, 5.0, 6.0)
    assert rebuilt.linear.x == 1.0
    assert rebuilt.linear.y == 2.0
    assert rebuilt.linear.z == 3.0
    assert rebuilt.angular.x == 4.0
    assert rebuilt.angular.y == 5.0
    assert rebuilt.angular.z == 6.0


@pytest.mark.parametrize(
    "values",
    [
        {"selected_topic": "cmd_vel_selected"},
        {"selected_topic": ""},
        {"output_topic": "/cmd_vel_selected"},
        {"base_state_topic": "/base/link_state"},
        {"allow_topic": "/same", "reason_topic": "/same"},
        {"reason_topic": "/same", "policy_reason_topic": "/same"},
        {"inhibit_topic": "/motion_gate/reason"},
        {"external_inhibit_topic": "/motion_gate/inhibit"},
        {"rearm_service": "motion_gate/rearm"},
        {"rearm_service": "/motion_gate/reason"},
        {"communication_rearm_ack_topic": "base/rearm"},
        {"communication_rearm_ack_topic": "/motion_gate/rearm"},
        {"protocol_profile": "5"},
        {"evaluation_rate_hz": 0.0},
        {"evaluation_rate_hz": 201.0},
        {"stop_burst_count": -1},
        {"stop_burst_count": 101},
        {"output_enabled": True},
    ],
)
def test_node_configuration_rejects_ambiguous_or_unsafe_values(values):
    """Invalid ROS graph or scheduler configuration fails at startup."""
    with pytest.raises(ValueError):
        MotionGateNodeConfig(**values)


def test_isolated_output_requires_a_non_production_topic():
    """Offline tests can emit only after changing the final topic name."""
    config = MotionGateNodeConfig(
        output_enabled=True,
        output_topic="/cmd_vel_motion_gate_test",
    )

    assert config.output_enabled
    assert config.output_topic == "/cmd_vel_motion_gate_test"


def test_final_output_requires_base_acceptance_authorization():
    """Only the dedicated base-only acceptance launch may use final output."""
    config = MotionGateNodeConfig(
        output_enabled=True,
        protocol44_base_acceptance_authorized=True,
    )

    assert config.output_topic == "/cmd_vel_final"
    assert config.protocol44_base_acceptance_authorized


@pytest.mark.parametrize(
    "values",
    [
        {"protocol44_base_acceptance_authorized": True},
        {
            "output_enabled": True,
            "output_topic": "/cmd_vel_motion_gate_test",
            "protocol44_base_acceptance_authorized": True,
        },
    ],
)
def test_base_acceptance_authorization_cannot_be_reused(values):
    """The acceptance bit cannot unlock a test topic or a disabled gate."""
    with pytest.raises(ValueError):
        MotionGateNodeConfig(**values)


def test_ros_message_constants_match_policy_contract():
    """Generated message reason and link constants stay byte-compatible."""
    assert MotionInhibit.REASON_NONE == int(InhibitReason.NONE)
    assert MotionInhibit.REASON_DEPLOYMENT_LOCKED == int(
        InhibitReason.DEPLOYMENT_LOCKED
    )
    assert MotionInhibit.REASON_BOOT_CHANGED == int(
        InhibitReason.BOOT_CHANGED
    )
    assert MotionInhibit.REASON_REARM_REQUIRED == int(
        InhibitReason.REARM_REQUIRED
    )
    assert MotionInhibit.REASON_INVALID_COMMAND == int(
        InhibitReason.INVALID_COMMAND
    )
    assert BaseLinkState.LINK_READY == int(LinkState.READY)
    assert BaseLinkState.LINK_HARD_TIMEOUT_LOCKED == int(
        LinkState.HARD_TIMEOUT_LOCKED
    )
    assert BaseLinkState.LINK_SESSION_MISMATCH == int(
        LinkState.SESSION_MISMATCH
    )
    assert BaseLinkState.AVAILABILITY_AVAILABLE == 1
    assert BaseLinkState.MOTION_INHIBIT_ULTRASONIC_STALE == 16
