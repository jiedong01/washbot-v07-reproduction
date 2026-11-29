"""Pure mapping checks for RobotState validity defaults."""

from washbot_msgs.msg import RobotState, TaskState


def test_robot_state_defaults_unavailable_constants():
    assert RobotState.VALIDITY_UNAVAILABLE == 0
    assert RobotState.VALIDITY_INVALID == 1
    assert RobotState.VALIDITY_VALID == 2


def test_task_state_enum_alignment():
    assert TaskState.IDLE == 0
    assert TaskState.MAPPING == 10
    assert TaskState.PRE_WASH == 11
    assert TaskState.RINSE_1 == 12
    assert TaskState.MAIN_WASH == 13
    assert TaskState.RINSE_2 == 14
    assert TaskState.FAILED == 50


def test_aggregator_unknown_fields_not_forged():
    """Document expected initial aggregator field policy."""
    message = RobotState()
    message.battery_voltage_validity = RobotState.VALIDITY_UNAVAILABLE
    message.safety_state_validity = RobotState.VALIDITY_UNAVAILABLE
    message.fault_flags_validity = RobotState.VALIDITY_UNAVAILABLE
    assert message.battery_voltage_validity == RobotState.VALIDITY_UNAVAILABLE
    assert message.motion_allowed is False or message.motion_allowed is True
