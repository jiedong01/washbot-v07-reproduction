"""Pure admission-policy tests for Protocol 5 task coordination."""

from pathlib import Path

from washbot_decision.protocol5_task_coordinator import (
    LinkObservation,
    SystemObservation,
    TASK_REQUIREMENTS,
    evaluate_task_admission,
)
from washbot_msgs.msg import BaseLinkState, SystemState


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_ament_cmake_installs_protocol5_task_coordinator_entrypoint():
    cmake = (PACKAGE_ROOT / 'CMakeLists.txt').read_text(encoding='utf-8')
    wrapper = PACKAGE_ROOT / 'scripts' / 'nodes' / (
        'protocol5_task_coordinator'
    )
    assert 'scripts/nodes/protocol5_task_coordinator' in cmake
    assert 'test_protocol5_task_coordinator.py' in cmake
    assert wrapper.is_file()
    assert 'washbot_decision.protocol5_task_coordinator import main' in (
        wrapper.read_text(encoding='utf-8')
    )


def link(now=10.0, **overrides):
    values = {
        'received_at': now,
        'communication_ready': True,
        'base_state_fresh': True,
        'motion_inhibited': False,
        'ultrasonic_availability': BaseLinkState.AVAILABILITY_AVAILABLE,
        'session_id': 42,
        'boot_id': 7,
        'odom_availability': BaseLinkState.AVAILABILITY_AVAILABLE,
        'imu_availability': BaseLinkState.AVAILABILITY_AVAILABLE,
    }
    values.update(overrides)
    return LinkObservation(**values)


def system(role='mapping', now=10.0, **overrides):
    requirements = TASK_REQUIREMENTS[role]
    values = {
        'received_at': now,
        'boot_id': 7,
        'session_id_echo': 42,
        'mode': requirements.mode,
        'state': SystemState.TASK_STATE_RUNNING,
        'camera_target': requirements.camera_target or 0,
        'camera_state': SystemState.CAMERA_STATE_READY,
        'fault_code': 0,
    }
    values.update(overrides)
    return SystemObservation(**values)


def evaluate(role='mapping', observed_link=None, observed_system=None, **kwargs):
    return evaluate_task_admission(
        TASK_REQUIREMENTS[role],
        observed_link if observed_link is not None else link(),
        observed_system if observed_system is not None else system(role),
        now=10.1,
        state_timeout=0.6,
        require_imu=kwargs.get('require_imu', True),
        allow_unverified_camera=kwargs.get(
            'allow_unverified_camera', False
        ),
    )


def test_mapping_requests_level_camera_and_requires_ready_feedback():
    assert evaluate().allowed
    unverified = system(
        camera_state=SystemState.CAMERA_STATE_ACCEPTED_UNVERIFIED
    )
    assert evaluate(observed_system=unverified).reason == (
        'camera_state_not_ready'
    )
    assert evaluate(
        observed_system=unverified,
        allow_unverified_camera=True,
    ).allowed


def test_navigation_never_requires_or_changes_camera_target():
    assert TASK_REQUIREMENTS['navigation'].camera_target is None
    assert TASK_REQUIREMENTS['auto_navigation'].camera_target is None
    assert evaluate('navigation').allowed


def test_auto_work_requests_down_camera():
    requirements = TASK_REQUIREMENTS['auto_work']

    assert requirements.camera_target == SystemState.CAMERA_TARGET_DOWN
    assert evaluate('auto_work').allowed


def test_motion_gate_ultrasonic_odom_and_inertial_loss_inhibit_tasks():
    motion_inhibited = link(motion_inhibited=True)
    assert evaluate(observed_link=motion_inhibited).reason == (
        'motion_gate_inhibited'
    )
    ultrasonic_stale = link(
        ultrasonic_availability=BaseLinkState.AVAILABILITY_STALE
    )
    assert evaluate(observed_link=ultrasonic_stale).reason == (
        'ultrasonic_unavailable'
    )
    odom_invalid = link(
        odom_availability=BaseLinkState.AVAILABILITY_UNAVAILABLE
    )
    assert evaluate(observed_link=odom_invalid).reason == (
        'wheel_odometry_unavailable'
    )
    imu_stale = link(
        imu_availability=BaseLinkState.AVAILABILITY_STALE
    )
    assert evaluate(observed_link=imu_stale).reason == 'imu_unavailable'
    assert evaluate(
        observed_link=imu_stale, require_imu=False
    ).allowed


def test_stale_or_mismatched_state_is_fail_closed():
    assert evaluate(observed_link=link(now=9.0)).reason == (
        'base_link_state_unavailable_or_stale'
    )
    mismatch = system(session_id_echo=41)
    assert evaluate(observed_system=mismatch).reason == (
        'system_session_mismatch'
    )
    fault = system(fault_code=9)
    assert evaluate(observed_system=fault).reason == 'system_fault'


def test_not_implemented_and_idle_roles_never_admit_motion():
    unavailable = system(state=SystemState.TASK_STATE_NOT_IMPLEMENTED)
    assert evaluate(observed_system=unavailable).reason == (
        'task_state_not_runnable'
    )
    idle_result = evaluate_task_admission(
        TASK_REQUIREMENTS['idle'], link(), system(), 10.1, 0.6,
        False, False
    )
    assert idle_result.reason == 'task_role_idle'


def test_shutdown_is_idempotent_after_signal_handling():
    source = Path(
        __file__
    ).parents[1].joinpath(
        'washbot_decision', 'protocol5_task_coordinator.py'
    ).read_text(encoding='utf-8')

    assert 'if rclpy.ok():\n            rclpy.shutdown()' in source
