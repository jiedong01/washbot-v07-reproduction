from types import SimpleNamespace as NS
import math

from washbot_debug_control.manual_ros_telemetry import ManualTelemetry


def header(stamp_ns=100_000_000_000):
    return NS(stamp=NS(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000))


def link(**updates):
    data = dict(header=header(), boot_id=7, session_id=42, command_generation=9,
        communication_ready=True, transport_connected=True, base_state_fresh=True,
        ultrasonic_state_fresh=True, motion_allowed=True, motion_inhibited=False,
        upper_layer_inhibit=False, fresh_twist_required=False,
        communication_rearm_required=False, odom_availability=1,
        ultrasonic_availability=1, imu_availability=1, reason='ready')
    data.update(updates)
    return NS(**data)


def base(**updates):
    data = dict(header=header(), boot_id=7, session_id_echo=42, frame_seq=1,
                cmd_seq_echo=50, control_mode=0, safety_state=0, status_flags=0,
                vx_actual_mm_s=0, wz_actual_mrad_s=0)
    data.update(updates)
    return NS(**data)


def system(**updates):
    data = dict(boot_id=7, session_id_echo=42, frame_seq=1, mode=1, state=2, fault_code=0)
    data.update(updates)
    return NS(**data)


def imu(**updates):
    data = dict(header=header(), orientation=NS(x=0., y=0., z=math.sin(.25), w=math.cos(.25)),
                orientation_covariance=[.1] * 9)
    data.update(updates)
    return NS(**data)


def telemetry():
    return ManualTelemetry(state_timeout_s=.2, system_timeout_s=.3, imu_timeout_s=.2)


def prime(t):
    t.on_link(link(), 10., 100_000_000_000)
    t.on_system(system(), 10.)
    t.on_base(base(), 10., 100_000_000_000)
    t.on_imu(imu(), 10., 100_000_000_000)
    t.set_mode_confirmed((7, 42, 9), 10.)


def test_requires_matching_fresh_identity_sensor_and_mode_evidence():
    t = telemetry()
    prime(t)
    feedback = t.feedback(10.01, stopped_epoch=3)
    assert feedback.ready and feedback.identity == (7, 42, 9)
    assert feedback.heading_rad == pytest.approx(.5)
    assert feedback.stopped_epoch == 3
    assert t.feedback(10.21, stopped_epoch=3) is None


def test_duplicate_frames_and_old_source_stamp_do_not_refresh_feedback():
    t = telemetry()
    prime(t)
    t.on_base(base(), 10.15, 100_150_000_000)
    t.on_imu(imu(), 10.15, 100_150_000_000)
    assert t.feedback(10.21, stopped_epoch=None) is None


def test_identity_change_after_lock_is_a_terminal_failure():
    t = telemetry()
    prime(t)
    t.lock_identity()
    t.on_link(link(boot_id=8, header=header(100_010_000_000)), 10.01, 100_010_000_000)
    assert t.failure == 'identity_changed'
    assert t.feedback(10.02, stopped_epoch=3) is None


def test_inhibits_invalid_imu_and_missing_mode_evidence_fail_closed():
    t = telemetry()
    prime(t)
    t.on_link(link(motion_allowed=False, motion_inhibited=True,
                   header=header(100_010_000_000)), 10.01, 100_010_000_000)
    assert t.feedback(10.02, None) is None
    t = telemetry()
    prime(t)
    invalid = imu(header=header(100_010_000_000), orientation=NS(x=0., y=0., z=0., w=0.))
    t.on_imu(invalid, 10.01, 100_010_000_000)
    assert t.feedback(10.02, None) is None
    t = telemetry()
    t.on_link(link(), 10., 100_000_000_000)
    t.on_system(system(), 10.)
    t.on_base(base(), 10., 100_000_000_000)
    t.on_imu(imu(), 10., 100_000_000_000)
    assert t.feedback(10.01, None) is None


import pytest


def test_mode_confirmation_can_be_revoked_immediately():
    t = telemetry()
    prime(t)
    assert t.feedback(10.01, None)
    t.revoke_mode()
    assert t.feedback(10.02, None) is None
