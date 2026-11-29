"""Independent checks for the Protocol 5 absolute-heading test model."""

import struct

import pytest

from protocol5_heading_model import HeadingModel, decode_command


def frame(seq, session=0x1234, vx=0, heading=0, valid_ms=200, mode=0, flags=1):
    # Test-only wire construction; the CRC is a separate bitwise reference.
    data = bytearray(struct.pack("<2sBBHHHhhHBB", b"\xaa\x55", 1, 1,
                                 seq, 10, session, vx, heading, valid_ms, mode, flags))
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xA001 if crc & 1 else 0)
    data.extend(struct.pack("<H", crc))
    return bytes(data)


def establish(model):
    for seq, now in ((1, 0.00), (2, 0.02), (3, 0.04)):
        model.receive(frame(seq), now)
    assert model.session_id == 0x1234
    assert model.request_mode(0x1234, 1)
    model.complete_mode_start()


def test_decode_golden_and_heading_bounds():
    golden = bytes.fromhex("aa55010101000a00341232002306c80001012131")
    cmd = decode_command(golden)
    assert (cmd.sequence, cmd.session, cmd.vx_mm_s, cmd.heading_mrad) == (
        1, 0x1234, 50, 1571
    )
    for heading in (-3142, 0, 3142):
        assert decode_command(frame(1, heading=heading, mode=1)).heading_mrad == heading
    for heading in (-3143, 3143):
        with pytest.raises(ValueError):
            decode_command(frame(1, heading=heading, mode=1))
    corrupt = bytearray(golden)
    corrupt[10] ^= 1
    with pytest.raises(ValueError):
        decode_command(corrupt)


def test_session_needs_three_fresh_stops_before_motion():
    model = HeadingModel()
    model.receive(frame(1, vx=50, mode=1), 0.00)
    assert model.session_id == 0
    model.receive(frame(2), 0.01)
    model.receive(frame(2), 0.02)
    model.receive(frame(3), 0.03)
    assert model.session_id == 0
    model.receive(frame(4), 0.04)
    assert model.session_id == 0x1234
    assert model.request_mode(0x1234, 1)
    model.complete_mode_start()
    model.receive(frame(5, vx=50, heading=1571, mode=1), 0.05)
    assert model.target_heading_rad == pytest.approx(1.571)
    assert model.target_vx_m_s == pytest.approx(0.05)


def test_mode_one_zero_heading_is_not_stop():
    model = HeadingModel()
    establish(model)
    model.yaw_rad = 0.5
    model.receive(frame(4, vx=0, heading=0, mode=1), 0.05)
    model.tick(0.07)
    assert model.active
    assert model.actual_wz_rad_s < 0
    model.receive(frame(5, mode=0), 0.08)
    assert not model.active
    assert model.target_heading_rad is None


def test_ttl_duplicate_and_hard_timeout_retire_session():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, heading=100, mode=1), 0.05)
    model.receive(frame(4, vx=50, heading=200, mode=1), 0.20)
    model.tick(0.26)
    assert not model.active
    assert model.last_accepted_at == 0.05
    model.tick(0.56)
    assert model.session_id == 0
    for seq in (5, 6, 7):
        model.receive(frame(seq), 0.57 + (seq - 5) * 0.02)
    assert model.session_id == 0


def test_wrap_selects_short_turn_and_respects_pid_output_bound():
    model = HeadingModel()
    establish(model)
    model.yaw_rad = 3.13
    model.receive(frame(4, heading=-3130, mode=1), 0.05)
    model.tick(0.07)
    assert 0 < model.actual_wz_rad_s <= 0.349066


def test_actual_motion_is_not_instantly_at_target():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.07)
    assert 0 < model.yaw_rad < 1.0
    assert model.target_heading_rad == 1.0


def test_bench_profile_reports_invalid_odom_and_ultrasonic():
    bench = HeadingModel(profile="bench")
    synthetic = HeadingModel(profile="synthetic")
    assert not bench.odom_valid
    assert bench.ultrasonic_valid_mask == 0
    assert synthetic.odom_valid
    assert synthetic.ultrasonic_valid_mask == 0x0F


def test_invalid_or_duplicate_frames_do_not_refresh_watchdog():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, mode=1), 0.05)
    bad = bytearray(frame(5, vx=50, mode=1))
    bad[-1] ^= 1
    assert model.receive(bytes(bad), 0.20) is False
    assert model.receive(frame(4, vx=50, mode=1), 0.21) is False
    model.tick(0.26)
    assert not model.active


def test_watchdog_stops_at_exact_validity_boundary():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, valid_ms=200, mode=1), 1.0)
    model.tick(1.2)
    assert not model.active


def test_foreign_command_holds_stop_without_transferring_owner():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, mode=1), 0.05)
    model.receive(frame(5, session=0x1235, vx=50, mode=1), 0.06)
    assert not model.active
    assert model.session_id == 0x1234
    assert model.last_accepted_at == 0.05


def test_motion_requires_running_mode_and_matching_source():
    model = HeadingModel()
    for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
        model.receive(frame(seq), now)
    assert model.request_mode(0x1234, 1)
    assert model.task_state == 1  # STARTING
    assert not model.receive(frame(4, vx=50, mode=1), 0.05)
    assert model.last_accepted_at == 0.04
    model.complete_mode_start()
    assert model.receive(frame(5, vx=50, mode=1), 0.06)
    assert model.active


def test_rejected_flags_do_not_advance_sequence_or_watchdog():
    model = HeadingModel()
    establish(model)
    assert not model.receive(frame(4, vx=50, mode=1, flags=9), 0.05)
    assert model.last_accepted_at == 0.04
    assert model.receive(frame(4, vx=50, mode=1), 0.06)


def test_manual_and_auto_source_flags_are_not_interchangeable():
    manual = HeadingModel()
    establish(manual)
    assert not manual.receive(frame(4, vx=50, mode=1, flags=3), 0.05)
    assert manual.receive(frame(4, vx=50, mode=1, flags=1), 0.06)

    auto = HeadingModel()
    for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
        auto.receive(frame(seq), now)
    assert auto.request_mode(0x1234, 4)
    auto.complete_mode_start()
    assert not auto.receive(frame(4, vx=50, mode=1, flags=1), 0.05)
    assert auto.receive(frame(4, vx=50, mode=1, flags=3), 0.06)


def test_active_brake_rejects_nonzero_heading_even_when_vx_is_zero():
    model = HeadingModel()
    establish(model)
    assert not model.receive(frame(4, heading=100, mode=1, flags=5), 0.05)
    assert model.receive(frame(4, heading=0, mode=0, flags=5), 0.06)


def test_pending_handshake_nonstop_breaks_confirmation_even_when_duplicate():
    model = HeadingModel()
    # MCU may retain manual mode after a communication timeout.
    model.robot_mode = 1
    model.task_state = 2
    model.receive(frame(1), 0.01)
    model.receive(frame(2), 0.02)
    model.receive(frame(2, mode=1), 0.03)
    model.receive(frame(3), 0.04)
    model.receive(frame(4), 0.05)
    assert model.session_id == 0
    model.receive(frame(5), 0.06)
    assert model.session_id == 0x1234


def test_changed_heading_bridges_previous_approved_plan_while_running():
    model = HeadingModel(plan_delay_s=0.1)
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.07)
    assert model.actual_vx_m_s == 0
    assert not model.motor_permitted
    model.tick(0.16)
    first_speed = model.actual_vx_m_s
    assert 0 < first_speed <= 0.05
    assert model.motor_permitted
    model.receive(frame(5, vx=50, heading=1100, mode=1), 0.17)
    model.tick(0.18)
    pending_speed = model.actual_vx_m_s
    assert 0 < first_speed <= pending_speed <= 0.05
    assert model.motor_permitted
    model.tick(0.28)
    assert model.motor_permitted and pending_speed <= model.actual_vx_m_s <= 0.05


def test_identical_heartbeat_does_not_extend_old_plan_approval():
    model = HeadingModel(plan_delay_s=0.1)
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.16)  # approve generation 4, originally valid until 0.25
    model.receive(frame(5, vx=50, heading=1000, mode=1), 0.19)
    model.tick(0.20)
    assert model.motor_permitted and 0 < model.actual_vx_m_s <= 0.05
    before_expiry = model.actual_vx_m_s
    model.tick(0.26)  # original approval expired; newer plan still pending
    assert not model.motor_permitted and 0 < model.actual_vx_m_s < before_expiry
    pending_speed = model.actual_vx_m_s
    model.tick(0.30)
    assert model.motor_permitted and pending_speed < model.actual_vx_m_s <= 0.05


@pytest.mark.parametrize("mode", [2, 3])
def test_quick_stop_and_disable_revoke_heading_control(mode):
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.07)
    assert model.active
    assert model.receive(frame(5, mode=mode), 0.08)
    assert not model.active
    assert model.target_heading_rad is None


def test_imu_fault_stops_and_does_not_auto_clear_on_new_command():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.07)
    model.imu_valid = False
    model.tick(0.08)
    assert model.fault_code == 0x122
    assert not model.active
    model.imu_valid = True
    assert not model.receive(frame(5, vx=50, heading=1000, mode=1), 0.09)
    assert model.fault_code == 0x122


def test_auto_mapping_mode_does_not_become_running():
    model = HeadingModel()
    for seq, now in ((1, 0.0), (2, 0.02), (3, 0.04)):
        model.receive(frame(seq), now)
    assert model.request_mode(0x1234, 3)
    model.complete_mode_start()
    assert model.task_state == 5  # MCU reports NOT_IMPLEMENTED
    assert not model.receive(frame(4, vx=50, mode=1, flags=3), 0.05)


def test_stop_cancels_control_but_simulated_feedback_decelerates_over_time():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.07)
    model.tick(0.17)
    before = model.actual_vx_m_s
    assert before > 0
    assert model.receive(frame(5, mode=0), 0.18)
    assert not model.active and not model.motor_permitted
    assert model.actual_vx_m_s == before  # STOP receipt is not physical stop evidence
    model.tick(0.20)
    assert 0 < model.actual_vx_m_s < before
    for index in range(1, 8):
        model.tick(0.20 + index * 0.1)
    assert model.actual_vx_m_s == 0


def test_stop_keeps_simulated_turning_feedback_until_it_decelerates():
    model = HeadingModel()
    establish(model)
    model.receive(frame(4, heading=1000, mode=1), 0.05)
    model.tick(0.07)
    model.tick(0.17)
    before = model.actual_wz_rad_s
    assert before > 0
    model.receive(frame(5, mode=0), 0.18)
    assert not model.active and model.actual_wz_rad_s == before
    model.tick(0.20)
    assert 0 < model.actual_wz_rad_s < before
    for index in range(1, 8):
        model.tick(0.20 + index * 0.1)
    assert model.actual_wz_rad_s == 0


def test_running_heading_update_uses_previous_approved_goal_until_new_approval():
    model = HeadingModel(plan_delay_s=0.1)
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.16)
    assert model.motor_permitted
    model.yaw_rad = 0.0
    model.actual_wz_rad_s = 0.0
    assert model.receive(frame(5, vx=50, heading=-1000, mode=1), 0.17)
    model.tick(0.18)
    assert model.motor_permitted
    assert model.actual_wz_rad_s > 0  # old approved +1000 mrad, not new -1000


def test_frequent_heading_updates_do_not_starve_simulated_plan_processing():
    model = HeadingModel(plan_delay_s=0.04)
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.10)
    assert model.motor_permitted
    for seq in range(5, 25):
        now = 0.10 + (seq - 4) * 0.01
        model.receive(frame(seq, vx=50, heading=1000 + seq, mode=1), now)
        model.tick(now + 0.001)
        assert model.motor_permitted, (seq, now)


def test_velocity_change_cannot_bridge_previous_approved_plan():
    model = HeadingModel(plan_delay_s=0.1)
    establish(model)
    model.receive(frame(4, vx=50, heading=1000, mode=1), 0.05)
    model.tick(0.16)
    assert model.motor_permitted
    model.receive(frame(5, vx=-50, heading=1000, mode=1), 0.17)
    model.tick(0.18)
    assert not model.motor_permitted
