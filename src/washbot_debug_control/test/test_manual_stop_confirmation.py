import pytest

from washbot_debug_control.manual_stop_confirmation import (
    BaseStopSample,
    StopConfirmation,
)


IDENTITY = (7, 42, 9)


def tracker(**overrides):
    options = dict(identity=IDENTITY, baseline_command_sequence=65534,
                   started_at=10.0, timeout_s=2.0, feedback_timeout_s=0.2,
                   required_frames=3, linear_threshold_mm_s=20,
                   angular_threshold_mrad_s=30)
    options.update(overrides)
    confirmation = StopConfirmation(**options)
    confirmation.bind_sent_stop(identity=options['identity'], wire_sequence=0, bound_at=options['started_at'])
    return confirmation


def sample(frame, echo=0, vx=0, wz=0, mode=0, identity=IDENTITY, received=10.05):
    return BaseStopSample(identity, frame, echo, mode, vx, wz, received)


def test_requires_fresh_distinct_frames_and_new_stop_echo_with_wrap():
    check = tracker()
    assert check.observe(10.05, sample(65535, echo=65534)) == 'waiting'
    assert check.observe(10.06, sample(0, echo=0, received=10.06)) == 'waiting'
    # Repeated frame must not count a second time.
    assert check.observe(10.07, sample(0, echo=0, received=10.07)) == 'waiting'
    assert check.observe(10.08, sample(1, received=10.08)) == 'waiting'
    assert check.observe(10.09, sample(2, received=10.09)) == 'confirmed'
    assert check.observe(10.31, None) == 'feedback_stale'
    assert check.observe(10.32, sample(3, received=10.32)) == 'feedback_stale'


def test_motion_wrong_mode_and_stale_feedback_reset_consecutive_count():
    check = tracker()
    assert check.observe(10.05, sample(1)) == 'waiting'
    assert check.observe(10.06, sample(2, vx=21, received=10.06)) == 'waiting'
    assert check.observe(10.07, sample(3, wz=31, received=10.07)) == 'waiting'
    assert check.observe(10.08, sample(4, mode=1, received=10.08)) == 'waiting'
    assert check.observe(10.30, sample(5, received=10.05)) == 'waiting'
    assert check.observe(10.31, sample(6, received=10.31)) == 'waiting'
    assert check.observe(10.32, sample(7, received=10.32)) == 'waiting'
    assert check.observe(10.33, sample(8, received=10.33)) == 'confirmed'


def test_old_frames_cannot_prove_stop_or_reset_sequence_baseline():
    check = tracker()
    assert check.observe(10.05, sample(10)) == 'waiting'
    assert check.observe(10.06, sample(9, received=10.06)) == 'waiting'
    assert check.observe(10.07, sample(10, received=10.07)) == 'waiting'
    assert check.observe(10.08, sample(11, received=10.08)) == 'waiting'
    assert check.observe(10.09, sample(12, received=10.09)) == 'confirmed'


def test_identity_change_or_timeout_fails_closed_and_latches():
    check = tracker()
    assert check.observe(10.05, sample(1, identity=(7, 43, 9))) == 'identity_changed'
    assert check.observe(10.06, sample(2, received=10.06)) == 'identity_changed'
    check = tracker()
    assert check.observe(12.0, None) == 'timeout'
    assert check.observe(12.1, sample(1, received=12.1)) == 'timeout'


def test_rejects_invalid_contract_and_clock_or_sample():
    with pytest.raises(ValueError):
        tracker(required_frames=0)
    with pytest.raises(ValueError):
        tracker(feedback_timeout_s=float('nan'))
    check = tracker()
    assert check.observe(9.9, None) == 'invalid_time'
    check = tracker()
    assert check.observe(10.05, sample(1, received=10.06)) == 'invalid_sample'


def test_regressing_echo_and_receive_time_do_not_count_as_new_evidence():
    check = tracker()
    assert check.observe(10.04, sample(0, echo=0, vx=50, received=10.04)) == 'waiting'
    assert check.observe(10.05, sample(1, echo=2)) == 'waiting'
    assert check.observe(10.06, sample(2, echo=1, received=10.06)) == 'waiting'
    assert check.observe(10.07, sample(3, echo=2, received=10.04)) == 'waiting'
    assert check.observe(10.08, sample(4, echo=2, received=10.08)) == 'waiting'
    assert check.observe(10.09, sample(5, echo=2, received=10.09)) == 'waiting'
    assert check.observe(10.10, sample(6, echo=2, received=10.10)) == 'confirmed'


def test_stop_requires_correlated_wire_receipt_before_counting_frames():
    check = StopConfirmation(identity=IDENTITY, baseline_command_sequence=100,
                             started_at=10.0, timeout_s=2.0, feedback_timeout_s=.2,
                             required_frames=2, linear_threshold_mm_s=20,
                             angular_threshold_mrad_s=30)
    assert check.observe(10.05, sample(1, echo=101)) == 'waiting'
    assert check.observe(10.06, sample(2, echo=102, received=10.06)) == 'waiting'
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=103, bound_at=10.06)
    assert check.observe(10.07, sample(3, echo=102, received=10.07)) == 'waiting'
    assert check.observe(10.08, sample(4, echo=103, received=10.08)) == 'waiting'
    assert check.observe(10.09, sample(5, echo=104, received=10.09)) == 'confirmed'


def test_mismatched_stop_receipt_is_terminal():
    check = StopConfirmation(identity=IDENTITY, baseline_command_sequence=100,
                             started_at=10.0, timeout_s=2.0, feedback_timeout_s=.2,
                             required_frames=2, linear_threshold_mm_s=20,
                             angular_threshold_mrad_s=30)
    assert not check.bind_sent_stop(identity=(7, 43, 9), wire_sequence=101, bound_at=10.0)
    assert check.observe(10.05, sample(1, echo=101)) == 'invalid_stop_receipt'


def test_motion_after_stop_confirmation_is_a_latched_failure():
    check = tracker()
    assert check.observe(10.05, sample(1)) == 'waiting'
    assert check.observe(10.06, sample(2, received=10.06)) == 'waiting'
    assert check.observe(10.07, sample(3, received=10.07)) == 'confirmed'
    assert check.observe(10.08, sample(4, vx=21, received=10.08)) == 'motion_after_confirmation'
    assert check.observe(10.09, sample(5, received=10.09)) == 'motion_after_confirmation'


def test_repeated_correlated_stop_receipts_can_match_later_feedback_without_resetting_deadline():
    check = StopConfirmation(identity=IDENTITY, baseline_command_sequence=100,
                             started_at=10.0, timeout_s=2.0, feedback_timeout_s=.2,
                             required_frames=2, linear_threshold_mm_s=20,
                             angular_threshold_mrad_s=30)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=101, bound_at=10.0)
    assert check.observe(10.05, sample(1, echo=102)) == 'waiting'
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=103, bound_at=10.06)
    assert check.observe(10.07, sample(2, echo=103, received=10.07)) == 'waiting'
    assert check.observe(10.08, sample(3, echo=104, received=10.08)) == 'confirmed'

    check = StopConfirmation(identity=IDENTITY, baseline_command_sequence=100,
                             started_at=10.0, timeout_s=2.0, feedback_timeout_s=.2,
                             required_frames=2, linear_threshold_mm_s=20,
                             angular_threshold_mrad_s=30)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=101, bound_at=10.0)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=102, bound_at=11.99)
    assert check.observe(12.0, None) == 'timeout'


def test_delayed_echo_for_earlier_correlated_stop_still_counts():
    check = StopConfirmation(identity=IDENTITY, baseline_command_sequence=100,
                             started_at=10.0, timeout_s=2.0, feedback_timeout_s=.2,
                             required_frames=2, linear_threshold_mm_s=20,
                             angular_threshold_mrad_s=30)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=101, bound_at=10.0)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=102, bound_at=10.02)
    assert check.observe(10.03, sample(1, echo=101, received=10.03)) == 'waiting'
    assert check.observe(10.04, sample(2, echo=102, received=10.04)) == 'confirmed'


def test_unbound_later_echo_or_replayed_receipt_cannot_confirm_stop():
    check = StopConfirmation(identity=IDENTITY, baseline_command_sequence=100,
                             started_at=10.0, timeout_s=2.0, feedback_timeout_s=.2,
                             required_frames=2, linear_threshold_mm_s=20,
                             angular_threshold_mrad_s=30)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=101, bound_at=10.0)
    assert check.bind_sent_stop(identity=IDENTITY, wire_sequence=102, bound_at=10.01)
    assert check.observe(10.02, sample(1, echo=103, received=10.02)) == 'waiting'
    assert check.observe(10.03, sample(2, echo=104, received=10.03)) == 'waiting'
    assert not check.bind_sent_stop(identity=IDENTITY, wire_sequence=101, bound_at=10.04)
    assert check.observe(10.05, sample(3, echo=102, received=10.05)) == 'invalid_stop_receipt'
