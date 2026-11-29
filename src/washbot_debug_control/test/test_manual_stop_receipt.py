import pytest

from washbot_debug_control.manual_stop_confirmation import BaseStopSample
from washbot_debug_control.manual_stop_receipt import StopReceipt, StopReceiptGuard

IDENTITY = (7, 42, 9)
GID = bytes(range(24))


def guard(**kwargs):
    values = dict(identity=IDENTITY, publisher_gid=GID, baseline_command_sequence=100,
                  started_at=10., timeout_s=2., feedback_timeout_s=.2, required_frames=2,
                  linear_threshold_mm_s=20, angular_threshold_mrad_s=30)
    values.update(kwargs)
    return StopReceiptGuard(**values)


def receipt(request=10, wire=101, identity=IDENTITY, gid=GID):
    return StopReceipt(identity, request, wire, gid)


def sample(frame, echo, now):
    return BaseStopSample(IDENTITY, frame, echo, 0, 0, 0, now)


def test_only_registered_matching_identity_and_publisher_receipt_can_confirm():
    check = guard()
    assert check.register(10, 10.)
    assert not check.accept(receipt(request=9), 10.01)
    assert not check.accept(receipt(identity=(7, 43, 9)), 10.02)
    assert not check.accept(receipt(gid=bytes(reversed(GID))), 10.03)
    assert check.observe(10.04, sample(1, 101, 10.04)) == 'waiting'
    assert check.accept(receipt(), 10.05)
    assert check.observe(10.06, sample(2, 101, 10.06)) == 'waiting'
    assert check.observe(10.07, sample(3, 102, 10.07)) == 'confirmed'


def test_repeat_can_confirm_without_extending_stop_deadline():
    check = guard()
    assert check.register(10, 10.)
    assert check.accept(receipt(), 10.01)
    assert check.observe(10.02, sample(1, 102, 10.02)) == 'waiting'
    assert check.register(11, 10.03)
    assert check.accept(receipt(request=11, wire=103), 10.04)
    assert check.observe(10.05, sample(2, 103, 10.05)) == 'waiting'
    assert check.observe(10.06, sample(3, 104, 10.06)) == 'confirmed'
    check = guard()
    assert check.register(10, 10.)
    assert check.accept(receipt(), 10.01)
    assert check.register(11, 11.99)
    assert check.accept(receipt(request=11, wire=103), 11.99)
    assert check.observe(12., None) == 'timeout'


def test_duplicate_receipt_is_idempotent_but_conflicting_wire_is_failure():
    check = guard()
    assert check.register(10, 10.)
    assert check.accept(receipt(), 10.01)
    assert check.accept(receipt(), 10.02)
    assert not check.accept(receipt(wire=102), 10.03)
    assert check.observe(10.04, sample(1, 101, 10.04)) == 'invalid_stop_receipt'


def test_late_receipt_after_a_new_stop_request_is_not_current():
    first = guard()
    assert first.register(10, 10.)
    second = guard(started_at=11., baseline_command_sequence=105)
    assert second.register(11, 11.)
    assert not second.accept(receipt(request=10, wire=101), 11.01)
    assert second.observe(11.02, sample(1, 101, 11.02)) == 'waiting'
    assert second.accept(receipt(request=11, wire=106), 11.03)
    assert second.observe(11.04, sample(2, 106, 11.04)) == 'waiting'
    assert second.observe(11.05, sample(3, 107, 11.05)) == 'confirmed'


def test_invalid_publisher_or_non_monotonic_requests_rejected():
    with pytest.raises(ValueError):
        guard(publisher_gid=b'not-a-gid')
    check = guard()
    assert check.register(10, 10.)
    assert not check.register(10, 10.01)
    assert not check.register(9, 10.02)


def test_boolean_request_identifier_is_not_a_valid_correlated_receipt():
    check = guard()
    assert check.register(1, 10.)
    assert not check.accept(receipt(request=True), 10.01)
    assert check.observe(10.02, sample(1, 101, 10.02)) == 'waiting'
