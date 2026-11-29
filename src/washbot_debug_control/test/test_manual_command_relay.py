import pytest

from washbot_debug_control.manual_command_relay import ManualCommandRelay
from washbot_debug_control.manual_heading_inputs import HEADING, STOP, ManualDecision
from washbot_debug_control.manual_stop_confirmation import BaseStopSample
from washbot_debug_control.manual_stop_receipt import StopReceipt

IDENTITY = (7, 42, 9)
GID = bytes(range(24))


def relay():
    return ManualCommandRelay(identity=IDENTITY, publisher_gid=GID, valid_ms=200,
                              stop_timeout_s=2., feedback_timeout_s=.2,
                              required_frames=2, linear_threshold_mm_s=20,
                              angular_threshold_mrad_s=30)


def stop(epoch):
    return ManualDecision(STOP, 0., None, 'stopping', epoch)


def heading(epoch):
    return ManualDecision(HEADING, .05, 1., 'active', epoch)


def sample(frame, echo, now):
    return BaseStopSample(IDENTITY, frame, echo, 0, 0, 0, now)


def test_stop_needs_own_driver_receipt_and_fresh_feedback():
    sender, sent = relay(), []
    sender.publish(stop(1), baseline_wire_sequence=100, now=10., sink=sent.append)
    first = sent[-1]
    assert (first.mode, first.vx, first.heading, first.identity) == (STOP, 0., 0., IDENTITY)
    assert sender.observe(10.01, sample(1, 101, 10.01)) == 'waiting'
    assert sender.stopped_epoch is None
    assert sender.accept(StopReceipt(IDENTITY, first.sequence, 101, GID), 10.02)
    assert sender.observe(10.03, sample(2, 101, 10.03)) == 'waiting'
    assert sender.observe(10.04, sample(3, 102, 10.04)) == 'confirmed'
    assert sender.stopped_epoch == 1


def test_old_receipt_cannot_confirm_later_stop_epoch():
    sender, sent = relay(), []
    sender.publish(stop(1), baseline_wire_sequence=100, now=10., sink=sent.append)
    old = sent[-1]
    sender.publish(heading(1), baseline_wire_sequence=100, now=10.01, sink=sent.append)
    sender.publish(stop(2), baseline_wire_sequence=105, now=10.02, sink=sent.append)
    current = sent[-1]
    assert current.sequence > old.sequence
    assert not sender.accept(StopReceipt(IDENTITY, old.sequence, 101, GID), 10.03)
    assert sender.observe(10.04, sample(1, 101, 10.04)) == 'waiting'
    assert sender.accept(StopReceipt(IDENTITY, current.sequence, 106, GID), 10.05)
    assert sender.observe(10.06, sample(2, 106, 10.06)) == 'waiting'
    assert sender.observe(10.07, sample(3, 107, 10.07)) == 'confirmed'
    assert sender.stopped_epoch == 2


def test_heading_zero_is_an_active_command_and_failures_latch():
    sender, sent = relay(), []
    zero = ManualDecision(HEADING, 0., 0., 'active', 0)
    sender.publish(zero, baseline_wire_sequence=100, now=10., sink=sent.append)
    assert sent[-1].mode == HEADING and sent[-1].heading == 0.
    def broken(_):
        raise RuntimeError('sink closed')
    with pytest.raises(RuntimeError):
        sender.publish(stop(1), baseline_wire_sequence=100, now=10.01, sink=broken)
    with pytest.raises(RuntimeError):
        sender.publish(heading(1), baseline_wire_sequence=100, now=10.02, sink=sent.append)


def test_emergency_stop_is_attempted_after_relay_failure_without_rearming():
    sender, sent = relay(), []
    sender.publish(heading(0), baseline_wire_sequence=100, now=10., sink=sent.append)
    with pytest.raises(ValueError):
        sender.publish(heading(-1), baseline_wire_sequence=100, now=10.01, sink=sent.append)
    sender.publish_emergency_stop(now=10.02, sink=sent.append)
    assert sent[-1].mode == STOP and sent[-1].vx == sent[-1].heading == 0.
    assert sent[-1].identity == IDENTITY and sent[-1].sequence == 2
    assert sender.stopped_epoch is None
    with pytest.raises(RuntimeError):
        sender.publish(heading(1), baseline_wire_sequence=100, now=10.03, sink=sent.append)
