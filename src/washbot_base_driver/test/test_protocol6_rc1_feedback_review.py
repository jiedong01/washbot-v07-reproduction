"""Feedback safety regressions independently grounded in RC1 limits."""
import pytest

from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer
from test_protocol6_rc1_peer import (BOOT, HOST, MCU, control, events, first_link,
                                     new_peer, open_peer, response, send)


def running(kind, target):
    p = new_peer()
    open_peer(p)
    reply = send(p,control(kind,101,action=1,revision=1,target=target,
                            valid=300,time_ref=100),100)
    assert response(reply[0])[6] == 0
    p.faults.motor_enabled = False
    return p


@pytest.mark.parametrize('kind,limit', [(2,60.0),(3,240.0)])
@pytest.mark.parametrize('sign', [-1,1])
@pytest.mark.parametrize('offset,failed', [(-.01,False),(0.0,False),(.01,True)])
def test_signed_feedback_step_at_speed_limit(kind, limit, sign, offset, failed):
    p = running(kind, sign*500)
    position = sign*(limit+offset)
    if kind == 2:
        p.travel_mm = p.x_mm = position
    else:
        p.yaw_mrad = position
    observed = events(p.advance(120))
    assert (p.action.phase == 'terminal') == failed
    assert p.motion_authorized != failed
    assert any(e[7] == 3 and e[8] == 4 for e in observed) == failed
    assert not any(e[7] == 1 for e in observed)


@pytest.mark.parametrize('kind', [2,3])
@pytest.mark.parametrize('sign', [-1,1])
@pytest.mark.parametrize('offset,failed', [(0.0,False),(.01,True)])
def test_signed_overshoot_10_unit_boundary(kind, sign, offset, failed):
    p = running(kind, sign*20)
    position = sign*(30.0+offset)
    if kind == 2:
        p.travel_mm = p.x_mm = position
    else:
        p.yaw_mrad = position
    observed = events(p.advance(120))
    assert (p.action.phase == 'terminal') == failed
    assert p.motion_authorized != failed
    assert any(e[7] == 3 and e[8] == 4 for e in observed) == failed


def test_duplicate_feedback_sample_cannot_advance_settling():
    p = running(2,1)
    p.advance(120)
    first_progress, first_ms, first_stable = p.progress, p.action.progress_ms, p.action.stable_since
    p.faults.freeze_feedback = True
    p.advance(200)
    p._update_action_feedback(200)
    assert (p.progress,p.action.progress_ms,p.action.stable_since) == (
        first_progress,first_ms,first_stable)
    assert p.action.phase == 'running'


def test_speed_bound_uses_sample_timestamps_not_processing_timestamp():
    p = running(2,500)
    p.advance(120)
    p.faults.freeze_feedback = True
    p.advance(200)
    # Sample at 160 is processed at 200: dt from prior sample 120 is 40ms,
    # so 150mm exceeds 120mm although 200-120ms would incorrectly allow 240mm.
    p.feedback_travel_mm = 150.0
    p.last_feedback = 160
    p._update_action_feedback(200)
    assert p.action.phase == 'terminal' and not p.motion_authorized
    assert any(e.kind == 3 and e.reason == 4 for e in p.events.values())


@pytest.mark.parametrize('gap,failed', [(200,False),(201,True)])
def test_feedback_sample_gap_boundary(gap,failed):
    p = running(2,500)
    p.feedback_travel_mm = 30.0
    p.last_feedback = 100 + gap
    # Exercise the relative-motion sample handler at this fresh sample;
    # its previous accepted feedback was stamped 100.
    p._update_action_feedback(100+gap)
    assert (p.action.phase == 'terminal') == failed
    assert p.motion_authorized != failed


@pytest.mark.parametrize('kind', [2,3])
def test_feedback_sample_dt_survives_uint32_clock_wrap(kind):
    start = (1 << 32) - 150
    p = P6Peer(boot_id=BOOT,mcu_addr=MCU,host_addr=HOST,initial_ms=start)
    stamp = first_link(p,start+100)
    assert response(send(p,control(1,100),start+100)[0])[6] == 0
    assert response(send(p,control(kind,101,action=1,revision=1,target=500,
                                    valid=300,time_ref=stamp),start+100)[0])[6] == 0
    p.faults.motor_enabled = False
    for i in range(1,4):
        if kind == 2:
            p.travel_mm = p.x_mm = i*30.0
        else:
            p.yaw_mrad = i*30.0
        observed = events(p.advance(start+100+i*20))
        assert not any(e[7] == 3 for e in observed)
    assert p.action.phase == 'running' and p.progress == pytest.approx(90)
    assert p._stamp(p.action.progress_ms) == 10


@pytest.mark.parametrize('name,maximum', [('action_slots',8),('stop_slots',2)])
@pytest.mark.parametrize('value', [-1,1.5,True])
def test_event_capacity_rejects_invalid_types_and_negative(name, maximum, value):
    p = new_peer()
    setattr(p.faults,name,value)
    with pytest.raises(ValueError):
        p._reserve('action' if name == 'action_slots' else 'stop')


@pytest.mark.parametrize('name,maximum', [('action_slots',8),('stop_slots',2)])
def test_event_capacity_rejects_more_than_hardware(name, maximum):
    p = new_peer()
    setattr(p.faults,name,maximum+1)
    with pytest.raises(ValueError):
        p._reserve('action' if name == 'action_slots' else 'stop')


@pytest.mark.parametrize('name,maximum', [('action_slots',8),('stop_slots',2)])
def test_event_capacity_can_be_lowered_but_never_exceeded(name, maximum):
    p = new_peer()
    setattr(p.faults,name,1)
    resource = 'action' if name == 'action_slots' else 'stop'
    assert p._reserve(resource)
    assert not p._reserve(resource)


def test_failure_progress_uses_mcu_order_and_retains_prior_sample_stamp():
    p = running(2,100)
    p.travel_mm = p.x_mm = 100.0
    observed = events(p.advance(120))
    assert p.action.phase == 'terminal' and p.progress == 100.0
    # RC1 computes progress before the jump check but updates sample_ms only
    # after all checks pass. This snapshot must not be used as fresh progress.
    assert p.action.progress_ms == 100
    assert any(e[7] == 3 and e[8] == 4 for e in observed)


def test_older_out_of_order_sample_fails_as_uint32_gap():
    p = running(2,500)
    p.advance(180)
    p.last_feedback = 160
    p._update_action_feedback(180)
    assert p.action.phase == 'terminal' and not p.motion_authorized
    assert any(e.kind == 3 and e.reason == 4 for e in p.events.values())


@pytest.mark.parametrize('name,maximum', [('action_slots',8),('stop_slots',2)])
def test_event_hard_capacity(name, maximum):
    p = new_peer()
    resource = 'action' if name == 'action_slots' else 'stop'
    assert getattr(p.faults,name) == maximum
    for _ in range(maximum):
        assert p._reserve(resource)
    assert p._reserve(resource) == 0
