"""Time ordering and feedback trace checks against MCU RC1 source."""
import struct

from test_protocol6_rc1_peer import (control, events, new_peer, open_peer, parse,
                                     response, send)
from test_protocol6_rc1_review import spray


def test_reach_and_lease_expire_same_tick_lease_wins():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1, target=1,
                    valid=220, time_ref=100), 100)
    found = events(p.advance(320))
    assert any(e[7] == 3 and e[8] == 3 for e in found)
    assert not any(e[7] == 1 for e in found)


def test_reach_and_heartbeat_expire_same_tick_heartbeat_wins():
    p = new_peer()
    open_peer(p)
    p.advance(880)
    send(p, control(2, 101, action=1, revision=1, target=1,
                    valid=300, time_ref=800), 880)
    found = events(p.advance(1100))
    assert not p.active
    assert any(e[7] == 3 and e[8] == 4 for e in found)
    assert not any(e[7] == 1 for e in found)


def test_reach_before_lease_expiration_is_not_suppressed():
    p = new_peer()
    open_peer(p)
    send(p, control(2,101,action=1,revision=1,target=1,
                    valid=300,time_ref=100),100)
    found = events(p.advance(320))
    assert any(e[7] == 1 for e in found)


def test_new_goal_uses_actual_last_feedback_time_for_initial_progress():
    p = new_peer()
    open_peer(p)
    p.faults.freeze_feedback = True
    reply = send(p, control(2,101,action=1,revision=1,target=100,
                             valid=300,time_ref=100),150)
    assert response(reply[0])[6] == 0
    p.advance(170)
    p._action_state(170)
    states = [payload for typ,_,payload in map(parse,p.advance(170)) if typ == 0x26]
    assert states and states[-1][49] & 8
    assert struct.unpack_from('<I',states[-1],16)[0] == 100


def test_same_tick_axis_fault_invalidates_session_before_spray():
    for mask in (4,8):
        p = new_peer()
        open_peer(p)
        p.faults.height_fault = True
        result = send(p,spray(mask,1,water=int(mask == 4),foam=int(mask == 8)),100)
        assert response(result[0])[6] == 4
        assert not p.active and (p.water,p.foam) == (0,0)


def test_tolerance_oscillation_above_stopped_threshold_then_reaches():
    p = new_peer()
    open_peer(p)
    send(p, control(2,101,action=1,revision=1,target=1,valid=300,time_ref=100),100)
    p.faults.motor_enabled = False
    req = 102
    observed = []
    previous_travel = p.travel_mm
    for step in range(1,181):
        now = 100 + step*20
        p.vx_mm_s = 50.0 if step % 2 else -50.0
        observed += events(p.advance(now))
        assert abs(p.travel_mm-previous_travel) <= 60.0  # 3 m/s * 20 ms
        previous_travel = p.travel_mm
        if step % 5 == 0:
            send(p,control(7,req),now); req += 1
            send(p,control(4,req,action=1,valid=300,time_ref=now),now); req += 1
        if p.action.phase != 'running':
            break
    assert now == 3700 and p.action.phase == 'running'
    assert not any(e[7] == 3 for e in observed)
    for now in range(3720,4141,20):
        observed += events(p.advance(now))
        if now % 100 == 0:
            send(p,control(7,req),now); req += 1
            send(p,control(4,req,action=1,valid=300,time_ref=now),now); req += 1
    assert any(e[7] == 1 for e in observed)


def test_reach_and_120s_action_timeout_same_tick_timeout_wins():
    p = new_peer()
    open_peer(p)
    send(p,control(2,101,action=1,revision=1,target=1,valid=300,time_ref=100),100)
    p.faults.stall_motion = True
    req, rev = 102, 1
    observed = []
    last_position = 0.0
    for step in range(1,6001):
        now = 100 + step*20
        # A bounded external motion signal, 0.82 mm max per 20ms, keeps
        # fresh motion inside tolerance and non-stopped until final 200ms.
        p.travel_mm += 0.02
        p.x_mm += 0.02
        p.vx_mm_s = (50.0 if step % 2 else -50.0) if step <= 5989 else 0.0
        observed += events(p.advance(now))
        assert abs(p.travel_mm-last_position) <= 60.0
        last_position = p.travel_mm
        if p.action.phase != 'running':
            break
        if step % 5 == 0 and step < 6000:
            send(p,control(7,req),now); req += 1
            send(p,control(4,req,action=1,valid=300,time_ref=now),now); req += 1
        if step % 50 == 0 and step < 6000:
            rev += 1
            target = 1 + step//50
            result = send(p,control(2,req,action=1,revision=rev,target=target,
                                     valid=300,time_ref=now),now)
            assert response(result[0])[6] == 0
            req += 1
    assert now == 120100
    assert any(e[7] == 3 and e[8] == 4 for e in observed)
    assert not any(e[7] == 1 for e in observed)
