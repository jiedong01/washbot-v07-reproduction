"""Independent regression tests for MCU RC1 reviewed edge conditions."""
import math
import struct
import pytest
from test_protocol6_rc1_peer import (BOOT, HOST, ack, control, events, first_link,
    frame, new_peer, open_peer, parse, response, send)


@pytest.mark.parametrize('name', ['odom_epoch', 'imu_epoch'])
def test_stop_epoch_change_never_uses_old_transaction_evidence(name):
    p = new_peer()
    open_peer(p)
    send(p, control(5, 101), 100)
    p.advance(180)
    assert p.stop_pending and p.stop_pending.observations
    setattr(p, name, getattr(p, name) + 1)
    observed = []
    for now in range(200, 1651, 50):
        if now == 850:
            send(p, control(7, 102), now)
        observed += events(p.advance(now))
    assert not any(e[3] == 101 and e[7] == 5 for e in observed)
    assert any(e[3] == 101 and e[7] == 6 for e in observed)


def test_stop_invalid_window_requires_full_new_valid_window():
    p = new_peer()
    open_peer(p)
    send(p, control(5, 101), 100)
    p.advance(180)
    assert p.stop_pending and p.stop_pending.observations
    p.faults.block_stop_evidence = True
    p.advance(200)
    assert p.stop_pending and not p.stop_pending.observations
    p.faults.block_stop_evidence = False
    observed = events(p.advance(260))
    assert not any(e[7] == 5 for e in observed)
    observed += events(p.advance(340))
    assert any(e[3] == 101 and e[7] == 5 for e in observed)


def test_motor_disabled_prevents_driven_motion_and_reached():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1,
                    target=200, valid=300, time_ref=100), 100)
    p.advance(200)
    p.faults.motor_enabled = False
    observed = []
    req = 102
    for now in range(300, 3001, 100):
        observed += events(p.advance(now))
        send(p, control(7, req), now); req += 1
        send(p, control(4, req, action=1, valid=300, time_ref=now), now); req += 1
    assert abs(p.vx_mm_s) < .001
    assert p.progress < 30
    assert not any(e[7] == 1 for e in observed)
    p.advance(3300)
    assert p.action.phase == 'terminal' and not p.motion_authorized
    p.faults.motor_enabled = True
    before = p.progress
    p.advance(3500)
    assert p.progress == before and not p.motion_authorized


def spray(mask, req, *, height=0, pitch=0, water=0, foam=0):
    return frame(0x15, struct.pack('<QII4BHh', BOOT, 1, req, mask,
                                   water, foam, 0, height, pitch))


@pytest.mark.parametrize('mask,value', [(1, 400), (2, 900)])
def test_spray_axis_target_is_not_measured_feedback(mask, value):
    p = new_peer()
    open_peer(p)
    command = spray(mask, 1, height=value if mask == 1 else 0,
                    pitch=value if mask == 2 else 0)
    assert response(send(p, command, 100)[0])[6] == 0
    packets = p.advance(150)
    state = next(payload for typ, _, payload in map(parse, packets) if typ == 0x15)
    assert struct.unpack_from('<Hh', state, 20) == (42, 0)
    assert state[28] & mask == 0
    assert (p.height_target if mask == 1 else p.pitch_target) == value


@pytest.mark.parametrize('mask', [1, 2])
@pytest.mark.parametrize('fault,expected', [('available', 8), ('ready', 2), ('fault', 4)])
def test_axis_unavailability_readiness_and_fault_are_independent(mask, fault, expected):
    p = new_peer()
    open_peer(p)
    setattr(p.faults, ('height_' if mask == 1 else 'pitch_') + fault,
            fault == 'fault')
    command = spray(mask, 1, height=100 if mask == 1 else 0,
                    pitch=100 if mask == 2 else 0)
    reply = send(p, command, 100)
    assert response(reply[0])[6] == expected
    payload = next(data for typ, _, data in map(parse, p.advance(150)) if typ == 0x15)
    if fault == 'available':
        assert payload[26] & mask == 0 and payload[27] & mask == 0
    elif fault == 'fault':
        assert payload[29] == 1


def test_evicted_stop_replay_does_not_interrupt_new_action_and_then_is_stale():
    p = new_peer()
    open_peer(p)
    old_stop = control(5, 101)
    assert response(send(p, old_stop, 100)[0])[6] == 0
    ev = [e for e in events(p.advance(300)) if e[3] == 101 and e[7] == 5]
    assert ev
    for index in range(26):
        now = 310 + 10 * index
        send(p, control(7, 102 + index), now)
    p.advance(600)
    assert response(send(p, control(2, 150, action=1, revision=1,
                                    target=100, valid=300, time_ref=600), 600)[0])[6] == 0
    assert response(send(p, old_stop, 600)[0])[6] == 0
    assert p.motion_authorized and p.action.phase == 'running'
    assert len([e for e in p.events.values() if e.resource == 'stop' and e.request == 101]) == 1
    send(p, ack(ev[0][2]), 600)
    assert response(send(p, old_stop, 600)[0])[6] == 5
    assert p.motion_authorized and p.action.phase == 'running'


@pytest.mark.parametrize('start,turn', [(3130., 100), (-3130., -100)])
def test_imu_yaw_wraps_but_turn_progress_is_continuous(start, turn):
    p = new_peer()
    p.yaw_mrad = p.feedback_yaw_mrad = start
    open_peer(p)
    send(p, control(3, 101, action=1, revision=1, target=turn,
                    valid=300, time_ref=100), 100)
    frames = p.advance(350)
    imus = [struct.unpack_from('<i', payload, 32)[0]
            for typ, _, payload in map(parse, frames) if typ == 0x25]
    assert imus and all(-3142 <= value <= 3142 for value in imus)
    assert any(value < 0 if turn > 0 else value > 0 for value in imus)
    assert p.progress * turn > 0


def test_action_progress_sample_stamp_is_not_relabelled_after_stop():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1,
                    target=200, valid=300, time_ref=100), 100)
    p.advance(180)
    send(p, control(5, 102), 180)
    states = [payload for typ, _, payload in map(parse, p.advance(300)) if typ == 0x26]
    assert states
    values = [(struct.unpack_from('<I', s, 16)[0],
               struct.unpack_from('<i', s, 36)[0]) for s in states if s[49] & 8]
    assert values and len(set(values)) == 1
    assert values[0][0] <= 180


def document_vectors():
    from pathlib import Path
    import re
    doc = (Path(__file__).resolve().parents[3] / 'protocol6.md').read_text(encoding='utf8')
    return [bytes.fromhex(line) for line in
            re.findall(r'^AA 55 06 (?:[0-9A-F]{2} ?)+$', doc, re.MULTILINE)]


def test_all_document_vectors_verify_each_field_semantics():
    rows = document_vectors()
    assert len(rows) == 18
    f_control = '<QIIIIiHBBI'
    f_resp = '<QIIHBBBBH'
    f_event = '<QIIIIIIBBH'
    formats = [
        '<QIIIBBBB', f_control, f_control, f_control, f_control, f_control,
        f_resp, f_event, f_resp, f_event, '<QIIiiihhHH',
        '<QIIIIiiiiiiiiiBBH', '<QIIB3s', '<QIIIIhBBBBH',
        '<QII4BHh', '<QIIIHhBBBBBBBB', f_control,
        '<QIIIIIIiiIHHBBII',
    ]
    expected = [
        (BOOT,123400,0,0,1,7,0,0),
        (BOOT,1,100,0,0,0,0,1,0,0),
        (BOOT,1,101,10,1,1000,200,2,0,123400),
        (BOOT,1,102,10,0,0,200,4,0,123400),
        (BOOT,1,103,0,0,0,0,5,0,0),
        (BOOT,1,104,11,1,-349,200,3,0,123400),
        (BOOT,1,101,2,0x20,2,0,0,0),
        (BOOT,1,501,101,10,1,123456,1,0,0),
        (BOOT,1,501,1,0x22,0,0,0,0),
        (BOOT,1,502,103,0,0,123500,5,0,0),
        (BOOT,123400,1,1000,-50,250,50,-20,3,0),
        (BOOT,123400,123395,123396,123397,0,0,-500,0,0,10,0,0,9807,0x4f,3,1),
        (BOOT,1,201,2,b'\x00\x00\x00'),
        (BOOT,123500,1,201,123499,1200,2,2,2,7,0),
        (BOOT,1,301,4,1,0,0,0,0),
        (BOOT,123600,1,301,500,0,1,0,13,13,1,0,2,0),
        (BOOT,1,105,0,0,0,0,7,0,0),
        (BOOT,1,123500,123480,10,1,101,1000,650,1,1,80,2,0x59,0,0),
    ]
    for index, (raw, fmt, wanted) in enumerate(zip(rows, formats, expected), 1):
        kind, seq, payload = parse(raw)
        assert struct.unpack(fmt, payload) == wanted, (index, hex(kind), seq)


def test_wrong_direction_and_version_with_valid_independent_crc():
    from test_protocol6_rc1_peer import gold_crc
    p = new_peer()
    first_link(p)
    raw = bytearray(control(1, 100))
    raw[2] = 5
    raw[-2:] = struct.pack('<H', gold_crc(raw[:-2]))
    assert send(p, bytes(raw), 100) == []
    wrong_direction = next(x for x in document_vectors() if x[3] == 0x23)
    assert send(p, wrong_direction, 100) == []
    assert not p.active


@pytest.mark.parametrize('kind,offset,base', [
    (0x20,31,'control'), (0x21,21,'ack'), (0x21,22,'ack'),
    (0x15,19,'spray'), (0x16,17,'camera'), (0x16,18,'camera'), (0x16,19,'camera'),
])
def test_host_reserved_fields_are_silently_rejected(kind, offset, base):
    p = new_peer()
    open_peer(p)
    raw = {'control':control(1,101), 'ack':ack(1), 'spray':spray(4,1,water=1),
           'camera':frame(0x16,struct.pack('<QIIB3x', BOOT,1,1,2))}[base]
    payload = bytearray(raw[8:-2])
    payload[offset] |= 1
    assert send(p, frame(kind, bytes(payload)), 100) == []


@pytest.mark.parametrize('index,offset,bit', [
    (6,21,1), (6,22,1), (7,34,1), (0,23,1), (10,34,1),
    (11,60,0x80), (13,30,1), (15,31,1), (17,49,0x80),
])
def test_mcu_reserved_fields_fail_rc1_payload_validation(index, offset, bit):
    from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import validate_mcu_payload
    raw = document_vectors()[index]
    typ, _, payload = parse(raw)
    assert validate_mcu_payload(typ, payload)
    altered = bytearray(payload)
    altered[offset] |= bit
    # Rebuild independent checksum: this must fail the payload contract, not CRC.
    mutated = frame(typ, altered)
    _, _, checked = parse(mutated)
    assert not validate_mcu_payload(typ, checked)


@pytest.mark.parametrize('age,expected', [(500,0), (501,5)])
def test_link_time_reference_500ms_boundary(age, expected):
    p = new_peer()
    open_peer(p)
    now = 100 + age
    p.advance(now)
    reply = send(p, control(2,101,action=1,revision=1,target=100,
                            valid=200,time_ref=100), now)
    assert response(reply[0])[6] == expected


@pytest.mark.parametrize('valid,expected', [(49,1),(50,0),(300,0),(301,1)])
def test_goal_validity_50_300ms_boundaries(valid, expected):
    p = new_peer()
    open_peer(p)
    reply = send(p, control(2,101,action=1,revision=1,target=100,
                            valid=valid,time_ref=100), 100)
    assert response(reply[0])[6] == expected


def test_repeated_lease_alone_cannot_replace_session_heartbeat():
    p = new_peer()
    open_peer(p)
    send(p, control(2,101,action=1,revision=1,target=300,
                    valid=300,time_ref=100), 100)
    for now in range(200, 1101, 100):
        p.advance(now)
        send(p, control(4,102 + (now-200)//100,action=1,valid=300,
                        time_ref=now), now)
    assert not p.active and not p.motion_authorized


@pytest.mark.parametrize('mask', [1,2,4,8])
def test_four_spray_individual_masks(mask):
    p = new_peer()
    open_peer(p)
    command = spray(mask,1,height=100 if mask == 1 else 0,
                    pitch=100 if mask == 2 else 0,water=int(mask == 4),
                    foam=int(mask == 8))
    assert response(send(p,command,100)[0])[6] == 0
    state = next(s for typ,_,s in map(parse,p.advance(150)) if typ == 0x15)
    assert state[24:26] == bytes([int(mask == 4), int(mask == 8)])
    if mask in (1,2):
        assert state[28] & mask == 0


def test_spray_combination_independent_crc_is_silent():
    p = new_peer()
    open_peer(p)
    assert send(p, spray(3,1,height=100,pitch=100), 100) == []


def test_motor_disabled_can_publish_reached_on_external_coasting_feedback():
    p = new_peer()
    open_peer(p)
    send(p,control(2,101,action=1,revision=1,target=100,valid=300,time_ref=100),100)
    # An external push at 0.1 m/s yields continuous samples far below the
    # MCU's 3 m/s limit while native motor output is disabled.
    p.faults.motor_enabled = False
    req, observed, previous = 102, [], p.travel_mm
    for step in range(1, 71):
        now = 100 + step * 20
        if step <= 50:
            p.vx_mm_s = 100.0
        observed += events(p.advance(now))
        assert abs(p.travel_mm - previous) <= 60.0  # 3 m/s * 20 ms
        previous = p.travel_mm
        if step % 5 == 0:
            send(p,control(7,req),now); req += 1
            send(p,control(4,req,action=1,valid=300,time_ref=now),now); req += 1
    assert 90.0 <= p.progress <= 110.0
    assert any(e[7] == 1 for e in observed)


def test_reenable_with_valid_same_epoch_and_live_lease_allows_native_output():
    # This is MCU behavior under unchanged valid facts, not a host restart policy.
    p = new_peer()
    open_peer(p)
    send(p,control(2,101,action=1,revision=1,target=300,valid=300,time_ref=100),100)
    p.advance(200)
    p.faults.motor_enabled = False
    send(p,control(4,102,action=1,valid=300,time_ref=200),200)
    p.advance(300)
    assert abs(p.vx_mm_s) < .001
    send(p,control(4,103,action=1,valid=300,time_ref=300),300)
    p.faults.motor_enabled = True
    p.advance(400)
    assert p.motion_authorized and p.vx_mm_s > 0


def test_motor_disable_is_not_itself_a_wire_reported_link_block():
    # P6Runtime send_link uses safety_ready, outputs-enabled and STOP interlock;
    # it does not put motor_enabled in LINK_STATE. Physical outputs are separate.
    p = new_peer()
    open_peer(p)
    p.faults.motor_enabled = False
    links = [payload for typ,_,payload in map(parse,p.advance(200)) if typ == 0x23]
    assert links and (links[-1][21] & 8) == 0


def test_open_may_accept_disabled_motor_when_reference_already_established():
    # OPEN checks the readiness facts; a previously valid source can remain valid
    # after motor disable. New GOAL authorization still checks motor_enabled.
    p = new_peer()
    first_link(p)
    p.faults.motor_enabled = False
    assert response(send(p,control(1,100),100)[0])[6] == 0
    goal = send(p,control(2,101,action=1,revision=1,target=100,
                          valid=200,time_ref=100),100)
    assert response(goal[0])[6] == 6
