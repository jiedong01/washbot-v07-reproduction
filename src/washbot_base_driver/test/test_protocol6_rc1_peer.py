"""Contract tests use independent struct layouts and documented golden frames."""
from pathlib import Path
import re
import struct

import pytest

from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, crc16, decode_frame

BOOT = 0x0102030405060708
HOST = ('127.0.0.1', 22001)
MCU = ('127.0.0.2', 22001)


def gold_crc(data):
    # Independent test oracle; fixed documented golden bytes also exercise this.
    value = 0xffff
    for octet in data:
        value ^= octet
        for _ in range(8):
            value = (value >> 1) ^ (0xa001 if value & 1 else 0)
    return value


def frame(kind, payload, seq=1):
    header = b'\xaa\x55\x06' + bytes([kind]) + struct.pack('<HH', seq, len(payload))
    raw = header + payload
    return raw + struct.pack('<H', gold_crc(raw))


def control(op, req, *, session=1, action=0, revision=0, target=0, valid=0, time_ref=0, seq=1, flags=0, boot=BOOT):
    payload = struct.pack('<QIIIIiHBBI', boot, session, req, action, revision,
                          target, valid, op, flags, time_ref)
    return frame(0x20, payload, seq)


def ack(event_id, *, session=1, seq=1, boot=BOOT):
    return frame(0x21, struct.pack('<QIIHBBBBH', boot, session, event_id, 1, 0x22, 0, 0, 0, 0), seq)


def parse(raw):
    assert raw[:3] == b'\xaa\x55\x06'
    typ = raw[3]
    seq, size = struct.unpack_from('<HH', raw, 4)
    assert len(raw) == size + 10
    assert struct.unpack_from('<H', raw, len(raw)-2)[0] == gold_crc(raw[:-2])
    return typ, seq, raw[8:-2]


def response(raw):
    typ, _, payload = parse(raw)
    assert typ == 0x21
    return struct.unpack('<QIIHBBBBH', payload)


def events(raws):
    return [struct.unpack('<QIIIIIIBBH', payload)
            for typ, _, payload in map(parse, raws) if typ == 0x22]


def first_link(peer, now=100):
    links = [struct.unpack('<QIIIBBBB', payload)
             for typ, _, payload in map(parse, peer.advance(now)) if typ == 0x23]
    assert links
    return links[-1][1]


def new_peer():
    return P6Peer(boot_id=BOOT, mcu_addr=MCU, host_addr=HOST)


def send(peer, raw, now):
    return peer.receive(raw, HOST, now)


def open_peer(peer):
    first_link(peer)
    replies = send(peer, control(1, 100), 100)
    assert len(replies) == 1
    assert response(replies[0])[6] == 0


def test_crc_standard_and_document_open_golden():
    golden = bytes.fromhex(
        'AA 55 06 20 01 00 24 00 08 07 06 05 04 03 02 01'
        ' 01 00 00 00 64 00 00 00 00 00 00 00 00 00 00 00'
        ' 00 00 00 00 00 00 01 00 00 00 00 00 99 BB')
    assert gold_crc(b'123456789') == 0x4b37
    assert crc16(b'123456789') == 0x4b37
    assert gold_crc(golden[:-2]) == 0xbb99
    kind, seq, payload = decode_frame(golden, 'host')
    assert (kind, seq, len(payload)) == (0x20, 1, 36)


def test_all_18_document_golden_frame_lengths_and_crc():
    doc = (Path(__file__).resolve().parents[3] / 'protocol6.md').read_text(encoding='utf-8')
    lines = re.findall(r'^AA 55 06 (?:[0-9A-F]{2} ?)+$', doc, re.MULTILINE)
    assert len(lines) == 18
    expected = {0x15: {24, 32}, 0x16: {20, 32}, 0x20: {36}, 0x21: {24},
                0x22: {36}, 0x23: {24}, 0x24: {36}, 0x25: {64}, 0x26: {58}}
    for line in lines:
        raw = bytes.fromhex(line)
        assert struct.unpack_from('<H', raw, len(raw)-2)[0] == gold_crc(raw[:-2])
        typ, _, payload = parse(raw)
        assert len(payload) in expected[typ]
        direction = 'host' if typ == 0x20 or (typ in (0x15, 0x16) and len(payload) in (20, 24)) else 'mcu'
        if typ == 0x21 and payload[18] == 0x22:
            direction = 'host'
        assert decode_frame(raw, direction)[0] == typ


def test_bad_crc_length_version_reserved_and_source_do_not_reply_or_open():
    p = new_peer()
    first_link(p)
    raw = control(1, 100)
    corrupt = raw[:-1] + bytes([raw[-1] ^ 0x80])
    assert p.receive(corrupt, HOST, 100) == []
    assert p.receive(raw[:-1], HOST, 100) == []
    assert p.receive(raw + b'\x00', HOST, 100) == []
    assert p.receive(bytes([raw[0], raw[1], 1]) + raw[3:], HOST, 100) == []
    assert p.receive(control(1, 100, flags=1), HOST, 100) == []
    assert p.receive(raw, ('127.0.0.1', 22002), 100) == []
    assert p.receive(raw, ('192.168.10.2', 22001), 100) == []
    assert not p.active


def test_open_rejection_replay_is_cached_and_fresh_request_reevaluates():
    p = new_peer()
    first_link(p)
    p.faults.resources_ready = False
    original = control(1, 100)
    assert response(send(p, original, 100)[0])[6] == 3  # BUSY
    p.faults.resources_ready = True
    assert response(send(p, original, 110)[0])[6] == 3
    assert not p.active
    assert response(send(p, control(1, 101), 120)[0])[6] == 0
    assert p.active and p.session_highwater == 1
    # Same accepted request ID with different body is not executed.
    assert response(send(p, control(1, 101, session=2), 120)[0])[6] == 3


def test_initial_lead_limit_and_noninstant_motion_feedback():
    p = new_peer()
    open_peer(p)
    assert response(send(p, control(2, 101, action=10, revision=1,
                                    target=1000, valid=200, time_ref=100), 100)[0])[6] == 6
    assert p.action is None
    assert response(send(p, control(2, 102, action=10, revision=1,
                                    target=100, valid=200, time_ref=100), 100)[0])[6] == 0
    assert p.progress == 0
    p.advance(200)
    assert 0 < p.progress < 100
    assert p.action is not None


def test_stop_is_separate_from_acceptance_and_requires_new_stopped_samples():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=10, revision=1,
                    target=300, valid=300, time_ref=100), 100)
    p.advance(180)
    replies = send(p, control(5, 102), 180)
    assert response(replies[0])[6] == 0
    assert not p.motion_authorized
    assert p.stop_pending is not None
    early = events(p.advance(200))
    assert not any(e[7] == 5 for e in early)  # accepting STOP isn't STOPPED
    later = []
    for now in range(250, 851, 50):
        later.extend(events(p.advance(now)))
    stopped = [e for e in later if e[7] == 5]
    assert stopped and stopped[0][3] == 102 and stopped[0][4:6] == (0, 0)


def test_stop_unconfirmed_on_frozen_feedback_never_becomes_stopped():
    p = new_peer()
    open_peer(p)
    send(p, control(5, 101), 100)
    p.faults.freeze_feedback = True
    found = []
    for now in range(150, 1801, 50):
        if now == 800 and p.active:
            send(p, control(7, 102), now)
        found.extend(events(p.advance(now)))
    assert any(e[7] == 6 and e[3] == 101 for e in found)
    assert not any(e[7] == 5 and e[3] == 101 for e in found)
    assert p.interlocked


def test_lease_expires_without_being_extended_by_heartbeat():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=10, revision=1,
                    target=300, valid=200, time_ref=100), 100)
    assert send(p, control(7, 102), 200) == []
    terminal = events(p.advance(350))
    assert p.active and not p.motion_authorized and p.interlocked
    assert any(e[7] == 3 and e[8] == 3 for e in terminal)
    # A delayed lease cannot restart the expired action.
    assert send(p, control(4, 103, action=10, valid=200, time_ref=100), 350) == []
    assert not p.motion_authorized


def test_events_are_retransmitted_until_matching_ack():
    p = new_peer()
    open_peer(p)
    send(p, control(5, 101), 100)
    found = []
    for now in range(150, 451, 50):
        found.extend(events(p.advance(now)))
    stopped = next(e for e in found if e[7] == 5)
    later = events(p.advance(650))
    assert any(e[2] == stopped[2] and e[3] == 101 for e in later)
    assert send(p, ack(stopped[2], session=2), 650) == []
    assert any(e[2] == stopped[2] for e in events(p.advance(850)))
    assert send(p, ack(stopped[2]), 850) == []
    assert not any(e[2] == stopped[2] for e in events(p.advance(1050)))


def test_spray_combination_mask_is_silently_rejected():
    p = new_peer()
    open_peer(p)
    payload = struct.pack('<QII4B Hh', BOOT, 1, 1, 3, 0, 0, 0, 0, 0)
    assert len(payload) == 24
    assert send(p, frame(0x15, payload), 100) == []


def test_goal_revision_retains_origin_and_rejects_wrong_sign_or_excess_lead():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1, target=200, valid=300, time_ref=100), 100)
    p.advance(200)
    before = p.progress
    assert before > 0
    result = response(send(p, control(2, 102, action=1, revision=2,
                                       target=400, valid=300, time_ref=200), 200)[0])[6]
    assert result == 0 and p.progress == before and p.action.target == 400
    result = response(send(p, control(2, 103, action=1, revision=3,
                                       target=-100, valid=300, time_ref=200), 200)[0])[6]
    assert result == 1 and p.action.target == 400
    result = response(send(p, control(2, 104, action=1, revision=3,
                                       target=900, valid=300, time_ref=200), 200)[0])[6]
    assert result == 6 and p.action.target == 400


def test_stop_busy_or_resource_full_never_invent_a_stop_result():
    p = new_peer()
    open_peer(p)
    assert response(send(p, control(5, 101), 100)[0])[6] == 0
    assert response(send(p, control(5, 102), 100)[0])[6] == 3
    assert p.interlocked and not p.motion_authorized
    found = []
    for now in range(150, 451, 50):
        found.extend(events(p.advance(now)))
    assert any(e[7] == 5 and e[3] == 101 for e in found)
    assert not any(e[3] == 102 for e in found)
    q = new_peer()
    open_peer(q)
    q.faults.stop_slots = 0
    assert response(send(q, control(5, 101), 100)[0])[6] == 10
    assert q.interlocked and q.stop_pending is None
    assert not any(e[3] == 101 for e in events(q.advance(400)))


def test_stalled_motion_fails_after_no_progress_despite_fresh_lease():
    p = new_peer()
    open_peer(p)
    p.faults.stall_motion = True
    send(p, control(2, 101, action=1, revision=1,
                    target=300, valid=300, time_ref=100), 100)
    found = []
    req = 102
    for now in range(200, 3401, 100):
        found.extend(events(p.advance(now)))
        if p.active:
            send(p, control(7, req), now)
            req += 1
            send(p, control(4, req, action=1, valid=300, time_ref=now), now)
            req += 1
    assert any(e[7] == 3 and e[8] == 4 for e in found)
    assert p.active and p.interlocked and not p.motion_authorized


def test_reboot_retires_old_session_and_rejects_old_boot_packets():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=10, revision=1,
                    target=100, valid=300, time_ref=100), 100)
    p.reboot(BOOT + 1)
    assert not p.active and p.action is None and not p.motion_authorized
    result = response(send(p, control(1, 102), 100)[0])
    assert result[0] == BOOT + 1 and result[6] == 4


def test_drop_duplicate_and_delay_can_reproduce_out_of_order_response():
    p = new_peer()
    first_link(p)
    p.faults.drop_next[0x21] = 1
    opening = control(1, 100)
    assert send(p, opening, 100) == [] and p.active
    p.faults.duplicate_next[0x21] = 1
    repeated = send(p, opening, 110)
    assert len(repeated) == 2 and repeated[0] == repeated[1]
    assert response(repeated[0])[6] == 0
    q = new_peer()
    first_link(q)
    q.faults.delay_next_ms[0x21] = 100
    assert send(q, control(1, 100), 100) == []
    goal = send(q, control(2, 101, action=1, revision=1,
                           target=100, valid=300, time_ref=100), 110)
    assert response(goal[0])[2] == 101
    late = [response(raw) for raw in q.advance(200) if parse(raw)[0] == 0x21]
    assert late and late[0][2] == 100


def test_device_type_request_spaces_and_camera_never_claims_ready():
    p = new_peer()
    open_peer(p)
    water = struct.pack('<QII4BHh', BOOT, 1, 1, 4, 1, 0, 0, 0, 0)
    camera = struct.pack('<QIIB3x', BOOT, 1, 1, 2)
    assert response(send(p, frame(0x15, water), 100)[0])[6] == 0
    assert response(send(p, frame(0x16, camera), 100)[0])[6] == 0
    assert p.water == 1 and p.camera_target == 2
    # Keep the simulated session alive while the synthetic 1 s move completes.
    send(p, control(7, 102), 900)
    samples = [payload for typ, _, payload in map(parse, p.advance(1300)) if typ == 0x16]
    assert samples
    assert all(p[27] == 0 and p[28] != 2 and not (p[29] & 2) for p in samples)
    assert any(struct.unpack_from('<h', p, 24)[0] == 350 for p in samples)


def test_nonloopback_endpoints_are_rejected():
    with pytest.raises(ValueError):
        P6Peer(mcu_addr=('192.168.10.5', 20001), host_addr=HOST)
    with pytest.raises(ValueError):
        P6Peer(mcu_addr=MCU, host_addr=('0.0.0.0', 20001))


def test_isolated_udp_server_emits_link_and_accepts_open():
    import socket
    import threading
    import time
    from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import SimulatedMCUServer

    host = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    host.bind(('127.0.0.1', 0))
    host.settimeout(2.0)
    peer = P6Peer(boot_id=BOOT, mcu_addr=('127.0.0.2', 0), host_addr=host.getsockname())
    server = SimulatedMCUServer(peer)
    stop = threading.Event()
    thread = threading.Thread(target=server.run, kwargs={'stop': stop, 'duration_s': 3}, daemon=True)
    thread.start()
    try:
        deadline = time.monotonic() + 2
        link = None
        while time.monotonic() < deadline and link is None:
            raw, source = host.recvfrom(128)
            typ, _, payload = parse(raw)
            if typ == 0x23:
                link = struct.unpack('<QIIIBBBB', payload)
                assert source == peer.mcu_addr
        assert link and link[0] == BOOT
        host.sendto(control(1, 100), peer.mcu_addr)
        reply = None
        while time.monotonic() < deadline and reply is None:
            raw, source = host.recvfrom(128)
            typ, _, _ = parse(raw)
            if typ == 0x21:
                reply = response(raw)
        assert reply and reply[2] == 100 and reply[6] == 0
    finally:
        stop.set()
        thread.join(2)
        server.close()
        host.close()
    assert not thread.is_alive()


def test_stale_or_unissued_link_time_ref_cannot_authorize_goal():
    p = new_peer()
    open_peer(p)
    send(p, control(7, 102), 900)
    p.advance(1000)
    for req, stamp in ((103, 100), (104, 999), (105, 2000)):
        reply = send(p, control(2, req, action=1, revision=1,
                                target=100, valid=200, time_ref=stamp), 1000)
        assert response(reply[0])[6] == 5
    assert p.action is None and not p.motion_authorized


def test_control_groups_allow_reordering_but_shared_id_conflicts():
    p = new_peer()
    open_peer(p)
    assert send(p, control(7, 102), 110) == []
    goal = control(2, 101, action=1, revision=1, target=100, valid=200, time_ref=100)
    assert response(send(p, goal, 120)[0])[6] == 0
    conflicting = control(2, 102, action=1, revision=2, target=150, valid=200, time_ref=100)
    assert response(send(p, conflicting, 120)[0])[6] == 9
    assert p.action.revision == 1


def test_stale_stop_cannot_cancel_a_newer_goal():
    p = new_peer()
    open_peer(p)
    assert response(send(p, control(2, 105, action=1, revision=1,
                                    target=100, valid=300, time_ref=100), 100)[0])[6] == 0
    assert response(send(p, control(5, 103), 110)[0])[6] == 5
    assert p.motion_authorized and p.stop_pending is None
    assert response(send(p, control(5, 106), 110)[0])[6] == 0
    assert not p.motion_authorized


def test_goal_replay_does_not_refresh_lease():
    p = new_peer()
    open_peer(p)
    goal = control(2, 101, action=1, revision=1, target=300, valid=200, time_ref=100)
    assert response(send(p, goal, 100)[0])[6] == 0
    assert response(send(p, goal, 250)[0])[6] == 0
    assert p.motion_ms == 100
    found = events(p.advance(350))
    assert any(e[7] == 3 and e[8] == 3 for e in found)
    assert p.interlocked and not p.motion_authorized


def test_normal_goal_reached_requires_feedback_settling_and_event_ack():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1, target=40, valid=300, time_ref=100), 100)
    req = 102
    reached = None
    for now in range(200, 3501, 100):
        observed = events(p.advance(now))
        reached = next((e for e in observed if e[7] == 1), reached)
        if reached is not None:
            break
        send(p, control(7, req), now)
        req += 1
        send(p, control(4, req, action=1, valid=300, time_ref=now), now)
        req += 1
    assert reached is not None and reached[3:6] == (101, 1, 1)
    assert p.action is not None and p.action.phase == 'terminal'
    assert send(p, ack(reached[2]), now) == []
    assert p.action is None


def test_heartbeat_timeout_invalidates_session_without_restarting_motion():
    p = new_peer()
    open_peer(p)
    p.advance(1100)
    assert not p.active and not p.motion_authorized and p.interlocked
    assert send(p, control(7, 101), 1100) == []
    assert not p.active


def test_uint32_mcu_time_wrap_does_not_mix_host_clock():
    start = (1 << 32) - 150
    p = P6Peer(boot_id=BOOT, mcu_addr=MCU, host_addr=HOST, initial_ms=start)
    ref = first_link(p, start + 100)
    assert ref == 0xffffffce
    assert response(send(p, control(1, 100), start + 100)[0])[6] == 0
    assert response(send(p, control(2, 101, action=1, revision=1,
                                    target=100, valid=300, time_ref=ref), start + 120)[0])[6] == 0
    p.advance(start + 200)
    assert p.motion_authorized and p.progress > 0


def test_outgoing_corrupt_crc_and_length_faults_have_distinct_effects():
    p = new_peer()
    p.faults.corrupt_next[0x23] = 'crc'
    packets = p.advance(100)
    link = next(raw for raw in packets if raw[3] == 0x23)
    with pytest.raises(ValueError):
        decode_frame(link, 'mcu')
    p.faults.corrupt_next[0x23] = 'length'
    link = next(raw for raw in p.advance(200) if raw[3] == 0x23)
    assert struct.unpack_from('<H', link, len(link)-2)[0] == gold_crc(link[:-2])
    with pytest.raises(ValueError):
        decode_frame(link, 'mcu')


def test_action_event_capacity_rejects_goal_without_success():
    p = new_peer()
    open_peer(p)
    p.faults.action_slots = 0
    reply = send(p, control(2, 101, action=1, revision=1,
                            target=100, valid=200, time_ref=100), 100)
    assert response(reply[0])[6] == 10
    assert p.action is None and not p.motion_authorized


def test_frozen_feedback_never_advances_progress_or_relabels_old_sample():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1, target=300, valid=300, time_ref=100), 100)
    before_packets = p.advance(200)
    old_odom = next(payload for typ, _, payload in reversed(list(map(parse, before_packets))) if typ == 0x24)
    before = p.progress
    p.faults.freeze_feedback = True
    after_packets = p.advance(300)
    odoms = [payload for typ, _, payload in map(parse, after_packets) if typ == 0x24]
    assert odoms and p.progress == before
    assert all(payload[8:32] == old_odom[8:32] for payload in odoms)
    terminal = events(p.advance(350))
    assert any(event[7] == 3 and event[8] == 4 for event in terminal)
    assert not p.active and p.interlocked


def test_udp_server_discards_wrong_loopback_source_port_before_open():
    import socket
    import threading
    import time
    from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import SimulatedMCUServer

    host = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    attacker = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    host.bind(('127.0.0.1', 0))
    attacker.bind(('127.0.0.1', 0))
    host.settimeout(.05)
    attacker.settimeout(.2)
    peer = P6Peer(boot_id=BOOT, mcu_addr=('127.0.0.2', 0), host_addr=host.getsockname())
    server = SimulatedMCUServer(peer)
    stop = threading.Event()
    thread = threading.Thread(target=server.run, kwargs={'stop': stop, 'duration_s': 2}, daemon=True)
    thread.start()
    try:
        attacker.sendto(control(1, 100), peer.mcu_addr)
        with pytest.raises(socket.timeout):
            attacker.recvfrom(128)
        assert not peer.active
        host.sendto(control(1, 101), peer.mcu_addr)
        end = time.monotonic() + 1
        accepted = False
        while time.monotonic() < end and not accepted:
            try:
                typ, _, payload = parse(host.recvfrom(128)[0])
            except socket.timeout:
                continue
            if typ == 0x21:
                accepted = struct.unpack('<QIIHBBBBH', payload)[6] == 0
        assert accepted
    finally:
        stop.set()
        thread.join(2)
        server.close()
        host.close()
        attacker.close()
    assert not thread.is_alive()


@pytest.mark.parametrize('field', ['odom_epoch', 'imu_epoch', 'pair_epoch'])
def test_feedback_epoch_change_invalidates_old_action(field):
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1, target=300, valid=300, time_ref=100), 100)
    p.advance(200)
    setattr(p, field, getattr(p, field) + 1)
    packets = p.advance(260)
    found = events(packets)
    assert any(event[7] == 3 and event[8] == 4 for event in found)
    assert p.interlocked and not p.motion_authorized
    action_states = [payload for typ, _, payload in map(parse, packets) if typ == 0x26]
    assert action_states and not (action_states[-1][49] & 8)


def test_output_delivery_fault_limits_are_bounded():
    p = new_peer()
    p.faults.duplicate_next[0x23] = 100000
    with pytest.raises(ValueError):
        p.advance(100)
    q = new_peer()
    q.faults.delay_next_ms[0x23] = 1000000
    with pytest.raises(ValueError):
        q.advance(100)


def test_link_and_odom_emission_match_independent_documented_octets():
    p = P6Peer(boot_id=BOOT, mcu_addr=MCU, host_addr=HOST, initial_ms=123300)
    packets = p.advance(123400)
    link = next(raw for raw in packets if raw[3] == 0x23)
    expected_link = bytes.fromhex(
        'AA 55 06 23 01 00 18 00 08 07 06 05 04 03 02 01'
        ' 08 E2 01 00 00 00 00 00 00 00 00 00 01 07 00 00 34 41')
    assert link == expected_link
    q = P6Peer(boot_id=BOOT, mcu_addr=MCU, host_addr=HOST, initial_ms=123400)
    q.feedback_x_mm = 1000
    q.feedback_y_mm = -50
    q.feedback_yaw_mrad = 250
    q.feedback_vx_mm_s = 50
    q.feedback_wz_mrad_s = -20
    q._odom(123400)
    expected_odom = bytes.fromhex(
        'AA 55 06 24 01 00 24 00 08 07 06 05 04 03 02 01'
        ' 08 E2 01 00 01 00 00 00 E8 03 00 00 CE FF FF FF'
        ' FA 00 00 00 32 00 EC FF 03 00 00 00 C0 E1')
    assert q.buffer == [expected_odom]


def test_reference_fault_and_mcu_fault_end_active_session():
    for fault_name in ('reference_ready', 'mcu_fault'):
        p = new_peer()
        open_peer(p)
        send(p, control(2, 101, action=1, revision=1,
                        target=300, valid=300, time_ref=100), 100)
        if fault_name == 'reference_ready':
            p.faults.reference_ready = False
        else:
            p.faults.mcu_fault = True
        terminal = events(p.advance(160))
        assert not p.active and p.interlocked and not p.motion_authorized
        expected_reason = 4 if fault_name == 'reference_ready' else 2
        assert any(event[7] == 3 and event[8] == expected_reason for event in terminal)


def test_delayed_old_boot_response_survives_simulated_network_reboot():
    p = new_peer()
    first_link(p)
    p.faults.delay_next_ms[0x21] = 500
    assert send(p, control(1, 100), 100) == []
    p.reboot(BOOT + 1)
    delivered = p.advance(600)
    responses = [response(raw) for raw in delivered if raw[3] == 0x21]
    links = [struct.unpack('<QIIIBBBB', payload) for typ, _, payload in map(parse, delivered) if typ == 0x23]
    assert responses and responses[0][0] == BOOT
    assert links and links[-1][0] == BOOT + 1
    assert not p.active


def test_simulated_spray_status_preserves_type_specific_request_correlation():
    p = new_peer()
    open_peer(p)
    payload = struct.pack('<QII4BHh', BOOT, 1, 1, 4, 1, 0, 0, 0, 0)
    assert response(send(p, frame(0x15, payload), 100)[0])[6] == 0
    reports = [body for typ, _, body in map(parse, p.advance(160)) if typ == 0x15]
    assert reports
    state = reports[-1]
    assert struct.unpack_from('<II', state, 12) == (1, 1)
    assert state[24:28] == bytes((1, 0, 15, 15))
    assert state[28] == 0  # no physical axis arrival is simulated or asserted


def test_early_lease_does_not_authorize_or_refresh_a_later_goal():
    p = new_peer()
    open_peer(p)
    lease = control(4, 102, action=1, valid=200, time_ref=100)
    assert send(p, lease, 110) == [] and not p.motion_authorized
    goal = control(2, 101, action=1, revision=1, target=300, valid=200, time_ref=100)
    assert response(send(p, goal, 120)[0])[6] == 0
    assert send(p, lease, 200) == [] and p.motion_ms == 120
    p.advance(330)
    assert p.active and not p.motion_authorized and p.interlocked


def test_single_action_times_out_at_120_seconds_even_with_renewals():
    p = new_peer()
    open_peer(p)
    send(p, control(2, 101, action=1, revision=1, target=300, valid=300, time_ref=100), 100)
    request = 102
    revision = 1
    found = []
    for now in range(200, 120301, 100):
        found.extend(events(p.advance(now)))
        if any(event[7] == 3 for event in found):
            break
        assert p.active and p.motion_authorized
        send(p, control(7, request), now)
        request += 1
        revision += 1
        target = int(p.progress) + 300
        result = response(send(p, control(2, request, action=1, revision=revision,
                                          target=target, valid=300, time_ref=now), now)[0])[6]
        assert result == 0
        request += 1
    assert now == 120100
    assert any(event[7] == 3 and event[8] == 4 for event in found)
    assert p.active and p.interlocked and not p.motion_authorized


def test_event_retry_budget_and_round_robin_are_bounded():
    p = new_peer()
    open_peer(p)
    event_ids = []
    for index in range(3):
        event_id = p._reserve('action')
        assert event_id
        p._publish_event(event_id, 101 + index, 10 + index, 1, 1, 0, 100)
        event_ids.append(event_id)
    first_window = []
    for now in (120, 140, 160, 180):
        first_window.extend(events(p.advance(now)))
    assert len(first_window) == 2
    second_window = events(p.advance(200))
    assert len(second_window) == 1
    assert {event[2] for event in first_window + second_window} == set(event_ids)
    retried = []
    for now in (300, 320, 340, 360, 380, 400):
        retried.extend(events(p.advance(now)))
    assert {event[2] for event in retried} == set(event_ids)


def test_stop_cannot_be_confirmed_without_simulated_zero_output_delivery():
    p = new_peer()
    open_peer(p)
    p.faults.block_zero_delivery = True
    assert response(send(p, control(5, 101), 100)[0])[6] == 0
    found = []
    for now in range(150, 1801, 50):
        if now == 800:
            send(p, control(7, 102), now)
        found.extend(events(p.advance(now)))
    assert any(event[7] == 6 and event[3] == 101 for event in found)
    assert not any(event[7] == 5 and event[3] == 101 for event in found)
    assert p.interlocked
