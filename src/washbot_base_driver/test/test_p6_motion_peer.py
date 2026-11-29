"""Test actual socket-free Motion + Session through an independently encoded RC1 peer.

Run explicitly via the task's tools/washbot_sim/isolation/run_isolated.sh. This does not test a ROS owner,
web browser, real device, or physical robot.
"""
import argparse
import os
import struct
import subprocess
import threading

from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame, encode_frame

if not __debug__:
    raise RuntimeError('assertions must be enabled')
parser = argparse.ArgumentParser()
parser.add_argument('mode', choices=('forward', 'reverse', 'left', 'right', 'switch', 'timeout', 'reached', 'unconfirmed', 'long'))
parser.add_argument('host')
args = parser.parse_args()
assert_isolated_environment()
peer = P6Peer(mcu_addr=('127.0.0.2', 32001), host_addr=('127.0.0.1', 32002))
trace = {'goals': [], 'accepts': [], 'leases': [], 'stops': [], 'events': [], 'speed': [], 'timeline': []}
if args.mode == 'unconfirmed':
    peer.faults.block_stop_evidence = True
original_receive, original_advance = peer.receive, peer.advance

def observe(raw, source, now):
    kind, _, payload = decode_frame(raw, 'host')
    if kind == 0x20:
        request = struct.unpack_from('<I', payload, 12)[0]
        action, revision, target = struct.unpack_from('<IIi', payload, 16)
        op = payload[30]
        if op in (2, 3):
            progress = 0.0
            if peer.action is not None and peer.action.action_id == action:
                progress = peer.action.progress
            trace['goals'].append((request, action, revision, target, op, progress))
            trace['timeline'].append(('goal', action, request, now))
        elif op == 4:
            trace['leases'].append((request, action, now))
        elif op == 5:
            trace['stops'].append((request, now))
            trace['timeline'].append(('stop', 0, request, now))
    elif kind == 0x21 and payload[18] == 0x22:
        trace['timeline'].append(('ack', 0, struct.unpack_from('<I', payload, 12)[0], now))
    else:
        op = None
    result = original_receive(raw, source, now)
    for packet in result:
        typ, _, body = decode_frame(packet, 'mcu')
        if typ == 0x21 and body[18] == 0x20 and body[19] in (2, 3) and body[20] == 0:
            trace['accepts'].append(struct.unpack_from('<I', body, 12)[0])
    return result

def advance(now):
    result = original_advance(now)
    trace['speed'].append((peer.feedback_vx_mm_s, peer.feedback_wz_mrad_s))
    for packet in result:
        typ, _, body = decode_frame(packet, 'mcu')
        if typ == 0x22:
            trace['events'].append((struct.unpack_from('<I', body, 16)[0], body[32]))
            trace['timeline'].append(('event', body[32], struct.unpack_from('<I', body, 16)[0], now))
    return result

peer.receive, peer.advance = observe, advance
server = SimulatedMCUServer(peer)
if args.mode == 'reached':
    original_send = server._send
    ordering = {'event_stamp': None, 'equal_sent': False, 'newer_sent': False}
    def delay_strictly_newer_link(packets):
        outgoing = []
        for packet in packets:
            typ, seq, body = decode_frame(packet, 'mcu')
            # Withhold progress snapshots so the short first goal naturally reaches.
            if typ == 0x26:
                continue
            if typ == 0x22 and body[32] == 1 and ordering['event_stamp'] is None:
                ordering['event_stamp'] = struct.unpack_from('<I', body, 28)[0]
                trace['timeline'].append(('wire_reached', 0, ordering['event_stamp'], peer.now_ms))
            if typ == 0x23 and ordering['event_stamp'] is not None:
                stamp = struct.unpack_from('<I', body, 8)[0]
                if not ordering['equal_sent']:
                    # A legal synthetic frame with the ambiguous same MCU ms.
                    # Do not emit the next genuinely new LINK early: keep the
                    # peer's normal 100 ms LINK schedule and sequence numbers.
                    changed = bytearray(body)
                    struct.pack_into('<I', changed, 8, ordering['event_stamp'])
                    packet = encode_frame(typ, seq, bytes(changed), direction='mcu')
                    ordering['equal_sent'] = True
                    trace['timeline'].append(('link_equal', 0, ordering['event_stamp'], peer.now_ms))
                elif not ordering['newer_sent']:
                    delta = (stamp - ordering['event_stamp']) & 0xffffffff
                    assert 0 < delta < 0x80000000
                    ordering['newer_sent'] = True
                    trace['timeline'].append(('link_newer', 0, stamp, peer.now_ms))
            outgoing.append(packet)
        original_send(outgoing)
    server._send = delay_strictly_newer_link
stop = threading.Event()
errors = []
def serve():
    try:
        server.run(stop=stop, duration_s=12)
    except BaseException as exc:
        errors.append(repr(exc))
thread = threading.Thread(target=serve, daemon=True)
thread.start()
try:
    child = subprocess.run([args.host, args.mode], capture_output=True, text=True, timeout=11, check=False)
finally:
    stop.set()
    thread.join(timeout=2)
    server.close()
assert not thread.is_alive() and not errors, errors
print(child.stdout, end='')
print(child.stderr, end='')
assert child.returncode == 0, child.returncode
assert 'MOTION_PEER_PASS' in child.stdout
assert trace['goals'] and trace['leases'] and trace['stops'], trace
assert any(req in trace['accepts'] for req, *_ in trace['goals']), trace
for req, action, revision, target, op, progress in trace['goals']:
    sign = 1 if target > 0 else -1
    assert 0 < sign * (target - progress) <= 500, (req, action, revision, target, progress)
first = trace['goals'][0]
expected = {'forward': (2, 1), 'reverse': (2, -1), 'left': (3, 1),
            'right': (3, -1), 'switch': (2, 1), 'timeout': (2, 1), 'reached': (2, 1), 'unconfirmed': (2, 1), 'long': (3, 1)}[args.mode]
assert (first[4], 1 if first[3] > 0 else -1) == expected, first
assert max(abs(v) + abs(w) for v, w in trace['speed']) > 5, trace
stop_id = trace['stops'][-1][0]
assert any(req == stop_id and kind == (6 if args.mode == 'unconfirmed' else 5) for req, kind in trace['events']), trace
if args.mode == 'switch':
    assert any(action > first[1] and op == 3 and target > 0 and req in trace['accepts']
               for req, action, revision, target, op, progress in trace['goals']), trace
    first_stop = trace['stops'][0][0]
    stopped_idx = next(i for i, row in enumerate(trace['timeline']) if row[:3] == ('event', 5, first_stop))
    second_idx = next(i for i, row in enumerate(trace['timeline']) if row[0] == 'goal' and row[1] > first[1])
    assert stopped_idx < second_idx, trace['timeline']
if args.mode == 'reached':
    reached_idx = next(i for i, row in enumerate(trace['timeline']) if row[0:2] == ('event', 1))
    second_idx = next(i for i, row in enumerate(trace['timeline']) if row[0] == 'goal' and row[1] > first[1])
    assert reached_idx < second_idx and any(row[0] == 'ack' for row in trace['timeline'][reached_idx:second_idx]), trace['timeline']
    assert any(action > first[1] and req in trace['accepts'] for req, action, *_ in trace['goals']), trace
    equal_idx = next(i for i, row in enumerate(trace['timeline']) if row[0] == 'link_equal')
    newer_idx = next(i for i, row in enumerate(trace['timeline']) if row[0] == 'link_newer')
    assert reached_idx < equal_idx < newer_idx < second_idx, trace['timeline']
    equal_ms = trace['timeline'][equal_idx][3]
    newer_ms = trace['timeline'][newer_idx][3]
    assert 80 <= newer_ms - equal_ms <= 150, trace['timeline']
    print('REACHED_LINK_ORDER equal_blocked=YES later_periodic_link_ms={} continuation=YES'.format(newer_ms - equal_ms))
if args.mode == 'long':
    assert len(set(trace['accepts'])) > 32, trace
if args.mode == 'timeout':
    assert not any(stamp > trace['stops'][-1][1] for _, _, stamp in trace['leases']), trace
print('INDEPENDENT_PEER_PASS mode={} accepted={} goals={} leases={} stops={} stop_result_request={}'.format(
    args.mode, len(trace['accepts']), len(trace['goals']), len(trace['leases']), len(trace['stops']), stop_id))
