"""Deliver real peer events out of order, then feed the host's actual ACK/GOAL back."""
import os
import select
import struct
import subprocess
import sys
import time

sys.path.insert(0, os.path.join(os.environ['W'], 'src/washbot_base_driver/test'))
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import encode_frame, decode_frame
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment

assert_isolated_environment()
source = ('127.0.0.1', 32002)
peer = P6Peer(mcu_addr=('127.0.0.2', 32001), host_addr=source, initial_ms=123400)
boot = peer.boot_id
peer.advance(123500)

def control(request, operation, action=0, revision=0, target=0, valid=0, ref=0):
    return encode_frame(0x20, request, struct.pack('<QIIIIiHBBI', boot, 1, request,
        action, revision, target, valid, operation, 0, ref), 'host')

def result(raw, when):
    packets = peer.receive(raw, source, when)
    assert len(packets) == 1, packets
    kind, _, payload = decode_frame(packets[0], 'mcu')
    assert kind == 0x21
    return payload[20]

def ack(raw, when):
    kind, seq, payload = decode_frame(raw, 'mcu')
    assert kind == 0x22
    session, event_id = struct.unpack_from('<II', payload, 8)
    packet = encode_frame(0x21, 100, struct.pack('<QIIHBBBBH', boot, session,
        event_id, seq, 0x22, 0, 0, 0, 0), 'host')
    assert peer.receive(packet, source, when) == []

assert result(control(1, 1), 123500) == 0
assert peer.receive(control(2, 7), source, 123501) == []
assert result(control(3, 2, 1, 1, 100, 200, 123500), 123502) == 0
assert result(control(4, 5), 123503) == 0
cancelled = stopped = current_link = None
for tick in range(123520, 124302, 20):
    for raw in peer.advance(tick):
        kind, seq, body = decode_frame(raw, 'mcu')
        if kind == 0x23 and seq > 2 and body[21] & 7 == 7:
            current_link = raw
        if kind != 0x22:
            continue
        _, request, action, revision = struct.unpack_from('<IIII', body, 12)
        if body[32] == 4 and (request, action, revision) == (3, 1, 1):
            cancelled = raw
        if body[32] == 5 and request == 4:
            stopped = raw
    if cancelled and stopped and current_link:
        break
assert cancelled and stopped and current_link
ack(stopped, tick + 1)
assert any(e.kind == 4 for e in peer.events.values())
paths = [os.path.join(os.environ['R2'], name) for name in
         ('positive_stopped.raw', 'positive_cancelled.raw', 'positive_link.raw')]
for path, raw in zip(paths, (stopped, cancelled, current_link)):
    with open(path, 'wb') as out:
        out.write(raw)

child = subprocess.Popen([sys.argv[1], *paths], stdin=subprocess.PIPE,
                         stdout=subprocess.PIPE, stderr=subprocess.PIPE)
try:
    output = b''
    deadline = time.monotonic() + 3
    while output.count(b'\n') < 2 and time.monotonic() < deadline:
        ready, _, _ = select.select([child.stdout], [], [], max(0, deadline - time.monotonic()))
        if ready:
            chunk = os.read(child.stdout.fileno(), 4096)
            if not chunk:
                break
            output += chunk
    lines = output.decode().splitlines()
    assert len(lines) == 2 and lines[0].startswith('ACK=') and lines[1].startswith('GOAL='), lines
    actual_ack = bytes.fromhex(lines[0][4:])
    actual_goal = bytes.fromhex(lines[1][5:])
    assert peer.receive(actual_ack, source, tick + 2) == []
    assert peer.action is None
    responses = peer.receive(actual_goal, source, tick + 3)
    assert len(responses) == 1
    kind, _, payload = decode_frame(responses[0], 'mcu')
    assert kind == 0x21 and payload[20] == 0, payload[20]
    stdout, stderr = child.communicate(input=responses[0].hex().encode() + b'\n', timeout=3)
    print(output.decode(), end='')
    print(stdout.decode(), end='')
    print(stderr.decode(), end='', file=sys.stderr)
    assert child.returncode == 0, child.returncode
    assert peer.action is not None and peer.action.action_id == 2
    print('PEER_REORDER stopped_first=YES delayed_CANCELLED_acknowledged=YES host_generated_action2=ACCEPTED')
finally:
    if child.poll() is None:
        child.kill()
        child.wait(timeout=1)
