"""Positive peer test: drop action2 GOAL replies, keep its LEASEs flowing."""
import argparse
import os
import struct
import sys
import threading
import time

if not __debug__:
    raise RuntimeError('P6 peer tests require Python assertions; optimized mode is unsupported')

sys.path.insert(0, os.path.join(os.environ['W'], 'src/washbot_base_driver/test'))
from p6_session_observation import ObservationWindow
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame

parser = argparse.ArgumentParser()
parser.add_argument('host')
parser.add_argument('--post-exit-delay-ms', type=int, default=0)
parser.add_argument('--drop-lease-after', type=int)
parser.add_argument('--expect-lease-timeout', action='store_true')
parser.add_argument('--stall-peer-after-ms', type=int)
parser.add_argument('--stall-peer-duration-ms', type=int, default=420)
args = parser.parse_args()
if not 0 <= args.post_exit_delay_ms <= 2000:
    parser.error('post-exit delay must be between 0 and 2000 ms')
if args.drop_lease_after is not None and args.drop_lease_after < 0:
    parser.error('drop count must be nonnegative')
if args.expect_lease_timeout and args.drop_lease_after is None:
    parser.error('expecting a timeout requires fault injection')
if (args.stall_peer_after_ms is not None and
        (args.stall_peer_after_ms < 0 or not 1 <= args.stall_peer_duration_ms <= 1000)):
    parser.error('peer stall parameters are outside their bounds')

assert_isolated_environment()
peer = P6Peer(mcu_addr=('127.0.0.2', 32001), host_addr=('127.0.0.1', 32002))
peer.faults.stall_motion = True
window = ObservationWindow(peer)
evidence = {'request2': 0, 'responses_dropped': [], 'accepted2': [],
            'lease_actions': [], 'accepted_leases2': [], 'dropped_leases2': 0,
            'terminal2': [], 'peer_stalled': False, 'after_advance': False}
original_receive = peer.receive
original_advance = peer.advance
original_terminal = peer._terminate_action

def observe_terminal(kind, reason, now):
    if peer.action is not None and peer.action.action_id == 2 and peer.action.phase == 'running':
        expiry = peer.motion_ms + peer.motion_valid_ms if (kind, reason) == (3, 3) else None
        evidence['terminal2'].append((now, kind, reason, expiry))
    return original_terminal(kind, reason, now)

def filter_receive(raw, source, now):
    kind, _, payload = decode_frame(raw, 'host')
    operation = payload[30] if kind == 0x20 else None
    action = struct.unpack_from('<I', payload, 16)[0] if kind == 0x20 else None
    if kind == 0x20:
        request = struct.unpack_from('<I', payload, 12)[0]
        if operation == 2 and action == 2:
            evidence['request2'] = request
        elif operation == 4 and evidence['request2']:
            evidence['lease_actions'].append((now, action))
            attempts2 = sum(value == 2 for _, value in evidence['lease_actions'])
            if action == 2 and args.drop_lease_after is not None and attempts2 > args.drop_lease_after:
                evidence['dropped_leases2'] += 1
                return []
    previous_motion_ms = peer.motion_ms
    responses = original_receive(raw, source, now)
    processing = (now, *window.last_receive_bounds)
    if (operation == 4 and action == 2 and peer.action is not None
            and peer.action.action_id == 2 and peer.action.phase == 'running'
            and peer.motion_authorized and peer.motion_ms == now != previous_motion_ms):
        evidence['accepted_leases2'].append(processing)
    kept = []
    for packet in responses:
        typ, _, body = decode_frame(packet, 'mcu')
        reply_id = struct.unpack_from('<I', body, 12)[0] if typ == 0x21 else 0
        if typ == 0x21 and reply_id == evidence['request2'] and body[18] == 0x20 and body[19] == 2:
            evidence['responses_dropped'].append((now, body[20]))
            if (body[20] == 0 and peer.action is not None and peer.action.action_id == 2
                    and peer.action.phase == 'running' and peer.motion_authorized):
                evidence['accepted2'].append(processing)
        else:
            kept.append(packet)
    return kept

peer._terminate_action = observe_terminal
peer.receive = filter_receive

def tagged_advance(now):
    packets = original_advance(now)
    evidence['after_advance'] = True
    return packets

peer.advance = tagged_advance
server = SimulatedMCUServer(peer)
original_send = server._send

def send_with_optional_stall(packets):
    original_send(packets)
    after_advance = evidence['after_advance']
    evidence['after_advance'] = False
    leases = evidence['accepted_leases2']
    if (after_advance and args.stall_peer_after_ms is not None and not evidence['peer_stalled']
            and len(leases) >= 2 and leases[-1][0] - leases[0][0] >= args.stall_peer_after_ms):
        evidence['peer_stalled'] = True
        print('INJECT_PEER_STALL action=2 model_ms={} duration_ms={}'.format(
            peer.now_ms, args.stall_peer_duration_ms), flush=True)
        time.sleep(args.stall_peer_duration_ms / 1000.0)

server._send = send_with_optional_stall
stop = threading.Event()
errors = []

def serve():
    try:
        server.run(stop=stop, duration_s=9)
    except BaseException as exc:
        errors.append(repr(exc))

thread = threading.Thread(target=serve, daemon=True)
thread.start()
child = None
try:
    child = window.spawn([args.host])
    out, err = child.communicate(timeout=8)
    try:
        window.finish()
    except RuntimeError:
        window.report_invalid_timeouts(child.returncode, evidence['terminal2'])
        raise
    if args.post_exit_delay_ms:
        time.sleep(args.post_exit_delay_ms / 1000.0)
finally:
    if child is not None and child.poll() is None:
        child.kill()
        child.wait(timeout=1)
    stop.set()
    thread.join(timeout=2)
    server.close()
    window.close()
    assert not thread.is_alive() and not errors, errors

print(out, end='')
print(err, end='', file=sys.stderr)
print('PEER_TRACE action=2 accepted_ms_processing_ns={} leases_ms_processing_ns={} terminal_ms_kind_reason_expiry_ms={} '
      'injected_lease_drops={} host_exit={}'.format(
          evidence['accepted2'], evidence['accepted_leases2'], evidence['terminal2'],
          evidence['dropped_leases2'], child.returncode))
timeouts = [row for row in evidence['terminal2'] if row[1:3] == (3, 3)]
in_window_timeouts = [row for row in timeouts if window.possibly_before_end(row[3])]
post_window_timeouts = [row for row in timeouts if not window.possibly_before_end(row[3])]
print('PEER_TIMEOUT_CLASSIFICATION in_window_expiry_ms={} post_window_expiry_ms={}'.format(
    [row[3] for row in in_window_timeouts], [row[3] for row in post_window_timeouts]))
accepted = [stamp for stamp in evidence['accepted2'] if window.definitely_processed_before_end(*stamp)]
lease_actions = [action for stamp, action in evidence['lease_actions'] if window.possibly_before_end(stamp)]
assert accepted, evidence
assert evidence['responses_dropped'] and evidence['responses_dropped'][0][1] == 0, evidence
assert 1 not in lease_actions, evidence
if args.expect_lease_timeout:
    assert child.returncode != 0 and evidence['dropped_leases2'] and in_window_timeouts, evidence
    print('EXPECTED_LEASE_DROP_DETECTED host_failed=YES timeout_in_observation=YES')
else:
    leases = [stamp[0] for stamp in evidence['accepted_leases2'] if window.definitely_processed_before_end(*stamp)]
    assert child.returncode == 0, child.returncode
    assert len(leases) >= 4 and leases[-1] - leases[0] >= 300, evidence
    assert not in_window_timeouts, evidence
    if args.post_exit_delay_ms >= 350:
        assert post_window_timeouts, evidence
    print('PEER_MODEL action2_ACCEPTED=YES responses_dropped=YES action1_LEASE_received=NO '
          'action2_LEASE_accepted={} observed_span_ms={} observation_timeout=NO'.format(
              len(leases), leases[-1] - leases[0]))
    print('No physical device, sensor or movement was involved.')
