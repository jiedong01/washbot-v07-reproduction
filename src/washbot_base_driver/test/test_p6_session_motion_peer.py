"""Positive RC1 peer scenarios; execute only inside tools/washbot_sim/isolation/run_isolated.sh."""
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
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame, encode_frame

parser = argparse.ArgumentParser()
parser.add_argument('mode', choices=('moving', 'reached', 'ack_lost'))
parser.add_argument('host')
parser.add_argument('--post-exit-delay-ms', type=int, default=0)
parser.add_argument('--drop-lease-after', type=int)
parser.add_argument('--expect-lease-timeout', action='store_true')
parser.add_argument('--stall-peer-after-ms', type=int)
parser.add_argument('--stall-peer-duration-ms', type=int, default=420)
parser.add_argument('--inject-wrong-ack', action='store_true')
args = parser.parse_args()
if not 0 <= args.post_exit_delay_ms <= 2000:
    parser.error('post-exit delay must be between 0 and 2000 ms')
if args.drop_lease_after is not None and (args.mode != 'moving' or args.drop_lease_after < 0):
    parser.error('lease fault is supported only in moving mode with a nonnegative count')
if args.expect_lease_timeout and args.drop_lease_after is None:
    parser.error('expecting a timeout requires fault injection')
if (args.stall_peer_after_ms is not None and
        (args.mode != 'moving' or args.stall_peer_after_ms < 0
         or not 1 <= args.stall_peer_duration_ms <= 1000)):
    parser.error('peer stall parameters are outside their bounds')
if args.inject_wrong_ack and args.mode != 'ack_lost':
    parser.error('wrong ACK injection requires ack_lost mode')

assert_isolated_environment()
mode = args.mode
peer = P6Peer(mcu_addr=('127.0.0.2', 32001), host_addr=('127.0.0.1', 32002))
window = ObservationWindow(peer)
ack_fault = {'id': None, 'matching_acks': 0, 'dropped': 0, 'goal_seen': False,
             'processed': False, 'wrong_ack_rejected': False}
evidence = {'revision2': [], 'leases1': [], 'lease_attempts1': 0,
            'dropped_leases1': 0, 'terminal1': [], 'speeds': [],
            'action2_accepted': [], 'action2_busy': [], 'peer_stalled': False,
            'moving_link_sent_ms': None, 'after_advance': False}
ack_processed = threading.Event()
original_receive = peer.receive
original_advance = peer.advance
original_terminal = peer._terminate_action
if mode == 'moving':
    peer.faults.stall_motion = True

def observe_terminal(kind, reason, now):
    if peer.action is not None and peer.action.action_id == 1 and peer.action.phase == 'running':
        expiry = peer.motion_ms + peer.motion_valid_ms if (kind, reason) == (3, 3) else None
        evidence['terminal1'].append((now, kind, reason, expiry))
    return original_terminal(kind, reason, now)

def observe_advance(now):
    packets = original_advance(now)
    # Preserve both the model time and the actual processing interval.
    evidence['speeds'].append((now, abs(peer.feedback_vx_mm_s), *window.last_advance_bounds))
    evidence['after_advance'] = True
    return packets

def observe_receive(raw, source, now):
    kind, seq, payload = decode_frame(raw, 'host')
    operation = payload[30] if kind == 0x20 else None
    action = struct.unpack_from('<I', payload, 16)[0] if kind == 0x20 else None
    revision = struct.unpack_from('<I', payload, 20)[0] if kind == 0x20 else None
    matching_ack_present = False
    if mode == 'ack_lost':
        # Drop EVENT ACKs until action2 arrives, after local sendto succeeded.
        if operation == 2 and action == 2:
            ack_fault['goal_seen'] = True
        if kind == 0x21 and payload[18] == 0x22:
            _, event_id = struct.unpack_from('<II', payload, 8)
            if ack_fault['id'] is None:
                ack_fault['id'] = event_id
            if event_id == ack_fault['id']:
                ack_fault['matching_acks'] += 1
                if not ack_fault['goal_seen']:
                    ack_fault['dropped'] += 1
                    return []
                matching_ack_present = event_id in peer.events
                if args.inject_wrong_ack and not ack_fault['wrong_ack_rejected']:
                    assert matching_ack_present
                    wrong_id = event_id ^ 0x80000000
                    assert wrong_id and wrong_id not in peer.events
                    wrong_payload = bytearray(payload)
                    struct.pack_into('<I', wrong_payload, 12, wrong_id)
                    wrong_frame = encode_frame(kind, seq, bytes(wrong_payload), direction='host')
                    assert original_receive(wrong_frame, source, now) == []
                    assert event_id in peer.events
                    ack_fault['wrong_ack_rejected'] = True
    if mode == 'moving' and operation == 4 and action == 1 and evidence['revision2']:
        evidence['lease_attempts1'] += 1
        if (args.drop_lease_after is not None
                and evidence['lease_attempts1'] > args.drop_lease_after):
            evidence['dropped_leases1'] += 1
            return []
    previous_motion_ms = peer.motion_ms
    responses = original_receive(raw, source, now)
    processing = (now, *window.last_receive_bounds)
    if (mode == 'moving' and operation == 4 and action == 1 and evidence['revision2']
            and peer.action is not None and peer.action.action_id == 1
            and peer.action.revision == 2 and peer.action.phase == 'running'
            and peer.motion_authorized and peer.motion_ms == now != previous_motion_ms):
        evidence['leases1'].append((now, abs(peer.feedback_vx_mm_s), *window.last_receive_bounds))
    for packet in responses:
        typ, _, body = decode_frame(packet, 'mcu')
        if typ != 0x21 or body[18] != 0x20 or body[19] != 2:
            continue
        if mode == 'moving' and operation == 2 and action == 1 and revision == 2 and body[20] == 0:
            if not evidence['revision2'] and peer.action is not None and peer.action.action_id == 1:
                assert peer.action.revision == 2 and peer.action.phase == 'running' and peer.motion_authorized
                evidence['revision2'].append(processing)
                peer.faults.stall_motion = False
        elif operation == 2 and action == 2:
            if body[20] == 0 and peer.action is not None and peer.action.action_id == 2:
                evidence['action2_accepted'].append((now, peer.motion_authorized, *window.last_receive_bounds))
            elif body[20] == 3:
                evidence['action2_busy'].append(
                    (now, peer.motion_authorized,
                     peer.action is None or peer.action.action_id != 2, *window.last_receive_bounds))
    if matching_ack_present and ack_fault['id'] not in peer.events:
        ack_fault['processed'] = True
        ack_processed.set()
    return responses

peer._terminate_action = observe_terminal
peer.advance = observe_advance
peer.receive = observe_receive
server = SimulatedMCUServer(peer)
original_send = server._send

def send_with_optional_stall(packets):
    original_send(packets)
    after_advance = evidence['after_advance']
    evidence['after_advance'] = False
    if args.stall_peer_after_ms is not None and evidence['moving_link_sent_ms'] is None:
        for packet in packets:
            kind, _, payload = decode_frame(packet, 'mcu')
            if kind == 0x23 and payload[20] == 2 and payload[21] == 6:
                evidence['moving_link_sent_ms'] = peer.now_ms
                break
    leases = evidence['leases1']
    if (after_advance and args.stall_peer_after_ms is not None and not evidence['peer_stalled']
            and evidence['moving_link_sent_ms'] is not None
            and len(leases) >= 2 and leases[-1][0] - leases[0][0] >= args.stall_peer_after_ms):
        evidence['peer_stalled'] = True
        print('INJECT_PEER_STALL action=1 model_ms={} healthy_link_ms={} duration_ms={}'.format(
            peer.now_ms, evidence['moving_link_sent_ms'], args.stall_peer_duration_ms), flush=True)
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
    child = window.spawn([args.host, mode])
    out, err = child.communicate(timeout=8)
    try:
        window.finish()
    except RuntimeError:
        window.report_invalid_timeouts(child.returncode, evidence['terminal1'])
        raise
    if mode == 'ack_lost':
        ack_processed.wait(timeout=2)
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
if mode == 'moving':
    print('PEER_TRACE action=1 revision2_ms_processing_ns={} leases_ms_speed_processing_ns={} '
          'terminal_ms_kind_reason_expiry_ms={} injected_lease_drops={} host_exit={}'.format(
              evidence['revision2'], evidence['leases1'], evidence['terminal1'],
              evidence['dropped_leases1'], child.returncode))
    timeouts = [row for row in evidence['terminal1'] if row[1:3] == (3, 3)]
    in_window_timeouts = [row for row in timeouts if window.possibly_before_end(row[3])]
    post_window_timeouts = [row for row in timeouts if not window.possibly_before_end(row[3])]
    print('PEER_TIMEOUT_CLASSIFICATION in_window_expiry_ms={} post_window_expiry_ms={}'.format(
        [row[3] for row in in_window_timeouts], [row[3] for row in post_window_timeouts]))
    assert evidence['revision2'] and window.definitely_processed_before_end(*evidence['revision2'][0]), evidence
    if args.expect_lease_timeout:
        assert child.returncode != 0 and evidence['dropped_leases1'] and in_window_timeouts, evidence
        print('EXPECTED_LEASE_DROP_DETECTED host_failed=YES timeout_in_observation=YES')
    else:
        leases = [(stamp, speed) for stamp, speed, before, after in evidence['leases1']
                  if window.definitely_processed_before_end(stamp, before, after)]
        speeds = [speed for stamp, speed, before, after in evidence['speeds']
                  if window.definitely_processed_before_end(stamp, before, after)]
        peak = max(speeds, default=0.0)
        assert child.returncode == 0, child.returncode
        assert not in_window_timeouts, evidence
        assert len(leases) >= 2 and leases[-1][0] - evidence['revision2'][0][0] >= 250, evidence
        assert sum(speed > 10 for _, speed in leases) >= 2 and peak > 10, evidence
        if args.post_exit_delay_ms >= 350:
            assert post_window_timeouts, evidence
        print('PEER_MODEL moving_speed_peak_mm_s={:.2f} refs_valid=YES action1_revision=2 '
              'accepted_leases={} observation_ms={} observation_timeout=NO'.format(
                  peak, len(leases), leases[-1][0] - evidence['revision2'][0][0]))
elif mode == 'reached':
    print('PEER_TRACE action=2 accepted_ms_authorized={}'.format(evidence['action2_accepted']))
    assert child.returncode == 0, child.returncode
    assert any(window.definitely_processed_before_end(stamp, before, after) and authorized
               for stamp, authorized, before, after in evidence['action2_accepted']), evidence
    print('PEER_MODEL synthetic_natural_reached_and_continuation=PASS')
else:
    print('PEER_TRACE action=2 busy_ms_authorized_no_action2={} ack={}'.format(
        evidence['action2_busy'], ack_fault))
    assert child.returncode == 0, child.returncode
    assert ack_fault['goal_seen'] and ack_fault['dropped'] >= 1
    assert ack_fault['matching_acks'] > ack_fault['dropped'] and ack_fault['processed'], ack_fault
    if args.inject_wrong_ack:
        assert ack_fault['wrong_ack_rejected'], ack_fault
    assert any(window.definitely_processed_before_end(stamp, before, after) and not authorized and no_action2
               for stamp, authorized, no_action2, before, after in evidence['action2_busy']), evidence
    print('PEER_MODEL ACK_until_action2_lost=YES peer_retransmitted=YES '
          'later_ACK_processed=YES no_action2=YES')
