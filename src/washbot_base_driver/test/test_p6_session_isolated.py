"""Bounded loopback integration using the unchanged production session core."""
import subprocess
import sys
import threading
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment

def main():
    assert_isolated_environment()
    mode = sys.argv[2] if len(sys.argv) == 3 else 'legacy'
    if mode not in ('legacy', 'accept', 'drop_first', 'timeout', 'reject'):
        raise SystemExit('unknown synthetic case')
    peer=P6Peer(mcu_addr=('127.0.0.2',32001),host_addr=('127.0.0.1',32002))
    if mode == 'reject': peer.faults.pitch_available = False
    evidence = {'requests': [], 'results': [], 'dropped': 0, 'updates': 0}
    original_receive = peer.receive
    def receive(raw, source, now):
        typ, _, _ = decode_frame(raw, 'host')
        before = peer.spray_request
        if typ == 0x15: evidence['requests'].append(raw)
        packets = original_receive(raw, source, now)
        if typ == 0x15 and peer.spray_request and peer.spray_request != before:
            evidence['updates'] += 1
        output = []
        for packet in packets:
            packet_type, _, body = decode_frame(packet, 'mcu')
            if packet_type == 0x21 and body[18] == 0x15:
                evidence['results'].append(body[20])
                if mode == 'timeout' or (mode == 'drop_first' and evidence['dropped'] == 0):
                    evidence['dropped'] += 1
                    continue
            output.append(packet)
        return output
    peer.receive = receive
    server=SimulatedMCUServer(peer)
    stop=threading.Event()
    errors=[]
    def run():
        try:
            server.run(stop=stop,duration_s=8)
        except BaseException as exc:
            errors.append(repr(exc))
    thread=threading.Thread(target=run,daemon=True)
    thread.start()
    try:
        args = [sys.argv[1]] + ([] if mode == 'legacy' else [mode])
        completed=subprocess.run(args,capture_output=True,text=True,timeout=7)
        print(completed.stdout,end='')
        print(completed.stderr,end='',file=sys.stderr)
        assert completed.returncode==0, ('helper exit',completed.returncode)
        if mode == 'legacy':
            assert not peer.active and peer.session_highwater==1
            assert peer.water==0 and peer.foam==0
            assert peer.camera_target==1
            print('synthetic peer confirmed session closed and simulated outputs reset')
        else:
            assert evidence['requests'] and evidence['results'], evidence
            assert len(set(evidence['requests'])) == 1, 'retransmission changed wire bytes'
            if mode in ('accept', 'drop_first'):
                assert not peer.active and peer.session_highwater==1 and peer.water==peer.foam==0
                assert evidence['results'] and all(x == 0 for x in evidence['results'])
                assert evidence['updates'] == 1, evidence
            elif mode == 'reject':
                assert evidence['results'] == [8] and evidence['updates'] == 0, evidence
            if mode == 'drop_first':
                assert evidence['dropped'] == 1 and len(evidence['requests']) >= 2, evidence
            elif mode == 'timeout':
                assert evidence['dropped'] >= 2 and len(evidence['requests']) >= 2, evidence
                assert evidence['dropped'] == len(evidence['results']) and evidence['updates'] == 1, evidence
            else:
                assert evidence['dropped'] == 0, evidence
            print('SESSION_SPRAY_PEER_PASS mode={} requests={} dropped={} identical=YES synthetic_updates={}'.format(
                mode, len(evidence['requests']), evidence['dropped'], evidence['updates']))
    finally:
        stop.set()
        thread.join(timeout=2)
        server.close()
        assert not thread.is_alive() and not errors, errors

if __name__=='__main__':
    if len(sys.argv) not in (2,3):
        raise SystemExit('usage: test_p6_session_isolated.py HELPER [accept|drop_first|timeout|reject]')
    main()

