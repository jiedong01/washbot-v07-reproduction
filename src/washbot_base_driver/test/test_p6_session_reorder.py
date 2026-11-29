"""Synthetic transport reorder against reviewed independent MCU simulator and RC1 C core."""
import subprocess
import sys
from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_wire import decode_frame
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment

SOURCE=('127.0.0.1',32002)

def response_result(packets):
    assert len(packets)==1, ('expected one RESPONSE',len(packets))
    typ,_,payload=decode_frame(packets[0],'mcu')
    assert typ==0x21
    return payload[20]

def fresh():
    peer=P6Peer(mcu_addr=('127.0.0.2',32001),host_addr=SOURCE,initial_ms=123400)
    peer.advance(123500)
    assert 123500 in peer.link_history
    return peer

def main():
    assert_isolated_environment()
    generated=subprocess.check_output([sys.argv[1],'--emit-order-vectors'],text=True,timeout=2)
    vectors={line.split('=',1)[0]:bytes.fromhex(line.split('=',1)[1])
             for line in generated.splitlines()}
    assert set(vectors)=={'OPEN','GOAL','LEASE','STOP'}
    ids={name:int.from_bytes(data[20:24],'little') for name,data in vectors.items()}
    assert 0<ids['OPEN']<ids['GOAL']<ids['LEASE']<ids['STOP']
    for delayed in (('GOAL','LEASE'),('LEASE','GOAL')):
        peer=fresh()
        assert response_result(peer.receive(vectors['OPEN'],SOURCE,123500))==0
        assert response_result(peer.receive(vectors['STOP'],SOURCE,123501))==0
        for index,name in enumerate(delayed):
            out=peer.receive(vectors[name],SOURCE,123502+index)
            if name=='GOAL': assert response_result(out)==5
            else: assert out==[]
        assert peer.action is None and not peer.motion_authorized
        print('simulator STOP before {}: delayed GOAL rejected STALE, LEASE no motion'.format('/'.join(delayed)))
    peer=fresh()
    assert response_result(peer.receive(vectors['OPEN'],SOURCE,123500))==0
    assert response_result(peer.receive(vectors['GOAL'],SOURCE,123501))==0
    assert response_result(peer.receive(vectors['STOP'],SOURCE,123502))==0
    assert peer.receive(vectors['LEASE'],SOURCE,123503)==[]
    assert response_result(peer.receive(vectors['GOAL'],SOURCE,123504))==0  # cached ACCEPTED
    assert peer.action.phase=='terminal' and not peer.motion_authorized
    print('simulator GOAL before STOP: delayed LEASE and cached ACCEPTED replay cannot restart')
    reference=subprocess.run([sys.argv[2],*(vectors[name].hex() for name in ('OPEN','GOAL','LEASE','STOP'))],
                             capture_output=True,text=True,timeout=2)
    print(reference.stdout,end='')
    if reference.stderr: print(reference.stderr,end='',file=sys.stderr)
    assert reference.returncode==0,('MCU C reference exit',reference.returncode)
    print('isolated synthetic transport reorder PASS')

if __name__=='__main__':
    if len(sys.argv)!=3: raise SystemExit('usage: test_p6_session_reorder.py UNIT_BINARY MCU_C_REFERENCE_BINARY')
    main()

