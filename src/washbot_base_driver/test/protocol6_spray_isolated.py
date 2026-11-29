"""Isolated synthetic loopback integration. Run only through tools/washbot_sim/isolation/run_isolated.sh.

The C++ helper uses the production 0x15 codec; the Python peer is an independent
software simulation. All measurements and fault scenarios below are synthetic.
"""
import socket
import struct
import subprocess
import sys
import threading
import time

from tools.washbot_sim.p6_rc1.protocol6_rc1_peer import P6Peer, SimulatedMCUServer
from tools.washbot_sim.p6_rc1.protocol6_rc1_sim_transport import assert_isolated_environment

BOOT=0x0102030405060708
HELPER=sys.argv[1]


def crc(data):
    c=0xffff
    for byte in data:
        c ^= byte
        for _ in range(8):
            c=(c>>1) ^ (0xa001 if c&1 else 0)
    return c


def frame(typ,seq,payload):
    raw=b'\xaa\x55\x06'+bytes([typ])+struct.pack('<HH',seq,len(payload))+payload
    return raw+struct.pack('<H',crc(raw))


def parse(raw):
    assert len(raw)>=10 and raw[:3]==b'\xaa\x55\x06'
    seq,n=struct.unpack_from('<HH',raw,4)
    assert len(raw)==n+10 and struct.unpack_from('<H',raw,len(raw)-2)[0]==crc(raw[:-2])
    return raw[3],seq,raw[8:-2]


def helper(*args):
    return subprocess.check_output([HELPER,*map(str,args)],text=True,timeout=2).strip()


def decode_state(raw):
    parts=dict(part.split('=') for part in helper('decode',raw.hex()).split())
    return {key:(None if value=='-' else int(value)) for key,value in parts.items()}


class Fixture:
    def __init__(self,**faults):
        self.host=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.host.bind(('127.0.0.1',0))
        self.host.settimeout(0.05)
        self.peer=P6Peer(host_addr=self.host.getsockname(),mcu_addr=('127.0.0.2',0))
        for key,value in faults.items():
            setattr(self.peer.faults,key,value)
        self.server=SimulatedMCUServer(self.peer)
        self.stop=threading.Event()
        self.errors=[]
        def serve():
            try:
                self.server.run(stop=self.stop,duration_s=8)
            except BaseException as exc:
                self.errors.append(exc)
        self.thread=threading.Thread(target=serve,daemon=True)
        self.thread.start()

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        self.server.close()
        self.host.close()
        assert not self.thread.is_alive() and not self.errors, self.errors

    def send(self,raw):
        self.host.sendto(raw,self.peer.mcu_addr)

    def next(self,predicate,timeout=1):
        deadline=time.monotonic()+timeout
        while time.monotonic()<deadline:
            try:
                raw,source=self.host.recvfrom(256)
            except socket.timeout:
                continue
            assert source==self.peer.mcu_addr
            typ,seq,payload=parse(raw)
            if predicate(typ,payload):
                return raw
        raise AssertionError('timed out waiting for expected simulated packet')

    def response(self,request,typ,seq,expected):
        raw=self.next(lambda t,p:t==0x21 and struct.unpack_from('<I',p,12)[0]==request)
        _,_,payload=parse(raw)
        boot,session,reply,refseq,reftype,op,result,detail,reserved=struct.unpack('<QIIHBBBBH',payload)
        assert (boot,session,reply,refseq,reftype,result,detail,reserved)==(
            BOOT,1,request,seq,typ,expected,0,0)
        assert op==(1 if typ==0x20 else 0)
        return result

    def state(self,request=None):
        raw=self.next(lambda typ,p:typ==0x15 and
                      (request is None or struct.unpack_from('<I',p,16)[0]==request))
        decoded=decode_state(raw)
        assert decoded['boot']==BOOT
        if request is not None:
            assert decoded['session']==1 and decoded['request']==request
        return decoded


def run_exchange():
    f=Fixture()
    try:
        # Wait for a synthetic link sample before opening.
        f.next(lambda typ,p:typ==0x23)
        open_payload=struct.pack('<QIIIIiHBBI',BOOT,1,100,0,0,0,0,1,0,0)
        f.send(frame(0x20,100,open_payload))
        assert f.response(100,0x20,100,0)==0
        for mask,value,request in ((1,500,301),(2,300,302),(4,1,303),(8,1,304)):
            encoded=bytes.fromhex(helper('encode',mask,value,request))
            assert parse(encoded)[0:2]==(0x15,request)
            f.send(encoded)
            assert f.response(request,0x15,request,0)==0
            print('single mask={} request={} accepted; execution not inferred'.format(mask,request),flush=True)
        state=f.state(304)
        # Simulation keeps observed position separate from accepted targets.
        assert state['available']==15 and state['valid']==15
        assert state['height']==42 and state['pitch']==0
        assert state['height_reached']==0 and state['pitch_reached']==0
        assert state['height_motion'] is None and state['pitch_motion'] is None
        assert state['water']==1 and state['foam']==1 and state['fault']==0
        print('synthetic state: {}'.format(state),flush=True)
        # Invalid combination is independently framed; wire layer silently drops it.
        invalid=struct.pack('<QIIBBBB Hh',BOOT,1,305,12,0,0,0,0,0)
        f.send(frame(0x15,305,invalid))
        deadline=time.monotonic()+0.2
        while time.monotonic()<deadline:
            try:
                raw,source=f.host.recvfrom(256)
            except socket.timeout:
                continue
            assert source==f.peer.mcu_addr
            typ,_,payload=parse(raw)
            assert not (typ==0x21 and struct.unpack_from('<I',payload,12)[0]==305)
        assert (f.peer.spray_request,f.peer.water,f.peer.foam)==(304,1,1)
        print('synthetic illegal multi-mask: no business response, no update',flush=True)
    finally:
        f.close()


def run_faults():
    f=Fixture(pitch_available=False,height_valid=False)
    try:
        state=f.state()
        assert (state['available'],state['valid'],state['fault'])==(13,12,2)
        assert state['height'] is None and state['pitch'] is None
        assert state['height_reached'] is None and state['height_motion'] is None
        assert state['water']==0 and state['foam']==0
        print('synthetic unavailable/invalid: {}'.format(state),flush=True)
    finally:
        f.close()
    f=Fixture(height_fault=True)
    try:
        state=f.state()
        assert (state['available'],state['valid'],state['fault'])==(15,14,1)
        assert state['height'] is None and state['height_reached'] is None
        print('synthetic fault: {}'.format(state),flush=True)
    finally:
        f.close()


def main():
    # Fails closed before opening the first socket, even if invoked by mistake.
    assert_isolated_environment()
    run_exchange()
    run_faults()
    print('isolated P6 0x15 simulated integration PASS',flush=True)


if __name__=='__main__':
    if len(sys.argv)!=2:
        raise SystemExit('usage: python3 protocol6_spray_isolated.py /path/to/test-helper')
    main()
