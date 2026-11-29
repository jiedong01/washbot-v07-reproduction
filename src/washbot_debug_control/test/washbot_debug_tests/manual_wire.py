"""Test-only MCU peer. Real C++ Protocol5 driver; loopback-only network namespace."""
import importlib.util
import socket
import struct
import sys
import threading
import time
from collections import defaultdict
from pathlib import Path


class WireMCU:
    def __init__(self,root,*,ack='ok',fault=0,odom=True,estop=False):
        from .stack_preparation import assert_isolation
        assert_isolation()
        path=Path(root)/'src/washbot_base_driver/tools/protocol5_loopback.py'
        spec=importlib.util.spec_from_file_location('manual_wire_codec',path)
        self.codec=importlib.util.module_from_spec(spec);sys.modules[spec.name]=self.codec;spec.loader.exec_module(self.codec)
        self.p4=self.codec.load_protocol4_tool();self.stats=self.p4.ParserStats()
        self.sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);self.sock.bind(('127.0.0.2',0));self.sock.settimeout(.005)
        probe=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);probe.bind(('127.0.0.1',0));self.host_port=probe.getsockname()[1];probe.close()
        self.port=self.sock.getsockname()[1];self.ack=ack;self.fault=fault;self.odom=odom;self.estop=estop
        self.boot=101;self.session=0;self.echo=0;self.mode=0;self.control=0;self.vx=self.wz=0
        self.started=time.monotonic();self.last_cmd=self.started;self.valid_ms=100
        self.connected=True;self.done=False;self.error=None;self.seq=defaultdict(int);self.commands=[];self.modes=[];self.acks=[];self.pending=[]
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
    def sequence(self,kind):
        self.seq[kind]=(self.seq[kind]+1)%65536;return self.seq[kind]
    def send(self,kind,payload):
        self.sock.sendto(self.p4.encode_frame(kind,self.sequence(kind),payload),('127.0.0.1',self.host_port))
    def handle(self,frame,now):
        if frame.message_type==self.p4.TYPE_CMD_VEL:
            session,vx,wz,valid,control,flags=struct.unpack(self.p4.CMD_FORMAT,frame.payload)
            self.commands.append((now,session,frame.sequence,vx,wz,control))
            if session!=self.session:
                if control!=0:return
                self.session=session;self.vx=self.wz=0
            self.echo=frame.sequence;self.last_cmd=now;self.valid_ms=valid
            permitted=self.mode==1 and not self.fault and not self.estop and self.odom
            self.control=control if permitted else 0
            self.vx,self.wz=(vx,wz) if permitted and control==1 else (0,0)
        elif frame.message_type==self.codec.TYPE_MODE_COMMAND:
            session,mode=struct.unpack('<HB',frame.payload)
            if session!=self.session or not session or mode!=1:return
            self.modes.append((session,frame.sequence,mode));self.mode=mode
            if self.ack!='missing':
                context=session-1 if self.ack=='stale' else session
                response=struct.pack('<BBHHH',frame.message_type,0,frame.sequence,context,0)
                self.pending.append((now+(.15 if self.ack=='echo_first' else 0),response))
    def telemetry(self,now):
        stamp=int((now-self.started)*1000)%2**32
        if now-self.last_cmd>self.valid_ms/1000:self.control=0;self.vx=self.wz=0
        flags=(1<<16 if not self.odom else 0)|(1<<8 if self.fault else 0)|(1<<3 if self.estop else 0)
        safety=5 if self.estop else 4 if self.fault else 0
        base=struct.pack(self.p4.BASE_STATE_FORMAT,self.boot,self.session,self.echo,stamp,
            min(65535,int((now-self.last_cmd)*1000)),0,0,0,self.vx,self.wz,self.vx,self.wz,self.vx,self.wz,0,0,0,0,self.control,safety,flags,24000)
        self.send(self.p4.TYPE_BASE_STATE,base)
        us=struct.pack(self.codec.ULTRASONIC_STATE_FORMAT,stamp,*([1500]*4),15,0,0,0,0,0,0,200,200,400)
        self.send(self.p4.TYPE_ULTRASONIC_STATE,us)
        system=struct.pack('<HHIBBBBH',self.boot,self.session,stamp,self.mode,2 if self.mode else 0,0,0,self.fault)
        self.send(self.codec.TYPE_SYSTEM_STATE,system)
        device=struct.pack('<BBBBBHII',5,0,0,0,1,0,9,1)
        self.send(self.codec.TYPE_DEVICE_INFO,device)
    def run(self):
        next_state=0.
        try:
            while not self.done:
                now=time.monotonic()
                try:
                    data,_=self.sock.recvfrom(4096)
                    frame=self.p4.decode_datagram(data,self.stats)
                    if frame is not None and self.connected:self.handle(frame,now)
                except socket.timeout:pass
                if not self.connected:continue
                for due,payload in list(self.pending):
                    if now>=due:
                        self.send(0x7e,payload);self.acks.append(payload);self.pending.remove((due,payload))
                if now>=next_state:
                    self.telemetry(now);next_state=now+.02
        except BaseException as error:self.error=repr(error)
    def close(self):
        self.done=True;self.thread.join(2);self.sock.close()
        if self.error:raise RuntimeError(self.error)


def loopback_command(command,mcu):
    return [*command,'-p','local_ip:=127.0.0.1','-p','mcu_ip:=127.0.0.2',
            '-p','local_port:='+str(mcu.host_port),'-p','mcu_port:='+str(mcu.port)]


def workflow_child(root,folder,host_port,port):
    from .stack_preparation import assert_isolation
    assert_isolation()
    from types import SimpleNamespace
    from washbot_debug_control.supervisor.process import Supervisor
    from washbot_debug_control.session.manifest import SessionStore
    from washbot_debug_control.profiles.loader import Registry
    from washbot_debug_control.workflows import manual_drive
    original=Supervisor.start
    def start(self,name,command,*args,**kwargs):
        if name=='base_driver':command=loopback_command(command,SimpleNamespace(host_port=int(host_port),port=int(port)))
        return original(self,name,command,*args,**kwargs)
    Supervisor.start=start
    result=manual_drive(SessionStore(Path(folder)),Registry.load(Path(root)))
    raise SystemExit(0 if result.result=='COMPLETED' else 2)
