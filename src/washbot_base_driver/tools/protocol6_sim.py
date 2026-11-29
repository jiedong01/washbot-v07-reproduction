#!/usr/bin/env python3
"""Isolated P6 MCU. UDP is hard-bound to loopback, no physical port option.

Kinematics derive ONLY from accepted wire commands; all environment/camera/
vehicle observations are separately labelled fixtures, never model inference.
"""
import argparse
import json
import math
from pathlib import Path
import signal
import socket
import struct
import sys
import time
import protocol5_loopback as p5

p4=p5.load_protocol4_tool()
MOTION='<HHIhiHHBB'
HEADING='<HHIIiiHHBBH'


def decode(data):
    if len(data)<10 or data[:3]!=b'\xaa\x55\x01':raise ValueError('envelope')
    _,_,kind,seq,n=struct.unpack('<2sBBHH',data[:8])
    if n>64 or len(data)!=n+10 or p4.crc16_modbus(data[:-2])!=struct.unpack('<H',data[-2:])[0]:raise ValueError('length_crc')
    return kind,seq,data[8:-2]


class MCU:
    def __init__(self):
        self.boot=17;self.session=0;self.epoch=0;self.zero=0.
        self.x=0.;self.y=0.;self.yaw=0.;self.v=0.;self.w=0.
        self.mode=0;self.robot_mode=0;self.camera=0;self.tracking=False
        self.target=0.;self.limit=0.;self.last_command=-1e10;self.valid=.1
        self.last_seq={};self.echo=0;self.t0=time.monotonic();self.last=self.t0
        self.ticks_l=0.;self.ticks_r=0.;self.rejected=0;self.water_frames=0
        self.tx={};self.acks={};self.reference_bound=False;self.zero_invalid_reason='not_initialized'

    def newer(self,kind,seq):
        last=self.last_seq.get(kind)
        if last is not None and not 0<(seq-last)&65535<32768:return False
        self.last_seq[kind]=seq
        return True

    def frame(self,kind,payload):
        seq=self.tx.get(kind,0);self.tx[kind]=(seq+1)&65535
        return p4.encode_frame(kind,seq,payload)

    def stop(self,mode=0):
        self.mode=mode;self.v=0.;self.w=0.;self.limit=0.;self.tracking=False
        self.target=self.yaw-self.zero

    def handle(self,data,now):
        kind,seq,p=decode(data);responses=[]
        if kind==0x01:
            self.rejected+=1;self.stop(2);return responses
        if kind==0x62:
            if len(p)!=20:raise ValueError('motion_length')
            session,boot,epoch,v,heading,valid,limit,mode,flags=struct.unpack(MOTION,p)
            if mode>3 or valid<50 or valid>300 or abs(v)>1000 or limit>600 or abs(heading)>100000000 or flags&~7 or not flags&1 or (mode!=1 and (v or limit)):
                self.rejected+=1;return responses
            if not session:return responses
            if session!=self.session:
                if mode!=0 or abs(self.v)>.01 or abs(self.w)>.015:return responses
                self.session=session;self.epoch=0;self.reference_bound=False;self.last_seq.clear()
            if not self.newer(kind,seq):self.rejected+=1;return responses
            if mode==1 and (boot!=self.boot or not epoch or epoch!=self.epoch or self.robot_mode not in (1,2,3,4,5) or (self.robot_mode in (3,4,5) and not flags&2)):
                self.stop(2);self.rejected+=1;return responses
            self.last_command=now;self.echo=seq;self.valid=valid/1000.
            if mode!=1:self.stop(mode)
            else:
                self.mode=1;self.v=v/1000.;self.target=heading/1000.;self.limit=limit/1000.;self.tracking=True
        elif kind==0x61:
            if len(p)!=9:raise ValueError('reference_length')
            session,boot,epoch,op=struct.unpack('<HHIB',p)
            if (session!=self.session or boot!=self.boot or not epoch or op!=1 or self.tracking or abs(self.v)>.01 or abs(self.w)>.015):
                self.rejected+=1;return responses
            if not self.newer(kind,seq):return responses
            if self.reference_bound and epoch!=self.epoch:
                self.rejected+=1;return responses
            if epoch!=self.epoch:self.zero=self.yaw;self.epoch=epoch;self.reference_bound=True
            self.zero_invalid_reason=''
        elif kind in (0x14,0x16):
            if (kind,seq,p) in self.acks:return [self.frame(0x7e,self.acks[(kind,seq,p)])]
            if len(p)!=3:raise ValueError('P5_command_length')
            session,target=struct.unpack('<HB',p)
            accepted=session==self.session and session!=0 and self.newer(kind,seq)
            if accepted:
                if kind==0x14:
                    accepted=0<=target<=5
                    if accepted:self.robot_mode=target;self.stop()
                else:
                    accepted=target in (1,2)
                    if accepted:self.camera=target
            ack=struct.pack('<BBHHH',kind,0 if accepted else 6,seq,session,0)
            if accepted:self.acks[(kind,seq,p)]=ack
            responses.append(self.frame(0x7e if accepted else 0x7f,ack))
        elif kind==0x15:
            self.water_frames+=1
            raise ValueError('FORBIDDEN_SPRAY_COMMAND')
        return responses

    def update(self,now):
        dt=min(.05,max(0,now-self.last));self.last=now
        if now-self.last_command>self.valid:self.stop(2)
        if now-self.last_command>.5:
            self.epoch=0;self.zero_invalid_reason='watchdog_hard_timeout'
        if self.tracking:
            error=self.target-(self.yaw-self.zero) # continuous absolute angle
            self.w=max(-self.limit,min(self.limit,4*error))
        self.x+=self.v*math.cos(self.yaw)*dt;self.y+=self.v*math.sin(self.yaw)*dt;self.yaw+=self.w*dt
        self.ticks_l+=(self.v-self.w*.15)*dt*10000
        self.ticks_r+=(self.v+self.w*.15)*dt*10000

    def feedback(self,now,profile=6):
        stamp=int((now-self.t0)*1000)&0xffffffff
        age=min(65535,max(0,int((now-self.last_command)*1000)))
        mm=lambda v:int(round(v*1000))
        status=1|(0 if self.mode==1 else 1<<17)
        base=struct.pack(p4.BASE_STATE_FORMAT,self.boot,self.session,self.echo,stamp,age,
            mm(self.x),mm(self.y),mm(self.yaw),mm(self.v),0,mm(self.v),mm(self.w),mm(self.v),mm(self.w),
            mm(self.v-self.w*.15),mm(self.v+self.w*.15),int(self.ticks_l),int(self.ticks_r),self.mode,0,status,24000)
        yield self.frame(2,base)
        yield self.frame(0x63,struct.pack(HEADING,self.boot,self.session,self.epoch,stamp,mm(self.target),mm(self.yaw-self.zero),self.echo,age,int(self.tracking),int(bool(self.epoch)),0))
        yield self.frame(3,struct.pack(p5.ULTRASONIC_STATE_FORMAT,stamp,4000,4000,4000,4000,15,15,0,0,0,0,0,1000,1000,600))
        yield self.frame(6,struct.pack('<HHIBBBBH',self.boot,self.session,stamp,self.robot_mode,2 if self.robot_mode else 0,self.camera,4 if self.camera else 0,0))
        # P5 IMU yaw keeps its original wrapped contract. Only P6 0x63 carries
        # the continuous HOME heading; turning must not invalidate legacy IMU.
        yield p5.encode_imu_state(p4,self.tx.get(7,0),stamp,roll_mrad=0,pitch_mrad=0,
            yaw_mrad=mm(math.atan2(math.sin(self.yaw),math.cos(self.yaw))),gyro_z_mrad_s=mm(self.w))
        self.tx[7]=(self.tx.get(7,0)+1)&65535
        if stamp//500!=getattr(self,'last_identity',-1):
            self.last_identity=stamp//500
            yield self.frame(5,struct.pack('<BBBBBHII',profile,0,0,0,1,1,0xeb if profile==6 else 11,0x20261103))


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,required=True);p.add_argument('--peer-port',type=int,required=True)
    p.add_argument('--evidence',type=Path,required=True);p.add_argument('--profile',type=int,choices=(5,6),default=6)
    p.add_argument('--initial-pose',type=float,nargs=3,default=[0.,0.,0.],help='isolated replay initial condition only')
    a=p.parse_args()
    if min(a.port,a.peer_port)<30000 or a.port==20001 or a.peer_port==20001 or a.port==a.peer_port:raise SystemExit('isolated high loopback ports required')
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);sock.bind(('127.0.0.1',a.port));sock.setblocking(False)
    peer=('127.0.0.1',a.peer_port);m=MCU()
    if not all(math.isfinite(v) for v in a.initial_pose) or max(abs(v) for v in a.initial_pose)>100:raise SystemExit('invalid replay initial condition')
    m.x,m.y,m.yaw=a.initial_pose
    a.evidence.parent.mkdir(parents=True,exist_ok=True)
    running=True
    def stop(*_):
        nonlocal running
        running=False
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    with a.evidence.open('w') as log:
        next_send=0.
        while running:
            now=time.monotonic()
            try:
                while True:
                    data,source=sock.recvfrom(4096)
                    if source!=peer:continue
                    try:kind,seq,payload=decode(data)
                    except ValueError as error:
                        m.rejected+=1;log.write(json.dumps(dict(t=now,direction='rejected',reason=str(error),hex=data.hex()))+'\n');continue
                    log.write(json.dumps(dict(t=now,direction='host_to_mcu',hex=data.hex(),kind=kind,seq=seq))+'\n')
                    try:
                        for frame in m.handle(data,now):sock.sendto(frame,peer)
                    except ValueError as error:
                        m.rejected+=1;log.write(json.dumps(dict(t=now,direction='rejected',reason=str(error)))+'\n')
            except BlockingIOError:pass
            m.update(now)
            if now>=next_send:
                for frame in m.feedback(now,a.profile):sock.sendto(frame,peer)
                log.write(json.dumps(dict(t=now,direction='feedback',stamp_ms=int((now-m.t0)*1000)&0xffffffff,boot=m.boot,session=m.session,x=m.x,y=m.y,yaw=m.yaw,v=m.v,w=m.w,tracking=m.tracking,mode=m.mode,epoch=m.epoch,robot_mode=m.robot_mode))+'\n')
                log.flush();next_send=now+.02
            time.sleep(.002)
    sock.close()
    a.evidence.with_suffix('.summary.json').write_text(json.dumps(dict(rejected=m.rejected,water_frames=m.water_frames,pose=[m.x,m.y,m.yaw],source='P6 isolated kinematic MCU fixture')))


if __name__=='__main__':main()
