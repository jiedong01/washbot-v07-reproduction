"""Read-only ROS feedback receiver, isolated from mapping's Python GIL.

CDR bytes and original acquisition/receive times are preserved. The private RAM
snapshot is never a motion interface and never makes an old sample fresh.
"""
import hashlib
import json
import mmap
import os
from pathlib import Path
import struct
import tempfile
import time

SIZE=32768
HEADER=40  # generation:uint32, length:uint32, SHA256:32 bytes


def digest_snapshot(payload):
    # hashlib releases the GIL for updates >=2048 bytes. Keep this bounded
    # 32KiB safety snapshot read local instead of yielding to image conversion
    # halfway through acquiring it. The digest/wire format is unchanged.
    digest=hashlib.sha256()
    for offset in range(0,len(payload),1024):digest.update(payload[offset:offset+1024])
    return digest.digest()


class Snapshot:
    def __init__(self,path=None):
        self.owner=path is None
        if self.owner:
            fd,name=tempfile.mkstemp(prefix='washbot-dual-feedback-',dir='/dev/shm')
            self.path=Path(name);os.ftruncate(fd,SIZE)
        else:
            self.path=Path(path)
            if self.path.parent!=Path('/dev/shm') or not self.path.name.startswith('washbot-dual-feedback-'):
                raise ValueError('private feedback RAM path required')
            fd=os.open(self.path,os.O_RDWR|os.O_NOFOLLOW)
        try:
            status=os.fstat(fd)
            if status.st_uid!=os.getuid() or status.st_mode&0o077 or status.st_size!=SIZE:
                raise ValueError('feedback snapshot owner/permissions/size')
            self.memory=mmap.mmap(fd,SIZE)
        finally:os.close(fd)
        self.generation=0

    def write(self,data):
        payload=json.dumps(data,separators=(',',':')).encode()
        if len(payload)>SIZE-HEADER:raise ValueError('feedback snapshot too large')
        self.generation=(self.generation+2)&0xffffffff or 2
        self.memory[0:4]=struct.pack('<I',self.generation-1)
        self.memory[4:HEADER]=struct.pack('<I',len(payload))+hashlib.sha256(payload).digest()
        self.memory[HEADER:HEADER+len(payload)]=payload
        self.memory[0:4]=struct.pack('<I',self.generation)

    def read(self):
        first=struct.unpack('<I',self.memory[:4])[0]
        if first==0 or first&1:return None
        length=struct.unpack('<I',self.memory[4:8])[0]
        if not 0<length<=SIZE-HEADER:return None
        digest=bytes(self.memory[8:HEADER]);payload=bytes(self.memory[HEADER:HEADER+length])
        if struct.unpack('<I',self.memory[:4])[0]!=first or digest_snapshot(payload)!=digest:return None
        try:return first,json.loads(payload)
        except (ValueError,UnicodeError):return None

    def close(self):
        self.memory.close()
        if self.owner:self.path.unlink(missing_ok=True)


def main():
    import argparse
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    from rclpy.serialization import serialize_message
    from nav_msgs.msg import Odometry
    from washbot_msgs.msg import BaseState,HeadingState
    parser=argparse.ArgumentParser();parser.add_argument('snapshot');args=parser.parse_args()
    cache=Snapshot(args.snapshot);rclpy.init();node=Node('dual_bay_feedback_reader');latest={}
    def receive(key,message):
        received=time.monotonic_ns()
        latest[key]=dict(received_monotonic_ns=received,cdr=serialize_message(message).hex())
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    for key,typ,topic in [('base',BaseState,'/base/state'),('heading',HeadingState,'/base/p6_heading_state'),
                          ('odom',Odometry,'/odom')]:
        node.create_subscription(typ,topic,lambda msg,key=key:receive(key,msg),qos)
    node.create_timer(.02,lambda:cache.write(latest))
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        cache.close()


if __name__=='__main__':main()
