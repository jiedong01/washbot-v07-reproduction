#!/usr/bin/env python3
"""Mode 51: manual photo capture; default is camera-only and no motion writer."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timezone
import dataclasses
import fcntl
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from nav_msgs.msg import Odometry
from diagnostic_msgs.msg import DiagnosticArray
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions

from photo_capture.storage import stamp_ns, fresh_frames, select_pair, save_capture, atomic_yaml

WS=Path(os.environ.get('WS_DIR','/home/sunrise/ros2_ws')).resolve()
RGB='/washbot/camera/color/image_raw'
DEPTH='/washbot/camera/aligned_depth_to_color/image_raw'
INFO='/washbot/camera/color/camera_info'
CLOUD='/washbot/photo/points'


def utc(): return datetime.now(timezone.utc).isoformat()


def camera_worker(path):
    from washbot_sight.geometry.oak_usb2_rgbd_node import OakUsb2RgbdNode
    config=WS/'src/washbot_sight/config/oak_usb2_rgbd.yaml'
    rclpy.init(args=['--ros-args','--params-file',str(config)])
    node=None
    try:
        node=OakUsb2RgbdNode()
        c=dataclasses.asdict(node.calibration)
        c['transform_rgb_from_depth']=node.calibration.transform_rgb_from_depth.tolist()
        c.update(usb_speed=node.usb_speed,aligned=True,
                 config_file=str(config),
                 source='OAK EEPROM; CAM_B to CAM_A translation converted cm to m')
        atomic_yaml(Path(path),c)
        rclpy.spin(node)
    finally:
        if node is not None: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


class CaptureNode(Node):
    def __init__(self,args):
        super().__init__('washbot_photo_capture')
        self.frames={k:deque(maxlen=8) for k in ('rgb','depth','pointcloud')}
        self.info=None; self.odom=None; self.camera={}; self.args=args
        for kind,topic,typ in [('rgb',args.rgb_topic,Image),('depth',args.depth_topic,Image),
                               ('pointcloud',args.cloud_topic,PointCloud2)]:
            self.create_subscription(typ,topic,lambda m,k=kind:self.frames[k].append((time.monotonic(),m)),qos_profile_sensor_data)
        self.create_subscription(CameraInfo,args.info_topic,lambda m:setattr(self,'info',m),qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',lambda m:setattr(self,'odom',(time.monotonic(),m)),qos_profile_sensor_data)
        self.create_subscription(DiagnosticArray,'/washbot/camera/rgbd_diagnostics',self.diagnostics,10)
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)

    def diagnostics(self,message):
        for status in message.status:
            if status.name=='washbot_sight/oak_usb2_rgbd':
                self.camera.update({v.key:v.value for v in status.values})
                self.camera['driver_status']=status.message

    def ready(self,kind):
        rows=self.frames[kind]
        if not rows: return False
        received,m=rows[-1]
        age=(self.get_clock().now().nanoseconds-stamp_ns(m))/1e9
        return time.monotonic()-received<1 and -.02<=age<1

    def metadata(self,messages,request,motion,calibration):
        result={'host_time':request['host_time'],'key_time_ros_ns':request['ros'],
                'rgb_stamp':None,'depth_stamp':None,'pointcloud_stamp':None,
                'time_difference_ms':None,'robot_odom_pose':None,
                'linear_command':0.0,'angular_command':0.0,
                'camera_info':dict(self.camera),'aligned':False,
                'timestamp_policy':'existing OAK driver publishes RGB and aligned depth with paired RGB acquisition stamp; physical pair delta is camera_info.last_pair_delta_ms',
                'intrinsics':None,'extrinsics':calibration or {'available':False,'reason':'driver does not republish EEPROM extrinsics'},
                'tf_pose':None,'topics':{'rgb':self.args.rgb_topic,'depth':self.args.depth_topic,'pointcloud':self.args.cloud_topic}}
        if motion:
            result['linear_command'],result['angular_command']=motion.control.command()
        if self.odom and time.monotonic()-self.odom[0]<.5:
            m=self.odom[1]; p=m.pose.pose.position; q=m.pose.pose.orientation
            result['robot_odom_pose']={'x':p.x,'y':p.y,'yaw':math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)),
                                       'frame_id':m.header.frame_id,'stamp':stamp_ns(m)}
        if self.info:
            result['intrinsics']={'k':list(self.info.k),'p':list(self.info.p),'d':list(self.info.d),
                                   'distortion_model':self.info.distortion_model,'frame_id':self.info.header.frame_id,
                                   'width':self.info.width,'height':self.info.height}
        if 'rgb' in messages and 'pointcloud' in messages:
            result['time_difference_ms']=abs(stamp_ns(messages['rgb'])-stamp_ns(messages['pointcloud']))/1e6
        anchor=messages.get('pointcloud',next(iter(messages.values())))
        # Metadata depth must also be a fresh post-key sample.
        depths=fresh_frames(self.frames['depth'],request['ros'],request['mono'],self.get_clock().now().nanoseconds)
        if depths:
            depth=min(depths,key=lambda m:abs(stamp_ns(m)-stamp_ns(anchor)))
            if abs(stamp_ns(depth)-stamp_ns(anchor))<=self.args.sync_ms*1e6:
                result['depth_stamp']=stamp_ns(depth); result['depth_frame_id']=depth.header.frame_id
                result['aligned']=bool(self.args.depth_topic==DEPTH and self.info and
                    depth.header.frame_id==self.info.header.frame_id and
                    (depth.width,depth.height)==(self.info.width,self.info.height))
        try:
            t=self.tf.lookup_transform('base_link',anchor.header.frame_id,Time.from_msg(anchor.header.stamp))
            result['tf_pose']={'target':'base_link','source':anchor.header.frame_id,
                'translation':[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],
                'rotation_xyzw':[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w]}
        except Exception: pass
        return result


class Session:
    def __init__(self,args):
        self.args=args
        self.path=Path(args.output_root).resolve()/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        for sub in ('rgb','pointcloud','depth','metadata'): (self.path/sub).mkdir(parents=True)
        self.started=utc(); self.records=[]; self.failed=[]; self.children=[]; self.logs=[]
        self.lock=None; self.notice='camera-only'; self.stop_status='NOT_APPLICABLE_NO_MOTION_WRITER'

    def start_child(self,command,name):
        log=(self.path/'metadata'/(name+'.log')).open('w')
        self.logs.append(log)
        process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
        self.children.append(process)
        return process

    def stop_children(self):
        for process in reversed(self.children):
            if process.poll() is None:
                process.terminate()
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired: process.kill(); process.wait()
        for log in self.logs: log.close()
        if self.lock: self.lock.close()

    def summary(self,node):
        files={kind:sorted(str(p) for p in (self.path/kind).iterdir() if p.is_file() and '.tmp' not in p.name)
               for kind in ('rgb','pointcloud','depth')}
        counts={'RGB':len(files['rgb']), 'PointCloud':sum(p.endswith('.ply') for p in files['pointcloud']),
                'Depth':len(files['depth'])}
        data={'session_start':self.started,'session_end':utc(),'save_path':str(self.path),
              'counts':counts,'capture_list':self.records,'failed_captures':self.failed,
              'camera_info':node.camera if node else {},'files':files,'exit_stop':self.stop_status}
        atomic_yaml(self.path/'session_summary.yaml',data)
        return data

    def report(self,node):
        data=self.summary(node)
        print('\n================================\nPHOTO MODE FINISHED\n================================')
        for kind,count in data['counts'].items(): print(kind+' saved: '+str(count))
        print('Session directory:\n'+str(self.path))
        for kind,files in data['files'].items():
            print(kind+': '+str(self.path/kind))
            for path in files: print(path)
        print('Summary: '+str(self.path/'session_summary.yaml'))
        print('Exit stop: '+self.stop_status)
        print('本次实际拍摄文件保存在：'+str(self.path),flush=True)


def spin_for(executor,seconds):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline: executor.spin_once(timeout_sec=.03)


def prepare_camera(session,node,executor):
    spin_for(executor,2)
    if not node.get_publishers_info_by_topic(session.args.cloud_topic):
        candidates=[topic for topic,types in node.get_topic_names_and_types()
                    if 'sensor_msgs/msg/PointCloud2' in types and
                    ('/camera/' in topic or '/oak/' in topic) and node.count_publishers(topic)>0]
        if candidates:
            session.args.cloud_topic=sorted(candidates)[0]
            node.create_subscription(PointCloud2,session.args.cloud_topic,
                lambda m:node.frames['pointcloud'].append((time.monotonic(),m)),qos_profile_sensor_data)
    if not node.get_publishers_info_by_topic(session.args.rgb_topic) and not session.args.no_camera:
        # One new mode may acquire the device; external owners are never killed.
        lock=Path(session.args.output_root).resolve()/'.oak-camera.lock'
        session.lock=lock.open('a')
        try:
            fcntl.flock(session.lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            processes=subprocess.check_output(['ps','-eo','args'],text=True)
            busy=any(('oak_usb2_rgbd_node' in row or 'depthai_ros_driver' in row or '--camera-worker' in row)
                     for row in processes.splitlines())
            if busy: raise RuntimeError('OAK process already owns device; waiting for existing topics')
            session.start_child([sys.executable,str(Path(__file__).resolve()),'--camera-worker',
                                 str(session.path/'metadata'/'camera_calibration.yaml')],'oak')
        except Exception as error: session.notice='CAMERA: '+str(error)
    deadline=time.monotonic()+15
    while time.monotonic()<deadline and not (node.ready('rgb') and node.ready('depth')):
        executor.spin_once(timeout_sec=.05)
    if not (node.ready('rgb') and node.ready('depth')):
        session.notice='CAMERA NOT READY; device/stream error details: '+str(session.path/'metadata/oak.log')
    if not node.get_publishers_info_by_topic(session.args.cloud_topic) and node.ready('depth') and node.ready('rgb'):
        if session.args.depth_topic!=DEPTH or not node.info:
            session.notice='CLOUD unavailable: aligned depth/calibration not verified'
            return
        rgb=node.frames['rgb'][-1][1]; depth=node.frames['depth'][-1][1]
        if not (rgb.header.frame_id==depth.header.frame_id==node.info.header.frame_id and
                rgb.width==depth.width==node.info.width and rgb.height==depth.height==node.info.height):
            session.notice='CLOUD unavailable: frame/shape mismatch'
            return
        session.start_child(['/opt/ros/humble/lib/depth_image_proc/point_cloud_xyzrgb_node','--ros-args',
            '-r','__node:=photo_depth_to_cloud','-p','exact_sync:=true',
            '-r','rgb/image_rect_color:='+session.args.rgb_topic,
            '-r','rgb/camera_info:='+session.args.info_topic,
            '-r','depth_registered/image_rect:='+session.args.depth_topic,
            '-r','points:='+session.args.cloud_topic],'pointcloud')
        deadline=time.monotonic()+8
        while time.monotonic()<deadline and not node.ready('pointcloud'): executor.spin_once(timeout_sec=.05)


def run(args):
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    session=Session(args); node=None; motion=None; attrs=None; future=None
    pool=ThreadPoolExecutor(max_workers=1); executor=SingleThreadedExecutor()
    quitting=False; request=None; sequence=0; last_draw=0
    def stop_signal(*_):
        nonlocal quitting
        quitting=True
        if motion: motion.key(' ')
    signal.signal(signal.SIGINT,stop_signal); signal.signal(signal.SIGTERM,stop_signal)
    try:
        node=CaptureNode(args); executor.add_node(node)
        prepare_camera(session,node,executor)
        node.camera['base_driver_present']='base_driver_node' in node.get_node_names()
        node.camera['motion_authorized']=False
        if args.motion:
            from photo_capture.motion import conflicts,PhotoMotion
            reasons=conflicts(node)
            if reasons: session.notice='MOTION REFUSED: '+'; '.join(reasons)
            elif not sys.stdin.isatty(): session.notice='MOTION REFUSED: interactive authorization required'
            elif input('低速运动需已有安全底盘栈。现场急停可用后输入 PHOTO MOVE；回车仅拍照: ').strip()=='PHOTO MOVE':
                motion=PhotoMotion()
                if not motion.wait_for_link():
                    session.notice='MOTION REFUSED: '+motion.notice
                    motion.zero_burst(); motion.destroy_node(); motion=None
                else:
                    executor.add_node(motion); node.camera['motion_authorized']=True
                    session.notice='motion authorized; hold/repeat WASD, release stops in 0.6s'
        calibration={}
        calibration_path=session.path/'metadata'/'camera_calibration.yaml'
        if calibration_path.exists():
            import yaml
            calibration=yaml.safe_load(calibration_path.read_text())
        scripted=deque(args.test_keys.lower()); next_key=time.monotonic()+.5
        if not args.test_keys:
            if not sys.stdin.isatty(): raise RuntimeError('interactive TTY required')
            attrs=termios.tcgetattr(sys.stdin.fileno()); tty.setcbreak(sys.stdin.fileno())
        print('Session: '+str(session.path),flush=True)
        while not quitting:
            executor.spin_once(timeout_sec=.02)
            if motion and motion._stop_requested: quitting=True; continue
            if future and future.done():
                try:
                    record=future.result(); session.records.append(record)
                    if not record['success']: session.failed.append(record)
                    session.notice=('CAPTURE OK' if record['success'] else 'CAPTURE FAILED')+' #%04d'%record['capture_id']
                except Exception as error:
                    session.failed.append({'capture_id':sequence,'error':str(error)}); session.notice='SAVE FAILED: '+str(error)
                future=None; session.summary(node); next_key=time.monotonic()+.3
            if request:
                fresh={k:fresh_frames(rows,request['ros'],request['mono'],node.get_clock().now().nanoseconds)
                       for k,rows in node.frames.items()}
                selected={}
                if request['key']=='c':
                    pair=select_pair(fresh['rgb'],fresh['pointcloud'],args.sync_ms)
                    if pair: selected={'rgb':pair[0],'pointcloud':pair[1]}
                else:
                    kind={'r':'rgb','p':'pointcloud','v':'depth'}[request['key']]
                    if fresh[kind]: selected={kind:fresh[kind][0]}
                if selected:
                    metadata=node.metadata(selected,request,motion,calibration)
                    future=pool.submit(save_capture,session.path,sequence,selected,metadata); request=None
                elif time.monotonic()-request['mono']>args.capture_timeout:
                    reason='CAPTURE UNSYNC' if request['key']=='c' and fresh['rgb'] and fresh['pointcloud'] else 'CAPTURE TIMEOUT: fresh frame missing'
                    session.failed.append(dict(request,capture_id=sequence,error=reason)); session.notice=reason
                    session.summary(node); request=None; next_key=time.monotonic()+.3
            key=None
            if args.test_keys and not request and not future and scripted and time.monotonic()>=next_key: key=scripted.popleft()
            elif not args.test_keys and select.select([sys.stdin],[],[],0)[0]:
                raw=os.read(sys.stdin.fileno(),1); key=raw.decode(errors='ignore') if raw else 'q'
            if key:
                key=key.lower()
                if key=='q':
                    if motion: motion.key(' ')
                    quitting=True
                elif key in ('r','p','c','v'):
                    if request or future: session.notice='CAPTURE BUSY'
                    else:
                        if motion: motion.key(' ')
                        sequence+=1
                        request={'key':key,'ros':node.get_clock().now().nanoseconds,'mono':time.monotonic(),'host_time':utc()}
                        session.notice='waiting for post-key frame #%04d'%sequence
                elif motion and not (request or future): motion.key(key)
                elif key in 'wasd': session.notice='MOTION LOCKED; use --motion and authorize locally'
            if time.monotonic()-last_draw>.5:
                control=motion.control if motion else None
                line='PHOTO | %s | v=%.3f w=%.2f | RGB=%s DEPTH=%s CLOUD=%s | RGB=%d CLOUD=%d | USB=%s' % (
                    control.motion if control else 'STOP',control.linear_speed if control else .025,
                    control.angular_speed if control else .12,
                    *['READY' if node.ready(k) else 'NOT READY' for k in ('rgb','depth','pointcloud')],
                    len(list((session.path/'rgb').glob('*.png'))),len(list((session.path/'pointcloud').glob('*.ply'))),node.camera.get('usb_speed','UNKNOWN'))
                if args.test_keys: print(line+' | '+session.notice,flush=True)
                else: sys.stdout.write('\033[H\033[2J'+line+'\nW/S A/D SPACE/X stop R=RGB P=cloud C=both V=depth Q=exit\n'+str(session.path)+'\n'+session.notice+'\n'+(motion.notice if motion else '')); sys.stdout.flush()
                last_draw=time.monotonic()
        return 0
    except Exception as error:
        session.failed.append({'error':str(error)}); print('PHOTO ERROR: '+str(error),flush=True)
        return 1
    finally:
        if motion:
            motion.key(' ')
            deadline=time.monotonic()+2; stable_since=None
            while time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.03)
                if motion.stop_confirmed():
                    stable_since=stable_since or time.monotonic()
                    if time.monotonic()-stable_since>.5: break
                else: stable_since=None
            session.stop_status='CONFIRMED' if stable_since and time.monotonic()-stable_since>=.5 else 'ZERO_SENT_STOP_UNCONFIRMED'
            motion.zero_burst(); executor.remove_node(motion); motion.destroy_node()
        if attrs is not None: termios.tcsetattr(sys.stdin.fileno(),termios.TCSADRAIN,attrs)
        if request: session.failed.append(dict(request,capture_id=sequence,error='cancelled on exit'))
        pool.shutdown(wait=True)
        if future:
            try:
                record=future.result(); session.records.append(record)
                if not record['success']: session.failed.append(record)
            except Exception as error: session.failed.append({'capture_id':sequence,'error':str(error)})
        session.stop_children(); session.report(node)
        if node: executor.remove_node(node); node.destroy_node()
        executor.shutdown()
        if rclpy.ok(): rclpy.shutdown()


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--motion',action='store_true',help='request existing gated manual control; requires local confirmation')
    parser.add_argument('--no-camera',action='store_true',help='subscribe only; do not open hardware')
    parser.add_argument('--test-keys',default='',help='unattended capture-only test sequence, e.g. rpcq')
    parser.add_argument('--output-root',default=str(WS/'captures/photo_mode'))
    parser.add_argument('--rgb-topic',default=RGB); parser.add_argument('--depth-topic',default=DEPTH)
    parser.add_argument('--info-topic',default=INFO); parser.add_argument('--cloud-topic',default=CLOUD)
    parser.add_argument('--sync-ms',type=float,default=50.0)
    parser.add_argument('--capture-timeout',type=float,default=5.0)
    parser.add_argument('--camera-worker')
    args=parser.parse_args()
    if args.camera_worker: camera_worker(args.camera_worker); return 0
    if args.test_keys and (args.motion or any(k not in 'rpcvq' for k in args.test_keys.lower()) or not args.test_keys.lower().endswith('q')):
        parser.error('--test-keys allows capture keys only and must end with q; motion forbidden')
    if not 0<args.sync_ms<=200 or not 0<args.capture_timeout<=30: parser.error('invalid capture timing')
    return run(args)


if __name__=='__main__': sys.exit(main())
