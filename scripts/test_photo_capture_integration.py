"""Synthetic RGB-D -> installed depth_image_proc -> real capture files, domain 219."""
import os
os.environ['ROS_DOMAIN_ID']='219'
os.environ['ROS_LOCALHOST_ONLY']='1'
from pathlib import Path
import subprocess
import sys
import time
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image,CameraInfo
from diagnostic_msgs.msg import DiagnosticArray,DiagnosticStatus,KeyValue


def main():
    rclpy.init(args=[]);node=Node('photo_synthetic_fixture')
    rgb=node.create_publisher(Image,'/washbot/camera/color/image_raw',10)
    depth=node.create_publisher(Image,'/washbot/camera/aligned_depth_to_color/image_raw',10)
    info=node.create_publisher(CameraInfo,'/washbot/camera/color/camera_info',10)
    diag=node.create_publisher(DiagnosticArray,'/washbot/camera/rgbd_diagnostics',10)
    def publish():
        stamp=node.get_clock().now().to_msg()
        a=Image();a.header.stamp=stamp;a.header.frame_id='synthetic_optical'
        a.width=64;a.height=48;a.encoding='bgr8';a.step=192
        pixels=np.zeros((48,64,3),np.uint8);pixels[:,:,0]=40;pixels[:,:,1]=120;pixels[:,:,2]=220
        a.data=pixels.tobytes();rgb.publish(a)
        b=Image();b.header=a.header;b.width=64;b.height=48;b.encoding='16UC1';b.step=128
        b.data=np.full((48,64),1500,np.uint16).tobytes();depth.publish(b)
        c=CameraInfo();c.header=a.header;c.width=64;c.height=48
        c.k=[60.,0.,32.,0.,60.,24.,0.,0.,1.]
        c.p=[60.,0.,32.,0.,0.,60.,24.,0.,0.,0.,1.,0.];c.d=[0.]*5;c.distortion_model='plumb_bob';info.publish(c)
        d=DiagnosticArray();s=DiagnosticStatus();s.name='washbot_sight/oak_usb2_rgbd'
        s.values=[KeyValue(key='usb_speed',value='SYNTHETIC_NO_DEVICE')];d.status=[s];diag.publish(d)
    node.create_timer(.1,publish)
    root=Path(__file__).resolve().parents[1]/'.git/photo-synthetic-tests'
    root.mkdir(exist_ok=True)
    log=(root/'integration.log').open('w')
    process=subprocess.Popen([sys.executable,str(Path(__file__).with_name('photo_capture_mode.py')),
        '--no-camera','--test-keys','rpcvq','--output-root',str(root)],stdout=log,stderr=subprocess.STDOUT)
    try:
        deadline=time.monotonic()+55
        while process.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.02)
        if process.poll() is None:raise RuntimeError('capture process timeout')
        log.flush()
        if process.returncode:raise RuntimeError((root/'integration.log').read_text())
        latest=max(p for p in root.iterdir() if p.is_dir())
        summary=yaml.safe_load((latest/'session_summary.yaml').read_text())
        assert summary['counts']=={'RGB':2,'PointCloud':2,'Depth':1},summary
        assert not summary['failed_captures'],summary
        for capture in summary['capture_list']:
            assert capture['success']
            for kind in ('rgb','pointcloud','depth'):
                if capture.get(kind+'_stamp') is not None:assert capture[kind+'_stamp']>capture['key_time_ros_ns']
            if capture['time_difference_ms'] is not None:assert capture['time_difference_ms']<=50
        for png in latest.rglob('*.png'):assert cv2.imread(str(png),cv2.IMREAD_UNCHANGED) is not None
        for ply in latest.rglob('*.ply'):assert 'element vertex 3072' in ply.read_text()
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
        assert not node.get_publishers_info_by_topic('/cmd_vel_real_test')
        assert 'photo_depth_to_cloud' not in node.get_node_names()
        assert 'photo_synthetic_fixture' in node.get_node_names()
        print('PASS: R/P/C/V/Q; RGB=2 cloud=2 depth=1; post-key stamps; PNG/PLY readable; owned converter removed; fixture preserved; no motion publisher')
        print('SYNTHETIC ONLY: '+str(latest))
    finally:
        if process.poll() is None:process.terminate();process.wait(timeout=8)
        log.close();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
