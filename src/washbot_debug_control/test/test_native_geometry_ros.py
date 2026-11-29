"""Opt-in integration: explicit isolated DDS domain, genuine ROS message types."""
import json
import os
from pathlib import Path
import threading
import time
import pytest
from washbot_debug_control.camera import measure
from washbot_debug_control.session.manifest import SessionStore

pytestmark=pytest.mark.skipif(os.environ.get('WASHBOT_V2_ROS_TEST')!='1',reason='explicit isolated ROS test opt-in required')


@pytest.fixture
def fixture_node(monkeypatch,registry):
    assert os.environ.get('ROS_DOMAIN_ID')=='187' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    monkeypatch.setenv('WASHBOT_VISION_GEOMETRY_ROS_DOMAIN_ID','187')
    monkeypatch.setenv('WASHBOT_SEMANTIC_DOMAIN_ID','187')
    monkeypatch.setenv('WASHBOT_SEMANTIC_REAL','0')
    monkeypatch.setenv('PYTHONPATH',str(registry.root/'src/washbot_debug_control')+os.pathsep+os.environ.get('PYTHONPATH',''))
    ctx=Context();rclpy.init(context=ctx)
    node=Node('native_geometry_fixture',context=ctx)
    try:yield node
    finally:node.destroy_node();ctx.shutdown()


def run(registry,tmp_path,mode,inputs=None):
    session=measure(SessionStore(tmp_path),registry,(inputs or {}).get('arguments',[]),start_camera=False)
    assert session.state.value=='CLEANED'
    return session,tmp_path/session.session_id


def test_mount_missing_data_cleans_owned_worker(registry,tmp_path,fixture_node):
    session,folder=run(registry,tmp_path,'32.8',{'arguments':['--timeout','.5']})
    assert session.result=='READINESS_FAILED'
    report=json.loads((folder/'geometry-result.json').read_text())
    assert 'TimeoutError' in report['error'] and report['status']=='FAIL'
    assert all(p['state']=='exited' for p in session.processes)


def test_mount_real_ros_interface_original_math_and_artifacts(registry,tmp_path,fixture_node):
    from sensor_msgs.msg import Image,CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    import numpy as np
    pubs=[fixture_node.create_publisher(typ,topic,qos_profile_sensor_data) for typ,topic in (
        (Image,'/washbot/camera/color/image_raw'),(Image,'/washbot/camera/aligned_depth_to_color/image_raw'),
        (CameraInfo,'/washbot/camera/color/camera_info'))]
    rgb=Image();rgb.height=48;rgb.width=64;rgb.encoding='bgr8';rgb.step=64*3;rgb.data=bytes(48*64*3)
    depth=Image();depth.height=48;depth.width=64;depth.encoding='16UC1';depth.step=64*2
    depth.data=np.full((48,64),2000,dtype=np.uint16).tobytes()
    info=CameraInfo();info.height=48;info.width=64;info.k=[40.,0.,32.,0.,40.,24.,0.,0.,1.]
    done=threading.Event()
    def publish():
        while not done.is_set():
            stamp=fixture_node.get_clock().now().to_msg()
            for p,msg in zip(pubs,(rgb,depth,info)):
                msg.header.stamp=stamp;msg.header.frame_id='isolated_camera_optical';p.publish(msg)
            done.wait(.1)
    worker=threading.Thread(target=publish);worker.start()
    try:session,folder=run(registry,tmp_path,'32.8',{'arguments':['--timeout','8']})
    finally:done.set();worker.join()
    assert session.result=='COMPLETED',session.failure_reason
    report=json.loads((folder/'geometry-result.json').read_text())
    assert report['status']=='ESTIMATE_ONLY' and report['hardware_acceptance']=='NOT_TESTED'
    assert abs(report['estimate']['plane']['origin_distance_m']-2.)<.001
    assert report['algorithm_parameters']['ransac_iterations']==500
    assert len(report['outputs'])==8 and len(session.artifacts)==9
    assert all(v['count']==1 and v['freshness']=='NOT_VERIFIED' for v in report['samples'].values())
    assert all(p['state']=='exited' for p in session.processes)




def test_mount_bad_geometry_is_not_silently_accepted(registry,tmp_path,fixture_node):
    from sensor_msgs.msg import Image,CameraInfo
    from rclpy.qos import qos_profile_sensor_data
    pubs=[fixture_node.create_publisher(typ,topic,qos_profile_sensor_data) for typ,topic in (
        (Image,'/washbot/camera/color/image_raw'),(Image,'/washbot/camera/aligned_depth_to_color/image_raw'),
        (CameraInfo,'/washbot/camera/color/camera_info'))]
    rgb=Image();rgb.height=48;rgb.width=64;rgb.encoding='bgr8';rgb.step=192;rgb.data=bytes(48*192)
    depth=Image();depth.height=48;depth.width=64;depth.encoding='16UC1';depth.step=128;depth.data=bytes(48*128)
    info=CameraInfo();info.height=48;info.width=64;info.k=[40.,0.,32.,0.,40.,24.,0.,0.,1.]
    done=threading.Event()
    def publish():
        while not done.is_set():
            stamp=fixture_node.get_clock().now().to_msg()
            for pub,msg in zip(pubs,(rgb,depth,info)):
                msg.header.stamp=stamp;msg.header.frame_id='isolated_invalid_depth';pub.publish(msg)
            done.wait(.1)
    thread=threading.Thread(target=publish);thread.start()
    try:session,folder=run(registry,tmp_path,'32.8',{'arguments':['--timeout','4']})
    finally:done.set();thread.join()
    report=json.loads((folder/'geometry-result.json').read_text())
    assert session.result=='READINESS_FAILED' and report['status']=='FAIL'
    assert report['rejected_frames'] and all('sampling: 0' in r['reason'] for r in report['rejected_frames'])
    assert not session.artifacts
    assert all(p['state']=='exited' for p in session.processes)
