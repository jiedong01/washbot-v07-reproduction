"""Explicit dependency-injection replay of a permanently blocked named point."""
from types import SimpleNamespace
from pathlib import Path
import sys
import pytest
ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT/'src/washbot_debug_control'),str(ROOT/'src/washbot_mapping'),str(ROOT/'src/washbot_decision')]
from washbot_debug_control.dual_bay_ros import Runtime


def test_persistent_block_stops_between_finite_replans_keeps_completed_names():
    events=[];stops=[];attempts=[]
    def go(*_,on_done):
        attempts.append(1);on_done(False,'injected_persistent_obstacle')
    rt=SimpleNamespace(simulation=False,completed_points=['inner_end','inner_left_wheel'],
        config={'max_replans':3,'blocked_wait_s':0.},resume=lambda:None,health=lambda:None,
        map_home=lambda:(0,0,0),event=lambda event,**data:events.append((event,data)),
        nav=SimpleNamespace(goto=go),wait=lambda p,*_:p(),stop=lambda:stops.append(1),wait_stopped=lambda:None)
    with pytest.raises(RuntimeError,match='PAUSED_POINT_UNREACHABLE:inner_right_wheel') as e:
        Runtime.goto(rt,(1.,-3.,0.),'inner_right_wheel')
    assert 'inner_left_wheel' in str(e.value) and 'injected_persistent_obstacle' in str(e.value)
    assert len(attempts)==len(stops)==3
    assert len([x for x in events if x[0]=='navigation_blocked'])==3
    assert not any(x[0]=='point_complete' for x in events)


@pytest.mark.parametrize('manager_success,final_state,admitted',[(True,3,True),(False,1,False),(True,2,False)])
def test_navigation_requires_manager_ack_and_actual_active_states(monkeypatch,manager_success,final_state,admitted):
    from nav2_msgs.srv import ManageLifecycleNodes
    import washbot_debug_control.dual_bay_ros as module
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    activated=False;calls=[];events=[];first_reply_lost=True;created=[]
    def call(topic,typ,request=None,timeout=5.):
        nonlocal activated,first_reply_lost
        calls.append(topic)
        if topic.endswith('/manage_nodes'):
            assert len(calls)==12 and request.command==ManageLifecycleNodes.Request.STARTUP
            activated=True;return SimpleNamespace(success=manager_success)
        if first_reply_lost:
            first_reply_lost=False;raise TimeoutError('injected first read-only reply loss')
        return SimpleNamespace(current_state=SimpleNamespace(id=final_state if activated else 1))
    rt=SimpleNamespace(health=lambda **_:None,call=call,event=lambda event,**_:events.append(event),
        service_client=lambda topic,typ:created.append(topic))
    if admitted:
        Runtime.activate_navigation(rt)
        assert events[-1]=='Nav2_ACTIVE'
    else:
        with pytest.raises(RuntimeError,match='Nav2_'):Runtime.activate_navigation(rt)
        assert 'Nav2_ACTIVE' not in events
    assert created==['/lifecycle_manager_navigation/manage_nodes']
    assert events.count('Nav2_readonly_query_timeout')==1


def test_image_receive_is_not_blocked_by_slow_coverage_computation():
    import threading
    from sensor_msgs.msg import Image,CameraInfo
    from washbot_debug_control.dual_bay_core import CameraFrames
    ext=dict(source='test',translation=[0.,0.,1.],quaternion=[0.,0.,0.,1.])
    camera=CameraFrames({'LEVEL':ext},0.)
    camera.request('LEVEL',1_000_000_000);camera.stable(1_001_000_000,'LEVEL','READY')
    pub=SimpleNamespace(publish=lambda m:None)
    rt=SimpleNamespace(lock=threading.RLock(),image_lock=threading.RLock(),frames={},last_triplet=-1,
        camera=camera,config={'camera_poses':{'LEVEL':ext}},camera_accepted=0,camera_rejections=0,
        rgb=pub,depth=pub,info=pub,broadcaster=SimpleNamespace(sendTransform=lambda m:None),event=lambda *a,**k:None,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1_100_000_000)))
    def receive():
        for key,typ in [('rgb',Image),('depth',Image),('info',CameraInfo)]:
            msg=typ();msg.header.stamp.sec=1;msg.header.stamp.nanosec=50_000_000
            Runtime.image_feedback(rt,key,msg)
    rt.lock.acquire()
    try:
        thread=threading.Thread(target=receive,daemon=True);thread.start();thread.join(.1)
        assert not thread.is_alive() and rt.camera_accepted==1
    finally:rt.lock.release()


def test_new_scan_arriving_during_projection_is_kept_for_next_batch():
    import threading
    from sensor_msgs.msg import LaserScan
    first=LaserScan();first.header.stamp.sec=1
    newest=LaserScan();newest.header.stamp.sec=1;newest.header.stamp.nanosec=100_000_000
    processed=[]
    def project(msg):
        processed.append(msg)
        Runtime.scan_feedback(rt,newest)
        return True
    rt=SimpleNamespace(home_odom=(0,0,0),scan_queue=[first],scan_queue_lock=threading.Lock(),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1_200_000_000)),scan_project=project)
    Runtime.drain_scans(rt)
    assert processed==[first] and rt.scan_queue==[newest]


def test_optional_ground_paint_cannot_swallow_session_interruption():
    from washbot_debug_control.model import ControlError,FailureCode
    def interrupted(*args):
        raise ControlError(FailureCode.USER_ABORT,'Received SIGINT')
    rt=SimpleNamespace(camera=SimpleNamespace(pose='DOWN',resume_ns=1_000_000_000),latest_images=(1_050_000_000,{},{}),
        ground_paint=SimpleNamespace(last_stamp=0),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1_100_000_000)),
        acquisition_pose=interrupted,event=lambda *args,**kwargs:pytest.fail('interruption was swallowed'))
    with pytest.raises(ControlError,match='Received SIGINT'):
        Runtime.observe_ground_paint(rt)


@pytest.mark.parametrize('method',['observe_ground_paint','detect_vehicles'])
def test_semantic_consumers_reject_previous_detent_cached_images(method):
    rt=SimpleNamespace(camera=SimpleNamespace(pose='DOWN',resume_ns=2**63-1),
        latest_images=(1_050_000_000,{},{}))
    assert getattr(Runtime,method)(rt) in (None,[])


def test_new_stale_frame_clears_previous_detection_cache(monkeypatch):
    import types
    package=types.ModuleType('washbot_vehicle_detector');module=types.ModuleType('washbot_vehicle_detector.detector')
    module.VehicleDetector=object;package.detector=module
    monkeypatch.setitem(sys.modules,'washbot_vehicle_detector',package)
    monkeypatch.setitem(sys.modules,'washbot_vehicle_detector.detector',module)
    rt=SimpleNamespace(camera=SimpleNamespace(resume_ns=1_000_000_000),latest_images=(2_000_000_000,{},{}),
        detector=object(),detected_stamp=1_500_000_000,detected_result=[{'old_vehicle':True}],
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2_600_000_000)))
    assert Runtime.detect_vehicles(rt)==[]
    assert Runtime.detect_vehicles(rt)==[]


@pytest.mark.parametrize('source_age,admitted',[(-.001,True),(.19,True),(.201,False),(-.021,False)])
def test_feedback_age_is_recomputed_with_bounded_millisecond_clock_mapping(source_age,admitted):
    import time
    now_ns=100_000_000_000
    thread=SimpleNamespace(is_alive=lambda:True)
    rt=SimpleNamespace(phase='WATCH',thread=thread,feedback_thread=thread,
        supervisor=SimpleNamespace(status=lambda:[]),base_at=time.monotonic(),p6_at=time.monotonic(),
        p6=dict(zero_valid=True,fresh=False,acquisition_ns=now_ns-int(source_age*1e9)),
        link=None,odom=object(),event=lambda *a,**k:None,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=now_ns)),
        get_publishers_info_by_topic=lambda _: [SimpleNamespace(node_name='motion_gate')],check_tf_owners=lambda:None)
    if admitted:Runtime.health(rt)
    else:
        with pytest.raises(RuntimeError,match='P6_feedback_or_HOME_zero_lost'):Runtime.health(rt)
