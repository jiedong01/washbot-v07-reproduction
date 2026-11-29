"""Opt-in Humble integration. Fake endpoints only; never load a robot driver."""
import os
import json
import sys
import threading
import time
from pathlib import Path
import pytest

ENABLED = os.environ.get('WASHBOT_V2_ROS_TEST') == '1'
pytestmark = pytest.mark.skipif(not ENABLED, reason='Opt-in isolated ROS: WASHBOT_V2_ROS_TEST=1 required')
if ENABLED:
    if os.environ.get('ROS_DOMAIN_ID') != '187' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Tests require reviewed unused domain 187 and localhost-only communication')
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.qos import QoSProfile, DurabilityPolicy
    from rclpy.action import ActionServer, GoalResponse, CancelResponse
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import PoseArray, Pose, TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from nav2_msgs.action import Wait
    from lifecycle_msgs.srv import GetState
    from slam_toolbox.srv import SerializePoseGraph
    from tf2_ros import StaticTransformBroadcaster
from washbot_debug_control.readiness.ros import RosAdapter
from washbot_debug_control.model import ControlError, FailureCode, CheckResult, CheckStatus, CommandPlan
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.inputs import InputResolver
from washbot_debug_control.artifacts.export import ArtifactExportRunner

NS='/washbot_debug_test'
MAP_NAMES=['/map','/workbay_mapping/state','/slam_toolbox/serialize_map',
           '/washbot/semantic/localize_wheels','/washbot/map/wheel_stop_poses',
           '/washbot/map/wheel_stop_snapshot','/washbot/map/vehicle_envelope']


@pytest.fixture
def server(tmp_path):
    ctx=Context(); rclpy.init(context=ctx)
    node=Node('fake',namespace=NS,context=ctx)
    group=ReentrantCallbackGroup()
    executor=MultiThreadedExecutor(num_threads=3,context=ctx); executor.add_node(node)
    stop=threading.Event()
    spin_errors=[]
    def spin():
        try:
            while not stop.is_set(): executor.spin_once(timeout_sec=.02)
        except Exception as error:
            spin_errors.append(error)
    thread=threading.Thread(target=spin); thread.start()
    actions=[]
    def service(name,callback,typ=Trigger):
        return node.create_service(typ,NS+name,callback,callback_group=group)
    def trigger(req,resp): resp.success=True; resp.message='fake'; return resp
    service('/ok',trigger)
    def reject(req,resp): resp.success=False; return resp
    service('/reject',reject)
    def delayed(req,resp): time.sleep(.7); return trigger(req,resp)
    service('/delayed',delayed)
    def lifecycle(req,resp): resp.current_state.id=3; resp.current_state.label='active'; return resp
    service('/lifecycle/get_state',lifecycle,GetState)
    def action(suffix,mode):
        def execute(handle):
            if mode in ('cancel','cancel_rejected'):
                deadline=time.monotonic()+1.2
                while time.monotonic()<deadline:
                    if handle.is_cancel_requested:
                        handle.canceled(); return Wait.Result()
                    time.sleep(.01)
            handle.succeed(); return Wait.Result()
        a=ActionServer(node,Wait,NS+suffix,execute,callback_group=group,
            goal_callback=lambda request:GoalResponse.REJECT if mode=='reject' else GoalResponse.ACCEPT,
            cancel_callback=lambda handle:CancelResponse.REJECT if mode=='cancel_rejected' else CancelResponse.ACCEPT)
        actions.append(a)
    for mode in ('success','reject','cancel','cancel_rejected'): action('/action_'+mode,mode)
    node.fake_service=service
    try: yield node,tmp_path
    finally:
        # Fake executions have a 1.2 s hard lifetime even if cancel is rejected.
        time.sleep(1.3)
        stop.set(); thread.join(timeout=3)
        assert not thread.is_alive()
        # This ARM Humble version does not join its pool in shutdown(). Queued
        # handlers are not yet counted by its work tracker. Join the fixture's
        # pool before retiring handles, and retrieve every callback exception.
        executor._executor.shutdown(wait=True)
        for future in tuple(executor._futures):
            assert future.done()
            future.result()
        assert executor.shutdown(timeout_sec=3)
        for a in actions:a.destroy()
        node.destroy_node(); ctx.shutdown()
        assert not spin_errors, spin_errors


def test_graph_qos_receive_clock_stale_duplicate_tf_parameters_lifecycle(server):
    node,_=server
    qos=QoSProfile(depth=5)
    pub=node.create_publisher(PoseArray,NS+'/poses',qos)
    msg=PoseArray(); msg.header.stamp.sec=1
    publishing=threading.Event();publishing.set()
    timer=node.create_timer(.03,lambda:pub.publish(msg) if publishing.is_set() else None)
    duplicate=node.create_publisher(PoseArray,NS+'/poses',qos)
    generation=node.create_publisher(String,NS+'/generation',qos)
    current=['boot-A/session-A/1']
    gen_timer=node.create_timer(.03,lambda:generation.publish(String(data=current[0])))
    broadcaster=StaticTransformBroadcaster(node)
    tf=TransformStamped(); tf.header.frame_id='test_map'; tf.child_frame_id='test_base'; tf.transform.rotation.w=1.
    broadcaster.sendTransform(tf)
    with RosAdapter(timeout=1,namespace=NS+'/observer') as ros:
        ros.spin(.6)
        graph=ros.graph()
        assert graph['topics'][NS+'/poses']['publishers']==2
        obs=ros.observe({NS+'/poses':'geometry_msgs/msg/PoseArray'},.25)[NS+'/poses']
        assert obs['samples']>1 and obs['rate_hz']>0
        assert obs['timestamps']['header_stamp_ns']==1000000000
        assert obs['timestamps']['header_age_sec'] is None
        assert obs['timestamps']['use_sim_time'] is False
        assert obs['timeout_clock']=='monotonic'
        publishing.clear()
        ros.spin(.1)
        assert ros.observe({NS+'/poses':'geometry_msgs/msg/PoseArray'},.2)[NS+'/poses']['samples']==0
        assert ros.tf_available([('test_map','test_base'),('absent','test_base')])=={'test_map->test_base':True,'absent->test_base':False}
        assert ros.parameters(NS+'/fake',['use_sim_time'])[0]['bool_value'] is False
        assert ros.lifecycle(NS+'/lifecycle')['id']==3
        a=ros.observe({NS+'/generation':'std_msgs/msg/String'},.15)[NS+'/generation']['message']['data']
        current[0]='boot-A/session-A/2'
        b=ros.observe({NS+'/generation':'std_msgs/msg/String'},.15)[NS+'/generation']['message']['data']
        assert a!=b  # observation only: never certifies a real Protocol5 lease
    # Timers remain owned by the fixture until spinner and executor stop.
    # Canceling a timer already selected by Humble's wait set also races.


def test_services_positive_rejected_absent_timeout_allowlist(server):
    with RosAdapter(timeout=.2,namespace=NS+'/observer') as ros:
        assert ros.call(NS+'/ok','std_srvs/srv/Trigger')['success']
        assert not ros.call(NS+'/reject','std_srvs/srv/Trigger')['success']
        for name,code in [('absent',FailureCode.DEPENDENCY_MISSING),('delayed',FailureCode.TIMEOUT)]:
            with pytest.raises(ControlError) as err:ros.call(NS+'/'+name,'std_srvs/srv/Trigger')
            assert err.value.code==code
        ros.service_allowlist=set()
        with pytest.raises(ControlError,match='allowlist'):ros.call(NS+'/ok','std_srvs/srv/Trigger')


@pytest.mark.parametrize('mode,code',[('success',None),('reject',FailureCode.READINESS_FAILED),
    ('cancel',FailureCode.TIMEOUT),('cancel_rejected',FailureCode.CLEANUP_FAILED),('absent',FailureCode.DEPENDENCY_MISSING)])
def test_fake_actions(server,mode,code):
    with RosAdapter(timeout=.3,namespace=NS+'/observer') as ros:
        if code:
            with pytest.raises(ControlError) as err:
                ros.isolated_action(NS+'/action_'+mode,'nav2_msgs/action/Wait',{},domain_id=187)
            assert err.value.code==code
        else:
            assert ros.action_available(NS+'/action_'+mode,'nav2_msgs/action/Wait')
            ros.isolated_action(NS+'/action_'+mode,'nav2_msgs/action/Wait',{},domain_id=187)


@pytest.mark.parametrize('endpoint,expected',[('ok','COMPLETED'),('reject','READINESS_FAILED')])
def test_shared_runner_real_ros_and_owned_child(server,root,tmp_path,endpoint,expected):
    plan=CommandPlan('isolated','isolated','utility','native_v2',False,(),runtime_supported=True)
    # Resolve typed input before constructing the sole executed argv.
    resolved=InputResolver([{'name':'endpoint','type':'CHOICE','choices':['ok','reject'],'required':True}]).resolve({'endpoint':endpoint}).plain()
    with RosAdapter(timeout=1,namespace=NS+'/runner') as ros:
        def readiness(supervisor):
            value=ros.call(NS+'/'+resolved['endpoint'],'std_srvs/srv/Trigger')
            if not value['success']:raise ControlError(FailureCode.READINESS_FAILED,'Measured fake service rejected')
        result=SessionRunner(SessionStore(tmp_path/'runner')).execute(plan,{},root,{},[],
            [('child',[sys.executable,'-c','import time;time.sleep(10)'])],workload=readiness)
    assert result.result==expected
    assert all(p['state'] in ('stopped','exited') for p in result.processes)
    assert (tmp_path/'runner'/result.session_id/'session.json').is_file()


@pytest.mark.parametrize('completed',[False,True])
def test_export_real_map_saver_fake_serialize_localize(server,root,tmp_path,completed):
    node,_=server
    latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs={name:node.create_publisher(typ,NS+name,latched) for name,typ in [('/map',OccupancyGrid),('/workbay_mapping/state',String),('/washbot/map/wheel_stop_poses',PoseArray),('/washbot/map/wheel_stop_snapshot',String),('/washbot/map/vehicle_envelope',String)]}
    grid=OccupancyGrid();grid.header.frame_id='test_map';grid.info.width=2;grid.info.height=2;grid.info.resolution=.1;grid.info.origin.orientation.w=1.;grid.data=[0,0,0,0]
    pose=PoseArray();pose.header.frame_id='test_map';pose.poses=[Pose()]
    source=tmp_path/'producer';source.mkdir();wheel=source/'wheel.yaml';wheel.write_text('frame_id: test_map\nwheels: []\n')
    state=String(data='COMPLETED' if completed else 'MAPPING')
    def publish():
        pubs['/map'].publish(grid);pubs['/workbay_mapping/state'].publish(state)
        pubs['/washbot/map/wheel_stop_poses'].publish(pose)
        pubs['/washbot/map/wheel_stop_snapshot'].publish(String(data=json.dumps({'snapshot_path':str(wheel)})))
        pubs['/washbot/map/vehicle_envelope'].publish(String(data='{"test_only":true}'))
    timer=node.create_timer(.05,publish)
    def serialize(req,resp):
        p=Path(req.filename).resolve()
        assert p.is_relative_to(tmp_path)
        p.with_suffix('.posegraph').write_bytes(b'FAKE_NOT_FOR_NAVIGATION')
        p.with_suffix('.data').write_bytes(b'FAKE_NOT_FOR_NAVIGATION');resp.result=0;return resp
    node.fake_service('/slam_toolbox/serialize_map',serialize,SerializePoseGraph)
    def localize(req,resp):publish();resp.success=True;return resp
    node.fake_service('/washbot/semantic/localize_wheels',localize)
    class Namespaced:
        def __init__(self,ros):self.ros=ros
        def graph(self):
            d=self.ros.graph()
            return {k:{n[len(NS):]:v for n,v in d[k].items() if n.startswith(NS+'/')} for k in ('topics','services')}
        def observe(self,topics,**kw):
            return {n[len(NS):]:v for n,v in self.ros.observe({NS+n:t for n,t in topics.items()},**kw).items()}
        def call(self,name,typ,fields=None):return self.ros.call(NS+name,typ,fields)
    allowed={(NS+'/slam_toolbox/serialize_map','slam_toolbox/srv/SerializePoseGraph'),(NS+'/washbot/semantic/localize_wheels','std_srvs/srv/Trigger')}
    with RosAdapter(timeout=2,namespace=NS+'/export',service_allowlist=allowed) as ros:
        ros.spin(.6)
        store=SessionStore(tmp_path/'sessions')
        plan=CommandPlan('isolated-export','auto','export','native_v2',False,(),runtime_supported=True)
        session=store.create(plan,{},root,{})
        def export(supervisor):
            check=ArtifactExportRunner(Namespaced(ros))({'map_topic':NS+'/map'},
                {'session':session,'supervisor':supervisor,'directory':store.directory/session.session_id,'snapshot_directory':source})
            session.readiness_results.append(check.to_dict())
            if check.status!=CheckStatus.PASS:raise ControlError(FailureCode.ARTIFACT_INVALID,check.reason)
        result=SessionRunner(store).execute(plan,{},root,{},[],[],workload=export,expected_exits=('map_saver',),session=session)
    assert result.result=='COMPLETED',result.failure_reason
    assert result.readiness_results[-1]['observed']['navigation_ready'] is False
    assert not (tmp_path/'sessions'/result.session_id/'wheel_stops.yaml').exists()
    assert result.readiness_results[-1]['observed']['wheel_stops']=='BLOCKED_UNVERIFIED_TASK_SOURCE'
