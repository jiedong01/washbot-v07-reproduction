"""Private feedback snapshot integrity and unmodified source-time regression."""
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace
import pytest

ROOT=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(ROOT/'src/washbot_debug_control'),str(ROOT/'src/washbot_mapping'),str(ROOT/'src/washbot_decision')]
from washbot_debug_control.dual_bay_feedback import Snapshot,HEADER,SIZE


def test_snapshot_rejects_torn_corrupt_and_oversized_frames():
    cache=Snapshot();path=cache.path
    try:
        assert cache.read() is None
        data={'base':{'received_monotonic_ns':123,'cdr':'010203'}}
        cache.write(data);assert cache.read()[1]==data
        cache.memory[HEADER]^=1;assert cache.read() is None
        cache.write(data);cache.memory[:4]=struct.pack('<I',3)
        assert cache.read() is None
        with pytest.raises(ValueError,match='too large'):cache.write({'too_large':'x'*SIZE})
    finally:cache.close()
    assert not path.exists()


def test_receiver_attach_keeps_private_owner_and_original_receive_time():
    owner=Snapshot();writer=Snapshot(owner.path)
    try:
        writer.write({'base':{'received_monotonic_ns':123,'cdr':'010203'}})
        assert owner.read()[1]['base']['received_monotonic_ns']==123
        writer.close();assert owner.path.exists()
        with pytest.raises(ValueError,match='private feedback'):Snapshot('/tmp/other')
    finally:owner.close()


def test_refresh_preserves_cdr_acquisition_and_receipt_age_on_repeated_snapshots():
    from rclpy.serialization import serialize_message
    from washbot_msgs.msg import BaseState,HeadingState
    from washbot_debug_control.dual_bay_ros import Runtime
    cache=Snapshot();received=time.monotonic_ns()-190_000_000
    base=BaseState();base.header.stamp.sec=99;base.header.stamp.nanosec=810_000_000
    base.stamp_ms=12345;base.vx_actual_mm_s=17
    heading=HeadingState();heading.header=base.header;heading.stamp_ms=12345
    heading.epoch_echo=7;heading.host_zero_valid=True;heading.mcu_zero_valid=True;heading.identity_admitted=True
    rows={key:dict(received_monotonic_ns=received,cdr=serialize_message(msg).hex()) for key,msg in [('base',base),('heading',heading)]}
    rt=SimpleNamespace(feedback_cache=cache,feedback_generation=0,feedback_received={},
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=100_000_000_000)))
    rt.heading_feedback=lambda msg:Runtime.heading_feedback(rt,msg)
    try:
        cache.write(rows);Runtime.refresh_feedback(rt)
        assert rt.base.stamp_ms==12345 and rt.base.vx_actual_mm_s==17
        assert rt.p6['acquisition_ns']==99_810_000_000 and rt.p6['epoch']==7
        assert rt.base_at==rt.p6_at==received/1e9
        cache.write(rows);Runtime.refresh_feedback(rt)
        assert rt.base_at==rt.p6_at==received/1e9  # a timer/cache read cannot renew receipt age
        assert time.monotonic()-rt.p6_at>=.19
    finally:cache.close()


@pytest.mark.parametrize('fresh_arrived',[True,False])
def test_health_rechecks_real_source_after_slow_projection_and_still_rejects_stream_loss(monkeypatch,fresh_arrived):
    from washbot_debug_control.dual_bay_ros import Runtime
    import washbot_debug_control.dual_bay_ros as module
    clock={'t':10.};reads=[]
    monkeypatch.setattr(module.time,'monotonic',lambda:clock['t'])
    thread=SimpleNamespace(is_alive=lambda:True)
    rt=SimpleNamespace(phase='COVERAGE',feedback_cache=object(),thread=thread,feedback_thread=thread,
        base_at=10.,p6_at=10.,p6=dict(zero_valid=True,acquisition_ns=10_000_000_000),link=None,odom=object(),
        supervisor=SimpleNamespace(status=lambda:[]),event=lambda *a,**k:None,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(clock['t']*1e9))),
        get_publishers_info_by_topic=lambda _:[SimpleNamespace(node_name='motion_gate')],check_tf_owners=lambda:None)
    def refresh():
        reads.append(clock['t'])
        if fresh_arrived and len(reads)==2:
            # Explicit fixture: a genuinely newer source sample arrived while
            # projection ran. In the loss case the old receipt/stamp remain.
            rt.base_at=rt.p6_at=10.22;rt.p6['acquisition_ns']=10_220_000_000
    rt.refresh_feedback=refresh
    rt.observe_ground_paint=lambda:clock.update(t=10.22)
    if fresh_arrived:Runtime.health(rt)
    else:
        with pytest.raises(RuntimeError,match='P6_feedback_or_HOME_zero_lost'):Runtime.health(rt)
    assert reads==([10.,10.22] if fresh_arrived else [10.,10.22,10.22])


@pytest.mark.parametrize('newer_source_available',[True,False])
def test_decode_preemption_can_only_use_an_already_received_fresh_sample(monkeypatch,newer_source_available):
    from washbot_debug_control.dual_bay_ros import Runtime
    import washbot_debug_control.dual_bay_ros as module
    clock={'t':10.};calls=[];thread=SimpleNamespace(is_alive=lambda:True)
    monkeypatch.setattr(module.time,'monotonic',lambda:clock['t'])
    rt=SimpleNamespace(phase='SERVICE',feedback_cache=object(),thread=thread,feedback_thread=thread,
        base_at=10.,p6_at=10.,p6=dict(zero_valid=True,acquisition_ns=10_000_000_000),link=None,odom=object(),
        supervisor=SimpleNamespace(status=lambda:[]),event=lambda *a,**k:None,
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(clock['t']*1e9))),
        get_publishers_info_by_topic=lambda _:[SimpleNamespace(node_name='motion_gate')],check_tf_owners=lambda:None)
    def refresh():
        calls.append(clock['t'])
        if len(calls)==2:clock['t']=10.26  # test-injected deserialization preemption
        elif len(calls)==3 and newer_source_available:
            rt.base_at=rt.p6_at=10.25;rt.p6['acquisition_ns']=10_250_000_000
    rt.refresh_feedback=refresh
    if newer_source_available:Runtime.health(rt)
    else:
        with pytest.raises(RuntimeError,match='P6_feedback_or_HOME_zero_lost'):Runtime.health(rt)
    assert len(calls)==3 and clock['t']==10.26  # no waiting/grace period for lost data


def test_pose_check_uses_nav2_common_tf_time_instead_of_mixed_odometry_and_map_epochs():
    import math
    from geometry_msgs.msg import TransformStamped
    from washbot_debug_control.dual_bay_ros import Runtime
    message=TransformStamped();message.transform.translation.x=1.;message.transform.translation.y=3.
    message.transform.rotation.z=math.sin(math.pi/4);message.transform.rotation.w=math.cos(math.pi/4)
    calls=[]
    def lookup(target,source,stamp):
        calls.append((target,source));return message
    # The direct coherent TF gives map pose(1,3,pi/2), HOME=(1,2,pi/2).
    # No pose should be synthesized from a newer, different-epoch odom object.
    rt=SimpleNamespace(odom=object(),home_odom=(0.,0.,0.),tf=SimpleNamespace(lookup_transform=lookup),map_home=lambda:(1.,2.,math.pi/2))
    assert Runtime.local_pose(rt)==pytest.approx((1.,0.,0.))
    assert calls==[('map','base_footprint')]


def test_optimized_map_graph_moves_home_and_bay_goals_without_changing_the_anchor():
    from geometry_msgs.msg import Pose
    from rtabmap_msgs.msg import MapGraph
    from washbot_debug_control.dual_bay_ros import Runtime
    from washbot_debug_control.dual_bay_core import transform
    import math
    home=(2.,3.,.5);keyframe=(1.,1.,.1);correction=(.3,-.4,.2)
    def pose(value):
        p=Pose();p.position.x,p.position.y=value[:2]
        p.orientation.z=math.sin(value[2]/2);p.orientation.w=math.cos(value[2]/2)
        return p
    rt=SimpleNamespace(home_odom=home,home_anchor=None,anchor_id=None,anchor_offset=None,
                       event=lambda *a,**k:None)
    rt.map_home=lambda:rt.home_anchor if rt.home_anchor is not None else home
    graph=MapGraph();graph.poses_id=[1,2];graph.poses=[pose(keyframe),pose((20.,20.,0.))]
    Runtime.map_graph(rt,graph)
    assert rt.anchor_id==1 and rt.home_anchor==pytest.approx(home)
    graph.poses=[pose(transform(keyframe,correction)),pose((20.,20.,0.))]
    Runtime.map_graph(rt,graph)
    assert rt.anchor_id==1 and rt.home_anchor==pytest.approx(transform(home,correction))
    bay_goal=(3.,-2.,1.)
    assert transform(bay_goal,rt.home_anchor)==pytest.approx(transform(transform(bay_goal,home),correction))
