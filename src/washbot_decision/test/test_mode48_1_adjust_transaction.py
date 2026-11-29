"""Synthetic plans/odom and mocked publishers only: no DDS, START or hardware."""
from dataclasses import FrozenInstanceError
from types import SimpleNamespace as NS
import math
from unittest.mock import patch
import pytest
from washbot_msgs.msg import BaseState
from washbot_decision.vehicle_geometry_follow import GeometryController, GeometryConfig, Pose, Observation
from washbot_decision.mode48_1_turn import TurnWatch, command_stage
from washbot_decision.mode48_1_monitor import render_status
from test_vehicle_geometry_follow import simple_fit
from test_mode48_1_pause import node, ready, H, CLOCK


def planned():
    g=GeometryController(GeometryConfig(development_mode=True))
    g.last_scan=123
    g._plan_adjust(simple_fit(.304),Pose(0,0,.02),Pose(0,0,.02),10.)
    return g


def fresh(g,t,d=.385,yaw=.02):
    g.update_scan(Observation(int(t*1e9),t,Pose(0,0,yaw),simple_fit(d, .7),False,True))


def test_plan_is_immutable_and_lateral_heading_never_retargets():
    g=planned();p=g.adjust_plan
    with pytest.raises(FrozenInstanceError):p.move_heading=1.
    for i,d in enumerate((.30,.35,.40,.385)):
        t=10.01+i*.01;fresh(g,t,d)
        g.step(Pose(0,0,.02),t)
        assert g.state=='TURN' and g.adjust_plan is p
        assert (g.face_heading,g.move_heading,g.move_distance)==(p.face_heading,p.move_heading,p.move_distance)
        assert g.distance_outside_count==0


def test_turn_completes_only_at_frozen_yaw_and_moves_same_generation():
    g=planned();p=g.adjust_plan
    for i,yaw in enumerate((.02,.2,.4,p.move_heading)):
        t=10.01+i*.02;fresh(g,t,yaw=yaw);v,w=g.step(Pose(0,0,yaw),t)
        if i<3:assert w>0 and g.state=='TURN'
        else:assert (v,w)==(0.,0.) and g.state=='MOVE'
    assert g.adjust_plan is p
    x,y=p.move_distance*math.cos(p.move_heading),p.move_distance*math.sin(p.move_heading)
    fresh(g,10.2);assert g.step(Pose(x,y,p.move_heading),10.2)==(0.,0.)
    assert g.state=='TURN_BACK' and g.adjust_plan.generation==p.generation
    fresh(g,10.22);assert g.step(Pose(x,y,p.face_heading),10.22)==(0.,0.)
    assert g.state=='ADJUST_STOP_AFTER'


@pytest.mark.parametrize('requested,output,applied,actual,reason,stage',[
    (0.,0.,0.,0.,'turn_command_suppressed','B_controller_command_zero'),
    (.12,0.,0.,0.,'turn_command_suppressed','C_adapter_output_zero'),
    (.12,.12,0.,0.,'turn_motion_stalled','D_base_applied_zero'),
    (.12,.12,.12,0.,'turn_motion_stalled','E_actual_near_zero'),
    (.12,.12,.12,.1,'turn_odom_stalled','F_odom_yaw_not_progressing'),
    (.12,.12,None,None,'turn_feedback_unavailable','UNKNOWN_base_feedback_unavailable')])
def test_stall_classification(requested,output,applied,actual,reason,stage):
    w=TurnWatch();cfg=GeometryConfig()
    args=(math.radians(20),requested,output,applied,actual,cfg)
    assert w.update(('TURN',1),0.,0.,*args)==''
    assert w.update(('TURN',1),1.99,0.,*args)==''
    assert w.update(('TURN',1),2.,0.,*args)==reason
    assert command_stage(requested,output,applied,actual,cfg.stopped_w)==stage


def test_progress_and_new_generation_reset_watch_window():
    w=TurnWatch();cfg=GeometryConfig()
    for i in range(100):
        assert w.update(('TURN',1),i*.1,i*.002,.5,.12,.12,.12,.1,cfg)==''
    assert w.update(('TURN',2),10.,.2,.5,.12,.12,.12,0.,cfg)==''
    assert w.elapsed==0.


def test_zero_command_outside_tolerance_cannot_hide_inside_five_degree_band():
    w=TurnWatch();cfg=GeometryConfig()
    args=(math.radians(3),0.,0.,0.,0.,cfg)
    assert w.update(('TURN',1),0.,0.,*args)==''
    assert w.update(('TURN',1),2.,0.,*args)=='turn_command_suppressed'


def test_turn_ultrasonic_pause_still_discards_plan():
    n=node('TURN');n.geometry=planned()
    n._base_link.safety_state=2;n._base_link.status_flags=1 << 5
    with patch(CLOCK,return_value=10.1):n._latch('protocol5_safety_inhibit')
    assert n.geometry.state=='WAIT_RECOVERY' and n.geometry.adjust_plan is None
    assert n.recovery.reason=='ultrasonic_hard_stop'
    H.assert_zero(n)


@pytest.mark.parametrize('reason',['odom_header_age','scan_stale','link_timestamp_backwards','lidar_collision','motion_allow_revoked','turn_command_suppressed','turn_motion_stalled'])
def test_pause_invalidates_plan_generation_and_replans(reason):
    n=node('TURN');n.geometry=planned();old=n.geometry.adjust_plan
    with patch(CLOCK,return_value=10.1):n._latch(reason)
    assert n.geometry.state=='WAIT_RECOVERY' and n.geometry.adjust_plan is None
    H.assert_zero(n);ready(n,10.2);n._advance_recovery(10.2)
    assert n.geometry.state=='ADJUST_STOP' and n.geometry.adjust_plan is None
    n.geometry._plan_adjust(simple_fit(.29),Pose(0,0,.1),Pose(0,0,.1),10.6)
    assert n.geometry.adjust_plan.generation>old.generation


def test_adapter_stall_publishes_zero_and_dumps_frozen_chain(tmp_path):
    n=node('TURN');n.geometry=planned();n.pose=Pose(0,0,.02)
    m=BaseState();m.header.stamp.sec=10;m.wz_applied_mrad_s=120
    with patch(CLOCK,return_value=10.):n._on_turn_base(m)
    assert not n._inspect_turn(10.,.12,.12)
    m=BaseState();m.header.stamp.sec=12;m.wz_applied_mrad_s=120
    n.get_clock=lambda: NS(now=lambda: NS(nanoseconds=12_000_000_000))
    with patch(CLOCK,return_value=12.):n._on_turn_base(m)
    with patch('pathlib.Path.write_text') as dump:
        assert n._inspect_turn(12.,.12,.12)
        dump.assert_called_once()
    assert n.geometry.state=='WAIT_RECOVERY' and n.geometry.adjust_plan is None
    assert n.recovery.reason=='turn_motion_stalled'
    H.assert_zero(n)
    assert n._turn_chain['turn_chain_stage']=='E_actual_near_zero'


def test_feedback_cache_rejects_duplicate_backwards_stale_and_future():
    n=node();n.get_clock=lambda: NS(now=lambda: NS(nanoseconds=10_000_000_000))
    m=BaseState();m.header.stamp.sec=10
    with patch(CLOCK,return_value=10.):n._on_turn_base(m)
    for sec,ns in [(9,999000000),(9,0),(10,30000000)]:
        bad=BaseState();bad.header.stamp.sec=sec;bad.header.stamp.nanosec=ns
        n._on_turn_base(bad)
        assert n._turn_base is m


def test_monitor_explains_adjust_and_unknown_feedback():
    data=dict(state='TURN',adjust_plan_valid=True,adjust_heading_source='ODOM FALLBACK',
              turn_target_yaw_deg=34.9,turn_current_yaw_deg=16.4,turn_error_deg=18.5,
              turn_cmd_w=.12,turn_output_w=.12,turn_applied_w=None,turn_actual_w=None)
    line=render_status(data)
    for label in ('yaw=+16.4→+34.9','err=+18.5','cmd/out/app/act=+0.120/+0.120/--/--','EDGE：OFF (TURN)','ODOM FALLBACK'):
        assert label in line


def test_plan_generation_mismatch_stops():
    g=planned();g.adjust_plan_generation+=1;fresh(g,10.1)
    assert g.step(Pose(0,0,0),10.1)==(0.,0.)
    assert g.state=='ABORTED' and g.reason=='adjust_plan_invalid'


@pytest.mark.parametrize('w,reason',[(0.,'turn_command_suppressed'),(.12,'turn_motion_stalled')])
def test_control_timer_stall_cannot_remain_turn_until_action_timeout(w,reason):
    n=node('TURN');n.geometry=planned();n.pose=Pose(0,0,.02)
    n.geometry.step=lambda *a,**k:(0.,w)
    with patch('pathlib.Path.write_text'):
        for t in (10.,11.,12.):
            H.refresh(n,t);H.make_fit(n,t)
            n.get_clock=lambda: NS(now=lambda: NS(nanoseconds=int(t*1e9)))
            m=BaseState();m.header.stamp.sec=int(t);m.wz_applied_mrad_s=int(w*1000)
            with patch(CLOCK,return_value=t):n._on_turn_base(m)
            H.tick(n,t)
    assert n.geometry.state=='WAIT_RECOVERY' and n.recovery.reason==reason
    assert n.cmd_pub.publish.call_args.args[0].angular.z==0.
    assert n.geometry.adjust_plan is None


def test_terminal_controller_is_not_relabelled_as_recoverable_stall():
    from washbot_decision.vehicle_lidar_follow import FollowState
    n=node('TURN');n.geometry=planned();n.controller.state=FollowState.ABORTED
    assert n._inspect_turn(10.,0.,0.)
    assert n.geometry.state=='ABORTED' and getattr(n,'recovery',None) is None
