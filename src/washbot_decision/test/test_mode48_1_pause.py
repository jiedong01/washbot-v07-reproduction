"""Recovery lifecycle tests: mocked ROS I/O only, never initialize DDS or motors."""
import json
import math
from types import SimpleNamespace
from unittest.mock import patch
import pytest
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from washbot_decision.vehicle_geometry_follow import GeometryConfig, GeometryController, Pose, Observation
from washbot_decision.vehicle_lidar_follow import FollowState
from washbot_decision.mode48_1_recovery import RecoveryGate
from washbot_decision.mode48_1_monitor import render_status
import test_vehicle_geometry_adapter as fixture

CLOCK='washbot_decision.vehicle_geometry_follow_node.time.monotonic'
H=fixture.AdapterTests()

def node(state='FOLLOW'):
    n=fixture.adapter();n.cfg.development_mode=True;n.cfg.pose_sync_tolerance=.3
    n.controller.state=FollowState.FOLLOWING;n.geometry.state=state
    n.geometry.confirmed_corner_count=2;n.geometry.signed_corner_yaw=math.pi
    n.geometry.lap_start_pose=Pose(0,0,0);n.geometry.start_xy=(0,0)
    n.controller.current_tag_id='bay_start'
    return n

def pause(n, reason='odom_header_age', t=10.1):
    with patch(CLOCK,return_value=t):n._latch(reason)
    assert n.geometry.state=='WAIT_RECOVERY'
    H.assert_zero(n)

def ready(n,t=10.2):
    # Inject distinct validated events to isolate the state-machine gate.
    n.input_faults.clear();n.allowed=True
    H.refresh(n,t)
    for i in range(5):n.sync_gate.record(int(t*1e9)+i,True,t)
    for k in n.recovery.required:
        for i in range(n.recovery.required[k]):n.recovery.record(k,int(t*1e9)+i)
    n.geometry.update_scan(Observation(int(t*1e9),t,n.pose,None,False,True,.200))

@pytest.mark.parametrize('reason',['odom_header_age','odom_stale','scan_header_age','scan_stale','scan_odom_unsynchronized','lidar_collision'])
def test_data_and_collision_pause_keep_context_and_require_evidence(reason):
    n=node();pause(n,reason)
    assert n.controller.state==FollowState.FOLLOWING
    assert (n.geometry.confirmed_corner_count,n.geometry.signed_corner_yaw)==(2,math.pi)
    n._advance_recovery(10.11);assert n.geometry.state=='WAIT_RECOVERY'
    ready(n);n._advance_recovery(10.2)
    assert n.geometry.state=='INITIAL_FIT' and n.recovery is None
    assert n.geometry.observation is None
    H.assert_zero(n)
    for t in (10.21,10.55):
        H.refresh(n,t);n.geometry.update_scan(Observation(int(t*1e9),t,n.pose,None,False,True,.200));H.tick(n,t)
    assert n.geometry.state=='FOLLOW'
    assert n.geometry.confirmed_corner_count==2
    H.assert_zero(n)  # First FOLLOW transition is still a zero command.

@pytest.mark.parametrize('state,target',[('FOLLOW','INITIAL_FIT'),('TURN','ADJUST_STOP'),('MOVE','ADJUST_STOP'),('TURN_BACK','ADJUST_STOP'),('FIT_BEFORE','ADJUST_STOP'),('FIT_VERIFY','ADJUST_STOP'),('EDGE_CANDIDATE','INITIAL_FIT'),('EDGE_CONFIRMED','INITIAL_FIT'),('APPROACH_EDGE','INITIAL_FIT'),('EDGE_STOP','INITIAL_FIT'),('CORNER_ARC','RECOVERY_EDGE'),('NEW_FACE_FIT','NEW_FACE_FIT')])
def test_action_cross_product_discards_old_plan(state,target):
    n=node(state);g=n.geometry
    g.move_start=(8,9);g.move_distance=1.;g.arc_start_yaw=2.;g.arc_radius=.3
    g.pending_corner=True;g.arc_yaw_this_corner=math.pi/2;g.new_face_good_scans=1
    g.completion_armed=True
    pause(n);assert g.new_face_good_scans==0
    for t in (10.11,10.12):assert g.step(n.pose,t)==(0.,0.)
    assert g.confirmed_corner_count==2 and g.completion_armed
    ready(n);n._advance_recovery(10.2)
    assert g.state==target
    assert not hasattr(g,'move_start') and not hasattr(g,'arc_start_yaw')
    assert g.arc_radius is None and g.observation is None
    assert g.pending_corner==(state=='NEW_FACE_FIT')
    assert g.new_face_good_scans==0 and g.confirmed_corner_count==2
    if state=='NEW_FACE_FIT':
        assert not g.new_face_scan_ready(1,10.1)
        assert g.arc_yaw_this_corner==math.pi/2
    H.assert_zero(n)

def test_gate_distinct_stamps_and_fail_reset_and_collision_threshold():
    g=RecoveryGate('collision',0,'FOLLOW')
    for k in g.required:
        for _ in range(10):g.record(k,1)
        assert g.counts[k]==1
    assert not g.stable
    for k in ('odom','scan','safety'):
        for s in (2,3):g.record(k,s)
    g.record('collision',2);assert not g.stable
    g.record('collision',3);assert g.stable
    g.fail('scan_delayed');assert not g.stable and g.collision
    g.record('odom',3);assert g.counts['odom']==0
    g.record('odom',4);assert g.counts['odom']==1

@pytest.mark.parametrize('source,counter',[('odom','odom'),('scan','scan'),('link','safety')])
def test_gap_expires_previously_collected_recovery_evidence(source,counter):
    n=node();pause(n);ready(n)
    n.freshness.received[source]=9.
    assert n._recovery_blocker(10.2)
    assert n.recovery.counts[counter]==0
    H.refresh(n,10.21)
    assert n._recovery_blocker(10.21)

def test_emergency_never_auto_resumes_and_early_confirmation_not_sticky():
    n=node();n._base_link.safety_state=5;n._base_link.motion_inhibited=True
    pause(n,'protocol5_safety_inhibit');assert n.recovery.manual
    with patch(CLOCK,return_value=10.1):r=n._on_resume(Trigger.Request(),Trigger.Response())
    assert not r.success and not n.recovery.manual_confirmed
    n._base_link.safety_state=0;n._base_link.motion_inhibited=False
    ready(n);n._advance_recovery(10.2)
    assert n.geometry.state=='WAIT_RECOVERY'
    assert n._waiting_reasons==['emergency_stop_cleared_waiting_manual_resume']
    with patch(CLOCK,return_value=10.2):r=n._on_resume(Trigger.Request(),Trigger.Response())
    assert r.success
    n._advance_recovery(10.2);assert n.geometry.state=='INITIAL_FIT'
    H.assert_zero(n)

def test_emergency_upgrade_and_authorization_loss_cancel_manual_confirmation():
    n=node();pause(n)
    n._base_link.safety_state=5;n._recovery_blocker(10.1)
    assert n.recovery.manual
    n._base_link.safety_state=0;ready(n)
    with patch(CLOCK,return_value=10.2):n._on_resume(Trigger.Request(),Trigger.Response())
    with patch(CLOCK,return_value=10.2):n._on_motion_allow(Bool(data=False))
    assert not n.recovery.manual_confirmed
    n._advance_recovery(10.2);assert n.geometry.state=='WAIT_RECOVERY';H.assert_zero(n)

def test_ultrasonic_requires_new_clear_base_messages():
    n=node();n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_200_000_100));n._base_link.motion_inhibit_reasons=8;n._base_link.motion_inhibited=True
    pause(n,'protocol5_safety_inhibit');assert n.recovery.ultrasonic
    ready(n);n.recovery.counts['safety']=0;n.recovery.stamps['safety']=0
    for i in range(1,4):
        m=type(n._base_link)();m.communication_ready=True;m.transport_connected=True
        m.base_state_fresh=True;m.ultrasonic_state_fresh=True
        m.odom_availability=m.imu_availability=m.ultrasonic_availability=1
        m.header.stamp.sec=10;m.header.stamp.nanosec=200000000+i
        with patch(CLOCK,return_value=10.2):n._on_base_link(m)
        assert n.recovery.counts['safety']==i
        if i<3:assert n._recovery_blocker(10.2)=='ultrasonic_clearing'
    n._advance_recovery(10.2);assert n.geometry.state=='INITIAL_FIT';H.assert_zero(n)

def test_callbacks_reject_old_header_and_count_distinct_fresh_odom():
    n=node();n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=10_300_000_000))
    m=Odometry();m.header.frame_id='odom';m.child_frame_id='base_footprint';m.pose.pose.orientation.w=1.
    m.header.stamp.sec=10
    with patch(CLOCK,return_value=10.3):n._on_odom(m)
    assert n.geometry.state=='WAIT_RECOVERY' and n.recovery.counts['odom']==0
    for i in (1,1,2,3):
        m.header.stamp.nanosec=200000000+i
        with patch(CLOCK,return_value=10.3):n._on_odom(m)
        assert n.recovery.counts['odom']==i
    assert n.geometry.state=='WAIT_RECOVERY';H.assert_zero(n)

def test_real_scan_callback_collision_clear_duplicates_and_sync():
    n=node();n.pose_history.append((10_100_000_000,n.pose));s=H.scan(10_100_000_000);s.ranges=[.02]*181
    with patch(CLOCK,return_value=10.1):n._on_scan(s)
    assert n.geometry.state=='WAIT_RECOVERY' and n.recovery.collision
    with patch(CLOCK,return_value=10.1):n._on_scan(s)
    assert n.recovery.counts['collision']==0
    for i in range(1,6):
        s=H.scan(10_100_000_000+i)
        with patch(CLOCK,return_value=10.1):n._on_scan(s);n._on_scan(s)
        assert n.recovery.counts['collision']==min(3,i)
        assert n.geometry.state=='WAIT_RECOVERY'
    assert n.sync_gate.ready;H.assert_zero(n)

@pytest.mark.parametrize('fault',['odom_jump_or_reset','odom_invalid_or_frame','scan_invalid','action_watchdog','controller_invariant'])
def test_hard_faults_and_operator_abort_remain_terminal(fault):
    n=node();pause(n)
    n._latch(fault);assert n.geometry.state=='ABORTED';H.assert_zero(n)

def test_q_abort_during_pause_and_status():
    n=node();pause(n);n._last_diag=0
    H.tick(n,10.11)
    d=json.loads(n.diagnostics_pub.publish.call_args.args[0].data)
    assert d['state']=='WAIT_RECOVERY' and d['pause_count']==1
    assert d['pause_reason']=='odom_delayed' and d['resume_policy']=='AUTO_RESUME'
    assert 'WAIT_RECOVERY' in render_status(d)
    r=n._on_abort(Trigger.Request(),Trigger.Response())
    assert r.success and n.geometry.state=='ABORTED' and n.controller.state==FollowState.ABORTED
    H.assert_zero(n)


def test_new_face_recovery_requires_two_post_stop_scans_and_commits_once():
    n=node('NEW_FACE_FIT');g=n.geometry
    g.pending_corner=True;g.arc_yaw_this_corner=math.pi/2;g.new_face_good_scans=1
    pause(n);ready(n);n._advance_recovery(10.2)
    assert g.new_face_good_scans==0
    # Establish stopped dwell, then reject a too-short surface.
    for t,span,expected in ((10.21,.1,0),(10.55,.04,0),(10.56,.1,1)):
        o=Observation(int(t*1e9),t,n.pose,None,False,True,.200,segment_span=span)
        g.update_scan(o);assert g.step(n.pose,t)==(0.,0.)
        assert g.new_face_good_scans==expected and g.confirmed_corner_count==2
    assert g.step(n.pose,10.565)==(0.,0.)
    assert g.new_face_good_scans==1  # repeated control timer is not another scan
    g.update_scan(Observation(10_570_000_000,10.57,n.pose,None,False,True,.200,segment_span=.1))
    assert g.step(n.pose,10.57)==(0.,0.)
    assert g.state=='FOLLOW' and g.confirmed_corner_count==3
    assert g.signed_corner_yaw==1.5*math.pi and not g.pending_corner
    g.step(n.pose,10.58);assert g.confirmed_corner_count==3


def test_recovery_edge_never_blindly_continues_partial_arc():
    n=node('CORNER_ARC');pause(n,'lidar_collision');ready(n);n._advance_recovery(10.2)
    g=n.geometry
    for t in (10.3,10.7,11.,15.):
        g.update_scan(Observation(int(t*1e9),t,n.pose,None,False,True,.200))
        assert g.step(n.pose,t)==(0.,0.)
        assert g.state=='RECOVERY_EDGE' and not g.pending_corner
        assert g.confirmed_corner_count==2


def test_paused_nfc_start_cannot_clear_session_or_complete():
    n=node();pause(n)
    assert not H.start(n).success
    from std_msgs.msg import String
    with patch(CLOCK,return_value=10.12):n._on_nfc(String(data='bay_start'))
    assert n.geometry.state=='WAIT_RECOVERY'
    assert n.geometry.confirmed_corner_count==2
    n._publish_vehicle_envelope_once.assert_not_called()
    H.assert_zero(n)


def test_pause_preserves_heading_and_closing_safety_budgets():
    n=node();g=n.geometry
    g.heading_pending_since=8.;g.heading_pending_travel=.19;g.heading_pending_stopped=True
    g.closing_start_time=7.;g.closing_travel=1.2
    pause(n,t=10.1);ready(n,t=20.2);n._advance_recovery(20.2)
    assert g.heading_pending_since==pytest.approx(18.1)
    assert g.heading_pending_travel==.19 and g.heading_pending_stopped
    assert g.closing_start_time==pytest.approx(17.1) and g.closing_travel==1.2
    H.assert_zero(n)
