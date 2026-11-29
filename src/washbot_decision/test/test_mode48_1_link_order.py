"""Real adapter callbacks with fake I/O; no DDS initialization or motion."""
import copy
from types import SimpleNamespace
from unittest.mock import patch
import pytest
from test_mode48_1_pause import node,ready,H,CLOCK
from washbot_decision.mode48_1_monitor import render_status


def send(n,stamp,t=10.1):
    m=copy.deepcopy(n._base_link)
    m.header.stamp.sec,m.header.stamp.nanosec=divmod(stamp,10**9)
    n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=int(t*1e9)))
    with patch(CLOCK,return_value=t):n._on_base_link(m)
    return m


def seed(n):
    send(n,10_000_000_000)
    n.cmd_pub.reset_mock()


def test_small_backwards_discards_old_safety_and_lease():
    n=node();seed(n);before=n._base_link;lease=n.freshness.received['link']
    send(n,9_997_000_000)
    assert n.geometry.state=='WAIT_RECOVERY' and n.recovery.reason=='link_timestamp_backwards'
    assert n._base_link is before and n.freshness.received['link']==lease
    assert n.freshness.stamps['link']==10_000_000_000
    assert n.recovery.counts['link']==0
    H.assert_zero(n)


@pytest.mark.parametrize('ms',[.001,3,20])
def test_recoverable_boundary(ms):
    n=node();seed(n);send(n,10_000_000_000-int(ms*1e6))
    assert n.geometry.state=='WAIT_RECOVERY'


@pytest.mark.parametrize('ms',[20.001,100,9999])
def test_large_reset_is_terminal(ms):
    n=node();seed(n);send(n,10_000_000_000-int(ms*1e6))
    assert n.geometry.state=='ABORTED' and n.geometry.reason=='link_timestamp_backwards_large'
    H.assert_zero(n)


def test_non_development_is_still_terminal():
    n=node();n.cfg.development_mode=False;seed(n);send(n,9_997_000_000)
    assert n.geometry.state=='ABORTED'


@pytest.mark.parametrize('state,target',[('FOLLOW','INITIAL_FIT'),('TURN','ADJUST_STOP'),('MOVE','ADJUST_STOP'),('TURN_BACK','ADJUST_STOP'),('EDGE_CANDIDATE','INITIAL_FIT'),('CORNER_ARC','RECOVERY_EDGE'),('NEW_FACE_FIT','NEW_FACE_FIT')])
def test_five_fresh_link_frames_use_existing_action_recovery(state,target):
    n=node(state);seed(n);send(n,9_997_000_000);ready(n)
    n.recovery.counts['link']=0;n.recovery.stamps['link']=10_000_000_000
    for i in range(1,6):
        send(n,10_200_000_000+i,10.2)
        assert n.recovery.counts['link']==i
        n._advance_recovery(10.2)
        if i<5:assert n.geometry.state=='WAIT_RECOVERY'
        H.assert_zero(n)
    assert n.geometry.state==target and n.recovery is None
    assert n.geometry.confirmed_corner_count==2
    if state=='NEW_FACE_FIT':assert n.geometry.new_face_good_scans==0


def test_again_at_three_clears_count_and_duplicate_cannot_confirm():
    n=node();seed(n);send(n,9_997_000_000)
    for i in range(1,4):send(n,10_100_000_000+i)
    assert n.recovery.counts['link']==3
    send(n,10_099_000_000);assert n.recovery.counts['link']==0
    send(n,10_100_000_004);assert n.recovery.counts['link']==1
    send(n,10_100_000_004);assert n.recovery.counts['link']==0
    H.assert_zero(n)


@pytest.mark.parametrize('field',['session_id','command_generation','boot_id'])
def test_monotonic_session_change_not_backwards_but_old_identity_is_hard(field):
    n=node();seed(n);setattr(n._base_link,field,getattr(n._base_link,field)+1)
    send(n,10_010_000_000);assert n.geometry.state=='FOLLOW'
    setattr(n._base_link,field,getattr(n._base_link,field)+1)
    send(n,10_009_000_000)
    assert n.geometry.reason=='link_timestamp_backwards_identity'
    H.assert_zero(n)


def test_new_or_unknown_publisher_old_stamp_hard():
    for writers in ([],[SimpleNamespace(node_namespace='/',node_name='base_driver_node',endpoint_gid=b'new')]):
        n=node();seed(n);n.get_publishers_info_by_topic=lambda topic:writers;send(n,9_997_000_000)
        assert n.geometry.state=='ABORTED'


@pytest.mark.parametrize('field,value',[('communication_ready',False),('communication_rearm_required',True),('motion_inhibited',True),('motion_inhibit_reasons',2048),('odom_availability',0),('imu_availability',0),('ultrasonic_availability',0)])
def test_unhealthy_link_never_counts_or_resumes(field,value):
    n=node();seed(n);send(n,9_997_000_000);setattr(n._base_link,field,value)
    send(n,10_100_000_001)
    assert n.geometry.state in ('WAIT_RECOVERY','ABORTED')
    if n.recovery:assert n.recovery.counts['link']==0
    H.assert_zero(n)


def test_monitor_has_link_progress():
    line=render_status(dict(state='WAIT_RECOVERY',link_backward_ms=3.5,link_recovery_count=3,link_recovery_required=5,recovery_required=dict(odom=3,scan=2,safety=3,collision=3,link=5)))
    assert '3/5 link frames' in line and '-3.500ms' in line

@pytest.mark.parametrize('source',['allow','scan','odom'])
def test_five_links_cannot_override_other_stale_inputs(source):
    n=node();seed(n);send(n,9_997_000_000);ready(n)
    n.recovery.counts['link']=0;n.recovery.stamps['link']=10_000_000_000
    for i in range(1,6):send(n,10_200_000_000+i,10.2)
    n.freshness.received[source]=9.
    n._advance_recovery(10.2)
    assert n.geometry.state!='INITIAL_FIT'
    H.assert_zero(n)


def test_small_but_stale_link_is_not_recoverable():
    n=node();seed(n);send(n,9_997_000_000,10.5)
    assert n.geometry.state=='ABORTED' and n.geometry.reason=='link_header_age'
    H.assert_zero(n)


def test_discarded_old_frame_cannot_replace_allow_inhibit_rearm_state():
    n=node();seed(n);accepted=n._base_link
    old=copy.deepcopy(accepted);old.header.stamp.sec=9;old.header.stamp.nanosec=997000000
    old.motion_inhibited=True;old.motion_inhibit_reasons=8;old.communication_rearm_required=True
    old.motion_allowed=False
    with patch(CLOCK,return_value=10.1):n._on_base_link(old)
    assert n._base_link is accepted and not n._base_link.motion_inhibited
    assert not n._base_link.communication_rearm_required
    assert n.geometry.state=='WAIT_RECOVERY'
    H.assert_zero(n)
