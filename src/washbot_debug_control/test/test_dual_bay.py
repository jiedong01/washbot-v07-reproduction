"""Safety/decision replay fixtures. Not physical data and not model inference."""
import math
from pathlib import Path
import sys
import numpy as np
import pytest
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'src/washbot_mapping'))
sys.path.insert(0,str(ROOT/'src/washbot_debug_control'))
sys.path.insert(0,str(ROOT/'src/washbot_base_driver/tools'))
from washbot_debug_control.dual_bay_core import *
from washbot_mapping.online_coverage import CoverageService
from washbot_debug_control.profiles.loader import Registry
from washbot_debug_control.workflows import plan_workflow
from protocol6_sim import MCU,decode,p4,MOTION
import struct


def test_sixth_mode_motion_and_bootstrap_unchanged():
    r=Registry.load(ROOT)
    assert list(r.modes)==['auto','manual','camera','rtab','logs','dual_bay']
    assert plan_workflow(r,'dual_bay',{}).motion_capable
    assert r.resolve('dual_bay')['motion_capable']
    import hashlib
    assert hashlib.sha256((ROOT/'src/washbot_debug_control/scripts/debug-v2').read_bytes()).hexdigest()=='d626b0978f31e2c1e5b6b1032f21d2d930052dbb033b4c2fe23629f89eb3411c'


def observation(t,**kw):
    return Observation(int(t*1e9),'A','car1',.95,(3.,-2.),0.,**kw)


def test_thirty_seconds_requires_fresh_distinct_geometric_track():
    c=VehicleConfirmation()
    for i in range(121):
        o=observation(i*.25);c.update(o,o.stamp_ns)
        if i<120:assert c.next_bay(o.stamp_ns) is None
    assert c.next_bay(30*10**9)=='A'
    c.mark_served('A')
    for i in range(121,250):
        o=observation(i*.25);c.update(o,o.stamp_ns)
    assert c.next_bay(o.stamp_ns) is None
    assert not c.departure('A',o.stamp_ns,fresh=True,visible=False,geometry_empty=True)
    assert 'A' in c.served


@pytest.mark.parametrize('fault',['score','missing','stale','identity','motion','gap','duplicate'])
def test_confirmation_resets_on_each_invalid_observation(fault):
    c=VehicleConfirmation()
    for i in range(80):o=observation(i*.25);c.update(o,o.stamp_ns)
    t=20.;o=observation(t)
    if fault=='score':o.confidence=.89
    if fault=='missing':o.valid=False
    if fault=='stale':o.stamp_ns=int(18e9)
    if fault=='identity':o.identity='car2'
    if fault=='motion':o.position=(3.10,-2.)
    if fault=='gap':t=22.;o=observation(t)
    if fault=='duplicate':o=observation(19.75)
    c.update(o,int(t*1e9))
    if fault=='duplicate':
        for j in range(120):c.update(o,int((20+j*.1)*1e9))
    start=max(t+.25,32. if fault=='duplicate' else t+.25)
    for i in range(121):
        fresh=observation(start+i*.25);c.update(fresh,fresh.stamp_ns)
        history=c.histories['A']
        assert history['start']>=int((20. if fault!='duplicate' else 32.)*1e9)
        if fresh.stamp_ns-history['start']<30_000_000_000:assert c.next_bay(fresh.stamp_ns) is None
    assert c.next_bay(fresh.stamp_ns)=='A'


def test_fairness_when_both_bays_ready():
    c=VehicleConfirmation(duration=1.)
    for t in [0.,.5,1.,1.5]:
        for bay in ('A','B'):
            o=observation(t);o.bay=bay;o.identity=bay;o.stamp_ns+=100 if bay=='B' else 0
            c.update(o,o.stamp_ns)
    assert c.next_bay(int(1.6e9))=='A'


def test_dwell_motion_and_stream_loss_restart_continuous_ten_seconds():
    d=Dwell((0.,0.,0.))
    for i in range(101):
        v=.04 if i==90 else 0.
        assert not d.update((0,0,0),v,0,False,0,i,i*.05,.01)
    for i in range(101,292):
        done=d.update((0,0,0),0,0,False,0,i,i*.05,.01)
    assert done and d.resets==1
    assert d.samples[-1][0]-d.start>=10
    d2=Dwell((0,0,0))
    assert not d2.update((0,0,0),0,0,True,1,1,0.,0.) # v=0 still rotating
    assert not d2.update((0,0,0),0,0,False,0,2,1.,0.)
    assert not d2.update((0,0,0),0,0,False,0,2,12.,1.)
    assert d2.start is None


def test_camera_old_transition_and_other_generation_frames_excluded():
    ext=dict(source='fixture',translation=[0.,0.,1.],quaternion=[0.,0.,0.,1.])
    c=CameraFrames({'LEVEL':ext,'DOWN':ext},2.)
    c.request('LEVEL',0);assert c.stable(2_000_000_000,'LEVEL','ACCEPTED_UNVERIFIED')
    assert not c.accept([1_900_000_000]*3,1,2_100_000_000)
    assert c.accept([2_100_000_000]*3,1,2_200_000_000)
    c.request('DOWN',3_000_000_000)
    assert not c.accept([3_100_000_000]*3,1,3_200_000_000)
    assert 'NOT_MEASURED' in c.reason or 'transition' in c.reason
    missing=CameraFrames({'LEVEL':None},2.);missing.request('LEVEL',0)
    assert not missing.stable(3_000_000_000,'LEVEL','READY')


def test_simulated_legacy_imu_wraps_while_p6_home_heading_stays_continuous():
    import time
    m=MCU();m.yaw=4*math.pi+.7;m.epoch=7
    frames={decode(frame)[0]:decode(frame)[2] for frame in m.feedback(time.monotonic())}
    imu=struct.unpack('<I9iBBh',frames[7])
    heading=struct.unpack('<HHIIiiHHBBH',frames[0x63])
    assert imu[3]==700 and abs(imu[3])<=3142
    assert heading[5]==round(m.yaw*1000)>12000


def test_boundary_updates_keep_progress_and_reject_opening_outside():
    c=CoverageService(resolution=.2)
    p=[(-.6,-4.),(6.4,-4.),(6.4,4.),(-.6,4.)]
    c.update_boundary(p,evidence='fixture_three_walls_and_endpoints',stamp=1.)
    free=[(x,y) for x in np.arange(-.5,9.,.1) for y in np.arange(-3.9,4.,.1)]
    c.observe(free,[])
    old=set(c.observed);c.visits=[(1,0,0)]
    p2=[(-.6,-4.),(6.3,-4.),(6.3,4.),(-.6,4.)]
    c.update_boundary(p2,evidence='new_endpoint_measurements',stamp=2.)
    assert c.observed==old and c.visits==[(1,0,0)]
    assert not c.safe((7.,0.))
    assert c.safe((2.,0.))
    assert c.report((0,0,0))['complete']


def test_two_bays_six_unique_docks_and_insufficient_geometry():
    p=[(-.6,-4.),(6.4,-4.),(6.4,4.),(-.6,4.)]
    bays=bay_layout(p,[(6.4,-4.),(6.4,4.)])
    for bay in bays.values():
        targets=bay['templates'];assert len({x['name'] for x in targets})==6
        assert all('estimated' in x['provenance'] for x in targets)
        assert all(inside(x['dock'][:2],p) for x in targets)
    with pytest.raises(ValueError,match='do_not_fit'):bay_layout([(0,0),(6,0),(6,6),(0,6)],[(6,0),(6,6)])
    with pytest.raises(ValueError,match='no_complete'):order_targets(bays['A']['templates'],(0,0,0),lambda a,b:math.inf)


def send(m,seq,*,mode=1,v=0,heading=1571,rate=200,epoch=42,t=1.):
    data=p4.encode_frame(0x62,seq,struct.pack(MOTION,9,17,epoch,v,heading,100,rate if mode==1 else 0,mode,7))
    m.handle(data,t);return data


def ready_mcu():
    m=MCU();m.t0=m.last=0.;send(m,0,mode=0,epoch=0,t=0.)
    m.handle(p4.encode_frame(0x14,1,struct.pack('<HB',9,3)),0.)
    m.handle(p4.encode_frame(0x61,1,struct.pack('<HHIB',9,17,42,1)),0.)
    return m


def test_p6_absolute_heading_duplicate_reference_and_stop():
    m=ready_mcu();send(m,1,t=.01)
    m.update(m.last+.02);target=m.target
    send(m,2,t=.02);assert m.target==target
    m.stop();m.yaw=.4
    m.handle(p4.encode_frame(0x61,2,struct.pack('<HHIB',9,17,42,1)),.03)
    assert m.zero==0. # same epoch never rezeros
    send(m,3,mode=2,t=.04);assert not m.tracking and m.v==m.w==0
    with pytest.raises(ValueError):decode(send(m,4,mode=0,t=.05)[:-1]+b'\xff')


def test_p6_seq_wrap_watchdog_and_no_old_vx_wz():
    m=ready_mcu();m.last_seq[0x62]=65534
    send(m,65535,t=1.);send(m,0,t=1.05);assert m.echo==0
    last=m.last_command;send(m,0,t=1.09);assert m.last_command==last
    m.update(m.last_command+1.);assert not m.tracking
    old=p4.encode_frame(1,2,bytes(10));m.handle(old,2.);assert not m.tracking and m.rejected>0


def test_feedback_yaw_is_continuous_through_pi_and_rate_is_hard_limited():
    m=ready_mcu();m.yaw=3.13
    send(m,1,heading=3400,rate=100,t=m.last)
    for i in range(100):
        send(m,i+2,heading=3400,rate=100,t=m.last)
        m.update(m.last+.02);assert abs(m.w)<=.1000001
    assert m.yaw>math.pi
    m.update(m.last+1.)
    assert m.epoch==0


def test_observed_paint_preferred_and_wrong_size_lines_rejected():
    boundary=[(-.6,-4.),(6.4,-4.),(6.4,4.),(-.6,4.)]
    lines=[dict(a=[0.,y],b=[6.,y]) for y in (-3.25,-.25,.25,3.25)]
    bays=bay_layout(boundary,[(6.4,-4.),(6.4,4.)],markings=lines)
    assert all(b['source']=='observed_ground_markings' for b in bays.values())
    assert sorted(round(b['center'][1],2) for b in bays.values())==[-1.75,1.75]
    invalid=[dict(a=[0.,y],b=[1.,y]) for y in (-3.25,-.25,.25,3.25)]
    bays=bay_layout(boundary,[(6.4,-4.),(6.4,4.)],markings=invalid)
    assert all('fallback' in b['source'] for b in bays.values())


def test_measured_wheel_changes_dock_longitudinal_and_faces_observed_part():
    target=service_targets((3.,0.,0.),4.4,1.8,source='depth_body',wheels={'inner_left_wheel':[1.55,.78]})[0]
    assert target['provenance']=='measured_wheel'
    assert target['dock'][0]==pytest.approx(1.55)
    assert target['dock'][1]==pytest.approx(1.45)
    assert target['dock'][2]==pytest.approx(-math.pi/2)


def test_expired_duplicate_clears_before_max_stream_gap():
    c=VehicleConfirmation()
    for i in range(120):
        o=observation(i*.25);c.update(o,o.stamp_ns)
    c.update(o,int(30.30e9))  # 550ms old, below old 800ms stream-gap threshold.
    assert 'A' not in c.histories
    assert c.last_reset['A']=='invalid_low_confidence_missing_or_stale'
