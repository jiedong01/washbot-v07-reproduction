"""Offline tests of production policies and bounded heading geometry."""
import math
import json
from pathlib import Path
import subprocess
import numpy as np
from washbot_decision.mode48_1_perception_core import GeometryConfig, edge_from_raw_scan
from washbot_decision.mode48_1_robust_heading import heading_segment, robust_heading
from test_mode48_perception_extraction import scan


def test_physical_settle_and_incremental_cpp(tmp_path):
    source=Path(__file__).with_name('robust_adjust_policy_test.cpp')
    binary=tmp_path/'policy'
    policy=Path(__file__).resolve().parents[2]/'washbot_mode48_interfaces'
    subprocess.run(['python3',str(policy/'generate_policy.py'),str(policy/'config/vehicle_side_policy.json'),str(tmp_path/'washbot_mode48_interfaces/vehicle_side_config.hpp')],check=True)
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I'+str(policy/'include'),'-I'+str(tmp_path),str(source),'-o',str(binary)],check=True)
    subprocess.run([str(binary)],check=True)


def test_single_and_double_dropouts():
    cfg=GeometryConfig()
    for gap in [[],[361],[361,362],[330,361]]:
        s=scan(.224,.04)
        s.ranges[gap]=np.inf
        q,diag=heading_segment(s,cfg)
        estimate=robust_heading(q,cfg)
        assert estimate['heading_valid'],(gap,estimate,diag)
        assert abs(estimate['heading']-.04)<.01
        json.dumps(dict(estimate, **diag))
        if gap:assert diag['bridged_gap_count']>=1


def test_true_edge_and_large_gap():
    cfg=GeometryConfig()
    s=scan(.224,endpoint=.25)
    q,diag=heading_segment(s,cfg)
    fit=robust_heading(q,cfg)
    assert fit['heading_valid']
    edge=edge_from_raw_scan(s,cfg,fit['heading'],.224)
    assert edge is not None and edge.endpoint is not None
    assert abs(edge.endpoint[0]-.25)<.01
    s=scan(.224,gap=(.05,.20),missing=True)
    q,diag=heading_segment(s,cfg)
    assert not (q[:,0].min()<.05 and q[:,0].max()>.20)
    assert diag['bridged_gap_count']==0


def test_short_and_noisy_rejected():
    cfg=GeometryConfig()
    x=np.linspace(-.025,.025,30)
    assert not robust_heading(np.c_[x,np.full_like(x,.23)],cfg)['heading_valid']
    x=np.linspace(-.2,.3,100)
    assert not robust_heading(np.c_[x,.23+.035*np.sin(100*x)],cfg)['heading_valid']


def test_tls_fallback_and_heading_bounds():
    cfg=GeometryConfig()
    x=np.linspace(.075,.32,30)
    result=robust_heading(np.c_[x,.23+.03*x],cfg)
    assert result['heading_valid'] and result['method']=='tls_fallback'
    assert abs(result['heading']-math.atan(.03))<1e-6


def test_ui_distinguishes_last_action():
    from washbot_decision.mode48_1_monitor import render_status
    text=render_status(dict(profile='mode48_1_nav2',phase='RECOVERY',detail='WAIT_RECOVERY',
        action='NONE',action_status='IDLE',last_action='Nav2SpinBack',last_result='SUCCESS',adjust_iteration=2))
    assert 'RECOVERY | RUNNING | WAIT_RECOVERY' in text
    assert 'last=Nav2SpinBack/SUCCESS' in text
