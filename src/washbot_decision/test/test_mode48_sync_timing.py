"""Offline scan/history timing boundaries; no ROS graph or robot commands."""
import ast
from collections import deque
from pathlib import Path
from types import SimpleNamespace
import math
import pytest

SOURCE=Path(__file__).resolve().parents[1]/'washbot_decision/mode48_1_perception_node.py'

def load_lookup():
    tree=ast.parse(SOURCE.read_text())
    selected=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ('pose_at','_SyncTrace')]
    class Pose:
        def __init__(self,x,y,yaw,v,w):self.x,self.y,self.yaw,self.v,self.w=x,y,yaw,v,w
    ns={'Pose':Pose,'wrap':lambda x:math.atan2(math.sin(x),math.cos(x))}
    exec(compile(ast.Module(body=selected,type_ignores=[]),str(SOURCE),'exec'),ns)
    return ns

@pytest.mark.parametrize('stamps,scan,found,label',[
 ([0,100],0,True,'FOUND_EXACT'),([0,100],50,True,'FOUND_INTERPOLATED'),
 ([0,100],100,True,'FOUND_EXACT'),([0,100],-80,True,'BEFORE_HISTORY'),
 ([0,100],180,True,'AFTER_HISTORY'),([0,100],401,False,'AFTER_HISTORY'),
 ([0,100],-301,False,'BEFORE_HISTORY'),([],50,False,'NO_HISTORY'),
 ([0,700],350,False,'GAP_TOO_LARGE'),
 # Existing code checks the far bracket even on an exact sample. Preserve this
 # observation until a captured real frame establishes whether it is causal.
 ([0,700],0,False,'GAP_TOO_LARGE'),
])
def test_lookup_boundaries(stamps,scan,found,label):
    n=load_lookup();h=[(int(t*1e6),n['Pose'](t/1000,0,0,0,0)) for t in stamps]
    stamp=int(scan*1e6);d=n['_SyncTrace'].lookup(h,stamp,.3)
    assert (n['pose_at'](h,stamp,.3) is not None)==found
    assert d['predicted_found']==found and d['lookup_result']==label

def test_continuous_scan_with_delayed_odom_and_callback_jitter():
    n=load_lookup();h=deque(maxlen=200);h.append((0,n['Pose'](0,0,0,0,0)))
    # Scans continue while callbacks lag: tolerance remains exactly 300ms.
    outcomes=[n['pose_at'](h,int(t*1e6),.3) is not None for t in [80,180,280,320]]
    assert outcomes==[True,True,True,False]
    h.append((300000000,n['Pose'](.1,0,0,0,0)))
    assert n['pose_at'](h,320000000,.3) is not None

def test_prune_edge_is_sample_count_not_wall_clock():
    n=load_lookup();h=deque(maxlen=200)
    for i in range(201):h.append((i*20000000,n['Pose'](i/1000,0,0,0,0)))
    assert len(h)==200 and h[0][0]==20000000 and h[-1][0]==4000000000
    assert n['pose_at'](h,-279000000,.3) is not None
    assert n['pose_at'](h,-280000000,.3) is None  # existing float boundary
    assert n['pose_at'](h,-281000000,.3) is None

def test_captured_run1_history_and_queued_odom_replay():
    """Real arrivals admitted promptly fill the gap, without accepting stale data."""
    import json
    n=load_lookup()
    data=json.loads((Path(__file__).parent/'data/mode48_scan_sync_run1.json').read_text())
    def pose(values):
        x,y,qx,qy,qz,qw,v,w=values
        return n['Pose'](x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz)),v,w)
    history=deque([(x['stamp'],pose(x['values'])) for x in data['history']],maxlen=200)
    assert n['pose_at'](history,data['scan_stamp'],.3) is None
    accepted=[]
    for row in data['queued']:
        age=(row['rmw_received_ns']-row['stamp'])*1e-9
        if -.02<=age<=.2 and row['stamp']>history[-1][0]:
            history.append((row['stamp'],pose(row['pose_values'])))
            accepted.append(row['stamp'])
    assert accepted
    assert n['pose_at'](history,data['scan_stamp'],.3) is not None
    # This sample was stale only at the old delayed dispatch, not at arrival.
    assert 1790417231665616607 in accepted
    assert all(a<b for a,b in zip(accepted,accepted[1:]))


def test_captured_run2_interior_gap_remains_rejected():
    """Covering the stamp is insufficient when the original bracket bound fails."""
    import json
    n=load_lookup();data=json.loads((Path(__file__).parent/'data/mode48_scan_sync_run1.json').read_text())['run2_gap']
    history=[]
    for row in data['history']:
        x,y,qx,qy,qz,qw,v,w=row['values']
        history.append((row['stamp'],n['Pose'](x,y,math.atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz)),v,w)))
    d=n['_SyncTrace'].lookup(history,data['scan_stamp'],.3)
    assert history[0][0]<data['scan_stamp']<history[-1][0]
    assert d['lookup_result']=='GAP_TOO_LARGE'
    assert d['prev_stamp']==data['prev_stamp'] and d['next_stamp']==data['next_stamp']
    assert d['prev_distance_ms']>300 and d['next_distance_ms']<300
    assert n['pose_at'](history,data['scan_stamp'],.3) is None
