"""Wait for a fresh map during startup without relaxing its source contract."""
import time
from types import SimpleNamespace
import pytest
from washbot_debug_control import mapping_runtime as mapping


@pytest.mark.parametrize('late_fresh',[True,False])
def test_latched_old_map_does_not_end_fresh_map_startup(tmp_path,monkeypatch,late_fresh):
    path=tmp_path/'src/washbot_bringup/config/slam_toolbox_mapping.yaml'
    path.parent.mkdir(parents=True)
    path.write_text('slam_toolbox:\n  ros__parameters:\n    map_frame: map\n    map_update_interval: 5.0\n    transform_timeout: 0.2\n')
    calls=[]
    class Ros:
        node=SimpleNamespace(get_publishers_info_by_topic=lambda _: [SimpleNamespace(
            node_namespace='/',node_name='slam_toolbox',endpoint_gid=b'owner')])
        def observe(self,*args,**kwargs):
            calls.append(1)
            if not late_fresh:time.sleep(.01)  # Exhaust this test's tiny startup window.
            stamp=int(time.time())-(0 if late_fresh and len(calls)>1 else 100)
            return {'/map':{'samples':1,'message':{'header':{
                'frame_id':'map','stamp':{'sec':stamp,'nanosec':0}},
                'info':{'width':2,'height':1},'data':[0,100]}}}
    monkeypatch.setattr(mapping,'source_binding',lambda *a:{'verified':True})
    relation={'workspace':str(tmp_path),'backend':'isolated_real_components',
        'startup_deadline':{'seconds':1. if late_fresh else .001}}
    result=mapping.observe_map(Ros(),relation,SimpleNamespace(status=lambda:[]),require_data=True)
    if late_fresh:
        assert len(calls)==2 and result['status']=='MAP_OBSERVED'
        assert result['header_age_s']<=5.2
    else:
        assert result['status']=='STALE_SOURCE_DATA'
        assert result['header_age_s']>5.2
