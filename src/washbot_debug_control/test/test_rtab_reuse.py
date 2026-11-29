"""Candidate source identity and shared manual control; mocked ROS, local child."""
import sys
import time
from pathlib import Path
from types import ModuleType,SimpleNamespace
import pytest
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.supervisor.process import Supervisor


@pytest.mark.parametrize('installation',['symlink','changed_bytes','foreign_prefix'])
def test_rtab_candidate_identity_and_shared_manual_controller(tmp_path,monkeypatch,installation):
    from washbot_debug_control import mapping_p6
    import washbot_debug_control.rtab as rtab
    import washbot_debug_control.workflows as workflows
    import washbot_debug_control.environment as environment
    import washbot_debug_control.navigation_runtime as navigation
    import washbot_debug_control.readiness.ros as transport
    root=tmp_path/'workspace';candidate=root/'install_v2'
    repository = Path(__file__).resolve().parents[3]
    resources = {
        'washbot_mapping': ('launch/rtabmap_mapping.launch.py','config/rtabmap_mapping.yaml',
                            'config/ekf_localization_p6.yaml','config/p6_mapping_inputs.yaml'),
        'washbot_bringup': ('launch/washbot_mapping.launch.py',),
        'washbot_description': ('urdf/washbot_navigation.urdf.xacro',),
    }
    prefixes = {name: candidate/name for name in resources}
    if installation == 'foreign_prefix':
        prefixes['washbot_mapping'] = tmp_path/'other_install/washbot_mapping'
    for package, paths in resources.items():
        for relative in paths:
            source = root/'src'/package/relative
            source.parent.mkdir(parents=True, exist_ok=True)
            source.write_bytes((repository/'src'/package/relative).read_bytes())
            installed = prefixes[package]/'share'/package/relative
            installed.parent.mkdir(parents=True, exist_ok=True)
            installed.symlink_to(source)
    for package, module in (('washbot_mapping','p6_mapping_inputs'),
                            ('washbot_debug_control','mapping_p6'),('washbot_debug_control','rtab')):
        relative = Path('src')/package/package/(module+'.py')
        (root/relative).parent.mkdir(parents=True, exist_ok=True)
        (root/relative).symlink_to(repository/relative)
    monkeypatch.syspath_prepend(str(repository/'src/washbot_mapping'))
    if installation == 'changed_bytes':
        installed = prefixes['washbot_mapping']/'share/washbot_mapping/config/rtabmap_mapping.yaml'
        installed.unlink()
        installed.write_text('unknown configuration')
    packages=ModuleType('ament_index_python.packages')
    packages.get_package_prefix=lambda name:str(prefixes[name])
    monkeypatch.setitem(sys.modules,'ament_index_python',ModuleType('ament_index_python'))
    monkeypatch.setitem(sys.modules,'ament_index_python.packages',packages)
    calls=[];running=[False]
    class ChildSupervisor(Supervisor):
        def start(self,name,argv,env=None,**kwargs):
            assert name=='rtabmap'
            ready=tmp_path/'child.ready'
            script=('import pathlib,signal,sys,time;'
                'signal.signal(signal.SIGINT,lambda *a:sys.exit(0));'
                f'pathlib.Path({str(ready)!r}).touch();time.sleep(30)')
            result=super().start(name,[sys.executable,'-c',script],env,**kwargs)
            deadline=time.monotonic()+5
            while not ready.exists():
                assert self.poll(name) is None and time.monotonic()<deadline
                time.sleep(.01)
            running[0]=True
            return result
    class Ros:
        def __init__(self,**kwargs):self.node=self
        def __enter__(self):return self
        def __exit__(self,*args):pass
        def spin(self,*args):pass
        def get_node_names_and_namespaces(self):return [('rtabmap','/')] if running[0] else []
        def observe(self,topics,*args):
            return {name:{'samples':1,'message':{'header':{'frame_id':'fixture_frame'}}} for name in topics}
        def tf_available(self,frames):return {str(pair):True for pair in frames}
    remappings=[(name,'/fixture/'+name) for name in
        ('rgb/image','depth/image','rgb/camera_info','scan','odom')]
    monkeypatch.setattr(navigation,'resolve_launch',lambda *a,**k:{'nodes':{
        'rtabmap':{'remappings':remappings,'parameters':{'frame_id':'base_footprint','map_frame_id':'map'}}}})
    monkeypatch.setattr(navigation,'verify_parameters',lambda *a:{'fixture':True})
    monkeypatch.setattr(transport,'RosAdapter',Ros)
    monkeypatch.setattr(environment,'process_sources',lambda:[])
    monkeypatch.setattr(rtab,'start_inputs',lambda *a:calls.append('inputs'))
    monkeypatch.setattr(rtab,'SessionRunner',lambda store:SessionRunner(store,supervisor_factory=ChildSupervisor))
    store=SessionStore(tmp_path/'sessions')
    registry=SimpleNamespace(root=root,resolve=lambda name:{'feature':name})
    class FixtureHealth:
        def __init__(self, ros, supervisor):
            self.topics = [target for _, target in remappings]
            self.samples = {name: [SimpleNamespace(header=SimpleNamespace(frame_id='fixture_frame'))]
                            for name in self.topics}
        def verify_runtime(self, workspace): assert workspace == root
        def wait_ready(self, timeout, **kwargs): calls.append('released' if kwargs else 'ready')
        def require_idle(self): calls.append('idle')
        def wait_rtab(self, timeout): assert self.require_rtab
        def check(self): pass
        def prepare_manual(self): calls.append('prepare_manual')
        def manual_open_ready(self, expected): return True
        def check_during_manual_drive(self): calls.append('mapping_health')
        def evidence(self): return {'rates_hz': {}, 'observation_ages_s': {}}

    monkeypatch.setattr(mapping_p6, 'MappingHealth', FixtureHealth)

    def shared_manual(actual_store, actual_registry, *, mapping_health, mapping_prepare,
                      mapping_open_ready, mapping_spin):
        assert actual_store is store and actual_registry is registry
        mapping_prepare()
        assert mapping_open_ready(None)
        mapping_spin(0)
        mapping_health()
        calls.append('shared_manual')
        return SimpleNamespace(failure_reason=None)
    monkeypatch.setattr(workflows,'manual_drive',shared_manual)
    answers=iter(['1','0'])
    result=rtab.run_mapping(store,registry,choose=lambda _:next(answers))
    session=result['session']
    assert session['state']=='CLEANED'
    if installation=='symlink':
        assert session['result']=='COMPLETED',session['failure_reason']
        assert calls==['inputs','ready','idle','prepare_manual','mapping_health','shared_manual','released']
        assert [p['component'] for p in session['processes']]==['rtabmap']
        assert session['processes'][0]['exit_code']==0
    else:
        assert session['result']=='RUNTIME_ERROR'
        assert 'RTAB 源码与候选安装不一致' in session['failure_reason']['reason']
        assert calls==[] and session['processes']==[]
