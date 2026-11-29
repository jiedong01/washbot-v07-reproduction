"""No robot I/O: task ownership, opt-in and response correlation."""
from pathlib import Path
from types import SimpleNamespace
import sys
import pytest
from washbot_debug_control.auto import task_status,bind_output,verify_output,run_auto
from washbot_debug_control.model import ControlError,CheckResult,CheckStatus
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.supervisor.process import Supervisor


def test_start_requires_local_tty_before_any_driver_start(registry,tmp_path,monkeypatch):
    import washbot_debug_control.manual as manual
    monkeypatch.setattr(sys,'stdin',SimpleNamespace(isatty=lambda:False))
    monkeypatch.setattr(manual,'ensure_driver',lambda *a:pytest.fail('must not start'))
    with pytest.raises(ControlError,match='交互终端'):
        run_auto(SessionStore(tmp_path),registry)
    assert list(tmp_path.iterdir())==[]


def test_declined_start_cleans_base_without_loading_controller(registry,tmp_path,monkeypatch):
    import washbot_debug_control.manual as manual
    import washbot_debug_control.auto as auto
    monkeypatch.setattr(sys,'stdin',SimpleNamespace(isatty=lambda:True))
    monkeypatch.setenv('XDG_RUNTIME_DIR',str(tmp_path))
    monkeypatch.setattr(manual,'ensure_driver',lambda sup,_:
        sup.start('base_driver',[sys.executable,'-c','import time;time.sleep(30)']))
    calls=[]
    def query(root,op,args):
        calls.append(op);return CheckResult(op,CheckStatus.PASS)
    monkeypatch.setattr(manual,'safety_query',query)
    monkeypatch.setattr(auto,'original_module',lambda *a:pytest.fail('declined START loaded controller'))
    result=run_auto(SessionStore(tmp_path/'sessions'),registry,choose=lambda _: 'NO')
    assert calls==['query','stop']
    assert result.result=='USER_ABORT' and result.state.value=='CLEANED'
    assert result.processes[0]['state']=='stopped'


@pytest.mark.parametrize('changes',[
    {'profile':'mode48_1_geometry'}, {'generation':3}, {'generation':2},
    {'status_stamp_ns':999}, {'status_stamp_ns':2_000_000_000}, {'generation':'4'}])
def test_foreign_prestart_or_stale_completion_is_not_this_task(changes):
    data={'profile':'mode48_1_nav2','generation':4,'status_stamp_ns':1001,'state':'COMPLETED'}
    assert task_status(data,1000,3,1100)
    assert not task_status(dict(data,**changes),1000,3,1100)


def test_reused_generation_with_newer_timestamp_is_not_completion():
    data={'profile':'mode48_1_nav2','generation':9,'status_stamp_ns':5000,'state':'COMPLETED'}
    assert not task_status(data,4000,9,5100)


def test_status_publisher_is_bound_to_owned_process_and_stable_gid(tmp_path):
    endpoint=SimpleNamespace(node_name=Path(sys.executable).name,endpoint_gid=b'owner')
    rows=[endpoint];ros=SimpleNamespace(node=SimpleNamespace(get_publishers_info_by_topic=lambda _:rows))
    sup=Supervisor('binding',tmp_path)
    sup.start('controller',[sys.executable,'-c','import time;time.sleep(30)'])
    try:
        proof=bind_output(ros,sup,'/status',endpoint.node_name)
        verify_output(ros,proof)
        endpoint.endpoint_gid=b'replaced'
        with pytest.raises(ControlError,match='来源发生变化'):verify_output(ros,proof)
        rows.append(endpoint)
        with pytest.raises(ControlError,match='不唯一'):bind_output(ros,sup,'/status',endpoint.node_name)
    finally:assert sup.rollback()==[]


def test_nav2_stack_rejects_existing_task_before_start(root,tmp_path,monkeypatch):
    from washbot_debug_control.auto import start_stack
    import types
    candidate=root/'install_v2/washbot_bringup'
    # File equality is checked using an independent temporary workspace.
    work=tmp_path/'workspace';share=work/'install_v2/washbot_bringup/share/washbot_bringup'
    for name in ('washbot_workbay_mapping.launch.py','washbot_mapping.launch.py','washbot_navigation.launch.py'):
        for folder in (share/'launch',work/'src/washbot_bringup/launch'):
            folder.mkdir(parents=True,exist_ok=True);(folder/name).write_text('reviewed launch')
    package=types.ModuleType('ament_index_python.packages')
    package.get_package_prefix=lambda _:str(share.parent.parent)
    monkeypatch.setitem(sys.modules,'ament_index_python',types.ModuleType('ament_index_python'))
    monkeypatch.setitem(sys.modules,'ament_index_python.packages',package)
    ros=SimpleNamespace(node=SimpleNamespace(get_node_names_and_namespaces=lambda:[('mode48_1_bt_runner','/')]))
    sup=SimpleNamespace(start=lambda *a,**k:pytest.fail('external task must not be replaced'))
    with pytest.raises(ControlError,match='已有自动任务'):
        start_stack(sup,SimpleNamespace(root=work),ros,tmp_path)


@pytest.mark.parametrize('scenario,expected',[
    ('complete','COMPLETED'),('rejected','SAFETY_NOT_READY'),
    ('timeout','TIMEOUT'),('abort_rejected','CLEANUP_FAILED')])
def test_auto_lifecycle_calls_native_abort_before_owned_cleanup(registry,tmp_path,monkeypatch,scenario,expected):
    """Finite Python children and an in-memory ROS double; never hardware acceptance."""
    import importlib.util,json,time
    import washbot_debug_control.auto as auto
    import washbot_debug_control.manual as manual
    import washbot_debug_control.readiness.ros as transport
    from washbot_debug_control.session.runner import SessionRunner
    from washbot_debug_control.model import FailureCode
    events=[]
    spec=importlib.util.spec_from_file_location('original_abort_tracker',
        registry.root/'src/washbot_decision/washbot_decision/mode48_1_monitor.py')
    original=importlib.util.module_from_spec(spec);spec.loader.exec_module(original)
    class LocalSupervisor(Supervisor):
        def start(self,name,argv,environment=None,**kwargs):
            events.append('spawn:'+name)
            ready=tmp_path/(name+'.ready')
            script=('pass' if name=='nav2_startup' else
                'import signal,sys,time,pathlib;signal.signal(signal.SIGINT,lambda *a:sys.exit(0));'
                +f'pathlib.Path({str(ready)!r}).write_text("ready");time.sleep(30)')
            record=super().start(name,[sys.executable,'-c',script],environment)
            if name!='nav2_startup':
                deadline=time.monotonic()+5.
                while not ready.exists():
                    assert self.poll(name) is None and time.monotonic()<deadline
                    time.sleep(.01)
            return record
        def stop(self,record,*a,**kw):
            events.append('stop:'+record.component)
            return super().stop(record,*a,**kw)
    class Ros:
        def __init__(self,**kwargs):
            self.node=self;self.phase='WAIT_VEHICLE';self.generation=0;self.callbacks={}
        def __enter__(self):return self
        def __exit__(self,*a):pass
        def get_clock(self):return SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=time.time_ns()))
        def get_publishers_info_by_topic(self,topic):return [SimpleNamespace(node_name='follow_debug_motion_bridge')]
        def get_message(self,name):return name
        def create_subscription(self,typ,topic,callback,qos):self.callbacks[topic]=callback
        def spin(self,duration):
            if auto.STATUS not in self.callbacks:return
            self.callbacks[auto.ALLOW](SimpleNamespace(data=True))
            self.callbacks[auto.STATUS](SimpleNamespace(data=json.dumps({
                'profile':'mode48_1_nav2','ready':True,'state':self.phase,
                'status_stamp_ns':time.time_ns(),'generation':self.generation})))
            zero=SimpleNamespace(x=0.,y=0.,z=0.)
            for _ in range(3):self.callbacks[auto.COMMAND](SimpleNamespace(linear=zero,angular=zero))
        def call(self,name,typ):
            events.append(name)
            if name.endswith('/start'):
                self.generation=1;self.phase='COMPLETED'
                if scenario=='timeout':raise ControlError(FailureCode.TIMEOUT,'START response lost')
                return {'success':scenario!='rejected','message':'test response'}
            self.phase='ABORTED'
            return {'success':scenario!='abort_rejected'}
    monkeypatch.setattr(sys,'stdin',SimpleNamespace(isatty=lambda:True))
    monkeypatch.setattr(auto.select,'select',lambda *a:([],[],[]))
    monkeypatch.setenv('XDG_RUNTIME_DIR',str(tmp_path))
    monkeypatch.setattr(transport,'RosAdapter',Ros)
    monkeypatch.setattr(auto,'original_module',lambda *a:original)
    monkeypatch.setattr(auto,'SessionRunner',lambda store,safety:SessionRunner(store,safety,LocalSupervisor))
    monkeypatch.setattr(manual,'ensure_driver',lambda sup,_:sup.start('base_driver',['fake']))
    monkeypatch.setattr(manual,'safety_query',lambda _,op,args:CheckResult(op,CheckStatus.PASS))
    monkeypatch.setattr(auto,'start_stack',lambda sup,*a:sup.start('auto_stack',['fake']).command)
    monkeypatch.setattr(auto,'bind_output',lambda *a:{'test_double':True})
    monkeypatch.setattr(auto,'verify_output',lambda *a:None)
    answers=iter(['START','0'])
    result=run_auto(SessionStore(tmp_path/'sessions'),registry,choose=lambda _:next(answers))
    assert result.result==expected
    assert events.index('/workbay_mapping/start')<events.index('/workbay_mapping/abort')
    assert events.index('/workbay_mapping/abort')<events.index('stop:permission_bridge')<events.index('stop:auto_stack')
    assert all(p['state'] in ('exited','stopped') for p in result.processes)
