import json,sys
import pytest
from washbot_debug_control.model import CommandPlan,ControlError,FailureCode
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner


def test_persist_before_work_and_after_cleanup(root,tmp_path):
    plan=CommandPlan('test','test','test','native_v2',False,(),runtime_supported=True)
    store=SessionStore(tmp_path);session=store.create(plan,{},root,{})
    def work(s):
        persisted=json.loads((tmp_path/session.session_id/'session.json').read_text())
        assert persisted['state']=='RUNNING'
        assert all(row['reason'] and row['at'] for row in persisted['history'])
    result=SessionRunner(store).execute(plan,{},root,{},[],[],workload=work,session=session)
    assert result.result=='COMPLETED' and result.state.value=='CLEANED'
    assert result.history[-2]['state']=='CLEANING'


def test_unimplemented_plan_fails_before_process(root,tmp_path,monkeypatch):
    from washbot_debug_control.supervisor.process import Supervisor
    monkeypatch.setattr(Supervisor,'start',lambda *a,**k:pytest.fail('started unsupported operation'))
    plan=CommandPlan('test','test','test','static_profile',False,())
    result=SessionRunner(SessionStore(tmp_path)).execute(plan,{},root,{},[],[('child',['anything'])])
    assert result.result=='LEGACY_FAILURE' and not result.processes


def test_unexpected_child_death_blocks_next_operation(root,tmp_path):
    from washbot_debug_control.mapping_runtime import check_processes
    called=[]
    def work(s):
        s.handles['required'].terminate();s.handles['required'].wait()
        check_processes(s)
        called.append('next')
    plan=CommandPlan('test','test','test','native_v2',False,(),runtime_supported=True)
    result=SessionRunner(SessionStore(tmp_path)).execute(plan,{},root,{},[],
        [('required',[sys.executable,'-c','import time;time.sleep(20)'])],workload=work)
    assert result.result=='RUNTIME_PROCESS_DIED' and not called
