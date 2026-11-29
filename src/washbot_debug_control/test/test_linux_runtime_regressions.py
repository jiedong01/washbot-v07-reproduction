"""Finite Linux children only; no devices, ROS publishers or external kills."""
import os
import subprocess
import sys
import time
from dataclasses import replace
import pytest
from washbot_debug_control.model import ControlError, FailureCode
from washbot_debug_control.supervisor.process import Supervisor
from washbot_debug_control.supervisor.ownership import inspect_pid
from washbot_debug_control.environment import EnvironmentPlan
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.session.manifest import SessionStore


def test_selected_repository_cannot_be_replaced_by_inherited_overlay(root):
    with pytest.raises(ControlError, match='ROS2_WS differs'):
        EnvironmentPlan.build(root, '48.1', {'ROS2_WS':'/some/production/workspace'})


@pytest.mark.parametrize('mode', ['48.1','48.1-legacy','48.2'])
def test_static_contract_cannot_execute_unimplemented_adapter(planner, root, tmp_path, mode):
    calls=[]
    result=SessionRunner(SessionStore(tmp_path)).execute(planner.plan(mode),{},root,{},[],[],workload=lambda s:calls.append(s))
    assert result.result=='LEGACY_FAILURE'
    assert 'NOT_IMPLEMENTED' in result.failure_reason['reason']
    assert not calls and not result.processes


@pytest.mark.skipif(sys.platform!='linux', reason='Requires Linux /proc and setsid')
def test_escaped_descendant_open_pipe_cannot_report_cleanup_success(tmp_path):
    sup=Supervisor('escape',tmp_path)
    record=sup.start('parent',[sys.executable,'-c',
        'import subprocess,sys; subprocess.Popen([sys.executable,"-c","import time;time.sleep(1.5)"],start_new_session=True)'])
    assert sup.wait('parent',5)==0
    try:
        with pytest.raises(ControlError,match='output remains open') as error:
            sup.stop(record,timeout=.01)
        assert error.value.code==FailureCode.CLEANUP_FAILED
    finally:
        # Finite descendant exits by itself; no guessed PID/group is signalled.
        sup.threads['parent'].join(timeout=5)
    assert not sup.threads['parent'].is_alive()
    assert sup.rollback()==[]


@pytest.mark.skipif(sys.platform!='linux', reason='Requires Linux /proc')
def test_restart_does_not_reconstruct_ownership_from_manifest(tmp_path):
    first=Supervisor('original',tmp_path)
    record=first.start('child',[sys.executable,'-c','import time;time.sleep(10)'])
    second=Supervisor('original',tmp_path)
    try:
        assert second.rollback()==[]
        with pytest.raises(ControlError): second.stop(record)
        assert first.poll('child') is None
    finally:
        first.stop(record)
    assert first.rollback()==[]


@pytest.mark.skipif(sys.platform!='linux', reason='Requires Linux /proc')
def test_external_survives_cleanup_and_identity_mismatch(tmp_path):
    external=subprocess.Popen([sys.executable,'-c','import time;time.sleep(10)'])
    try:
        identity=inspect_pid(external.pid)
        sup=Supervisor('external',tmp_path)
        sup.reuse('external',identity)
        assert sup.rollback()==[] and external.poll() is None
        with pytest.raises(ControlError):
            Supervisor('bad',tmp_path/'bad').reuse('external',replace(identity,birth='mismatch'))
        assert external.poll() is None
    finally:
        # Retained creator handle belongs to this test, never to the supervisor.
        external.terminate(); external.wait(timeout=5)


@pytest.mark.parametrize('code',[0,7])
def test_exact_exit_and_cleanup_reentry(tmp_path,code):
    sup=Supervisor('finite',tmp_path)
    sup.start('child',[sys.executable,'-c',f'raise SystemExit({code})'])
    assert sup.wait('child',5)==code
    assert sup.rollback()==[] and sup.rollback()==[]


@pytest.mark.skipif(sys.platform!='linux', reason='Requires Linux process groups')
def test_exited_parent_live_group_is_cleanup_failed(tmp_path):
    sup=Supervisor('orphan_group',tmp_path)
    record=sup.start('parent',[sys.executable,'-c',
        'import subprocess,sys; subprocess.Popen([sys.executable,"-c","import time;time.sleep(.7)"])'])
    assert sup.wait('parent',5)==0
    with pytest.raises(ControlError,match='remaining group members'):
        sup.stop(record,timeout=.01)
    sup.threads['parent'].join(timeout=5)
    assert not sup.threads['parent'].is_alive()
    # Reaping an orphan depends on init; do not signal an unproven group.
    time.sleep(.2)


@pytest.mark.skipif(sys.platform!='linux', reason='Requires Linux signals')
@pytest.mark.parametrize('number',[1,2,15])
def test_real_os_signal_unwinds_runner_owned_child(tmp_path,root,number):
    ready=tmp_path/'ready'
    code='''
import sys,time
from pathlib import Path
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.model import CommandPlan,CheckResult,CheckStatus
from washbot_debug_control.session.manifest import SessionStore
directory=Path(sys.argv[1]);root=Path(sys.argv[2])
def wait(supervisor):
    (directory/'ready').write_text('ready')
    time.sleep(10)
plan=CommandPlan('signal','signal','test','native_v2',False,(),runtime_supported=True)
result=SessionRunner(SessionStore(directory/'sessions')).execute(plan,{},root,{},[],
    [('child',[sys.executable,'-c','import time;time.sleep(15)'])],workload=wait)
assert result.result=='USER_ABORT',result.result
assert all(p['state'] in ('stopped','exited') for p in result.processes)
'''
    env=dict(os.environ)
    env['PYTHONPATH']=str(root/'src/washbot_debug_control')+os.pathsep+env.get('PYTHONPATH','')
    worker=subprocess.Popen([sys.executable,'-c',code,str(tmp_path),str(root)],env=env)
    try:
        deadline=time.monotonic()+8
        while not ready.exists() and time.monotonic()<deadline:
            assert worker.poll() is None
            time.sleep(.02)
        assert ready.exists()
        worker.send_signal(number)
        assert worker.wait(timeout=8)==0
    finally:
        if worker.poll() is None:
            worker.terminate();worker.wait(timeout=8)
