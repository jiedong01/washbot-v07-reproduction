"""Real finite Linux owners/PTYs; never signals production or guessed child PIDs."""
import json
import os
import select
import subprocess
import sys
import time
from pathlib import Path
import pytest
from washbot_debug_control.model import ControlError
from washbot_debug_control.session.control import request_stop
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.storage import atomic_json
from washbot_debug_control.supervisor.process import Supervisor

pytestmark = pytest.mark.skipif(sys.platform != 'linux', reason='Linux process identity and TTY contract')

OWNER = """
import sys,time
from pathlib import Path
from washbot_debug_control.model import CommandPlan
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner
directory=Path(sys.argv[1])
def workload(supervisor):
    (directory/'ready').write_text('ready')
    time.sleep(30)
plan=CommandPlan('finite','finite','test','native_v2',False,(),runtime_supported=True)
result=SessionRunner(SessionStore(directory/'sessions')).execute(
    plan,{},Path(sys.argv[2]),{},[],[('owned',[sys.executable,'-c','import time;time.sleep(40)'])],
    workload=workload)
assert result.result=='USER_ABORT',(result.result,result.failure_reason)
assert result.state.value=='CLEANED',(result.state.value,result.failure_reason)
"""

def child_environment(root):
    env=dict(os.environ)
    env['PYTHONPATH']=str(root/'src/washbot_debug_control')+os.pathsep+env.get('PYTHONPATH','')
    env['PYTHONDONTWRITEBYTECODE']='1'
    return env


def test_stop_validates_identity_and_motion_boundary_then_cleans_only_owner(root,tmp_path):
    external=subprocess.Popen([sys.executable,'-c','import time;time.sleep(40)'])
    owner=subprocess.Popen([sys.executable,'-c',OWNER,str(tmp_path),str(root)],env=child_environment(root))
    try:
        deadline=time.monotonic()+12
        while not (tmp_path/'ready').exists() and time.monotonic()<deadline:
            assert owner.poll() is None
            time.sleep(.02)
        assert (tmp_path/'ready').exists()
        path=next((tmp_path/'sessions').glob('*/session.json'))
        original=json.loads(path.read_text())
        store=SessionStore(tmp_path/'sessions')
        identifier=path.parent.name
        bad=json.loads(json.dumps(original));bad['owner_identity']['birth']='wrong'
        atomic_json(path,bad)
        with pytest.raises(ValueError,match='identity mismatch'):request_stop(store,identifier,.2)
        assert owner.poll() is None and external.poll() is None
        bad=json.loads(json.dumps(original));bad['motion_capable']=True
        atomic_json(path,bad)
        with pytest.raises(ControlError,match='Motion-session'):request_stop(store,identifier,.2)
        assert owner.poll() is None and external.poll() is None
        atomic_json(path,original)
        result=request_stop(store,identifier,8.)
        assert result['status']=='CLEANUP_CONFIRMED',result
        assert result['physical_stop']=='NOT_TESTED'
        assert owner.wait(timeout=5)==0
        assert external.poll() is None
        repeated=request_stop(store,identifier)
        assert repeated['status']=='CLEANUP_CONFIRMED' and repeated['already_finished']
        saved=json.loads(path.read_text())
        assert all(row['state'] in ('stopped','exited') for row in saved['processes'])
    finally:
        for child in (owner,external):
            if child.poll() is None:child.terminate()
            child.wait(timeout=10)


def test_interactive_supervisor_requires_actual_tty(tmp_path,monkeypatch):
    monkeypatch.setattr(os,'isatty',lambda fd:False)
    sup=Supervisor('tty',tmp_path)
    with pytest.raises(ControlError,match='foreground TTY'):
        sup.start('input',[sys.executable,'-c','input()'],interactive=True)
    assert not sup.records


def test_interactive_child_reads_real_pty_and_cleanup_reentry(root,tmp_path):
    import pty
    code="""
import sys
from pathlib import Path
from washbot_debug_control.supervisor.process import Supervisor
sup=Supervisor('tty',Path(sys.argv[1]))
sup.start('input',[sys.executable,'-c','print("WAITING",flush=True); value=input(); assert value=="capture"; print("READ_OK",flush=True)'],interactive=True)
assert sup.wait('input',10)==0
assert sup.rollback()==[]
assert sup.rollback()==[]
print("CLEANUP_OK",flush=True)
"""
    master,slave=pty.openpty()
    child=subprocess.Popen([sys.executable,'-c',code,str(tmp_path)],env=child_environment(root),stdin=slave,stdout=slave,stderr=slave)
    os.close(slave)
    data=b'';sent=False
    try:
        deadline=time.monotonic()+12
        while time.monotonic()<deadline:
            if select.select([master],[],[],.1)[0]:
                try: chunk=os.read(master,4096)
                except OSError: break
                if not chunk:break
                data+=chunk
                if b'WAITING' in data and not sent:
                    os.write(master,b'capture\n');sent=True
            if b'CLEANUP_OK' in data:break
        assert child.wait(timeout=3)==0,data
        assert b'READ_OK' in data and b'CLEANUP_OK' in data,data
    finally:
        os.close(master)
        if child.poll() is None:child.terminate();child.wait(timeout=3)


def test_unknown_stop_session_is_not_cleanup_success(tmp_path):
    with pytest.raises(FileNotFoundError):request_stop(SessionStore(tmp_path),'missing')


def test_finite_session_keeps_external_readonly_identity_in_final_manifest(root,tmp_path):
    from washbot_debug_control.model import CommandPlan
    from washbot_debug_control.session.runner import SessionRunner
    from washbot_debug_control.supervisor.ownership import inspect_pid
    external=subprocess.Popen([sys.executable,'-c','import time;time.sleep(30)'])
    try:
        identity=inspect_pid(external.pid)
        def observe(supervisor):
            supervisor.reuse('external',identity,read_only=True)
        plan=CommandPlan('finite','finite','test','native_v2',False,(),runtime_supported=True)
        result=SessionRunner(SessionStore(tmp_path/'sessions')).execute(plan,{},root,{},[],[],workload=observe)
        assert result.result=='COMPLETED',result.failure_reason
        assert external.poll() is None
        assert len(result.processes)==1
        row=result.processes[0]
        assert row['ownership']=='ADOPTED_READ_ONLY'
        assert row['identity']['pid']==external.pid
        assert row['started_by_session'] is False
        assert row['state']=='running'
    finally:
        external.terminate();external.wait(timeout=5)
