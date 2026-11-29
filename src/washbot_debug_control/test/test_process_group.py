import subprocess
import sys
import pytest
from washbot_debug_control.supervisor.process import Supervisor
from washbot_debug_control.model import ControlError, FailureCode


def test_start_uses_group_and_wait_timeout_does_not_hide_live_child(tmp_path, monkeypatch):
    real = subprocess.Popen
    options = []
    def spawn(*args, **kwargs):
        options.append(kwargs)
        return real(*args, **kwargs)
    monkeypatch.setattr(subprocess, 'Popen', spawn)
    sup = Supervisor('a', tmp_path)
    child = sup.start('child', [sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        assert options[0]['start_new_session'] or options[0]['creationflags']
        with pytest.raises(ControlError) as error:
            sup.wait('child', .01)
        assert error.value.code == FailureCode.TIMEOUT
        assert sup.poll('child') is None
    finally:
        sup.stop(child)


def test_shutdown_grace_observes_exit_without_signalling_unknown_members(tmp_path, monkeypatch):
    import os
    from types import SimpleNamespace
    sup=Supervisor('a',tmp_path);signals=[]
    observations=iter([True,False])
    monkeypatch.setattr(sup,'_group_present',lambda group:next(observations))
    def check(group,signal):
        signals.append(signal)
        raise ProcessLookupError()
    monkeypatch.setattr(os,'killpg',check)
    sup._verify_group_exited(SimpleNamespace(pgid=123),.1)
    assert signals==[0]
    monkeypatch.setattr(sup,'_group_present',lambda group:True)
    monkeypatch.setattr(os,'killpg',lambda group,signal:signals.append(signal))
    with pytest.raises(ControlError,match='remaining group members'):
        sup._verify_group_exited(SimpleNamespace(pgid=123),.02)
    assert signals==[0,0]


@pytest.mark.parametrize('error',[FileNotFoundError(),ProcessLookupError()])
def test_proc_exit_race_is_not_a_surviving_group(tmp_path,monkeypatch,error):
    from types import SimpleNamespace
    from washbot_debug_control.supervisor import process as module
    class Gone:
        def __truediv__(self,name):return self
        def read_text(self):raise error
    monkeypatch.setattr(module,'Path',lambda _:SimpleNamespace(glob=lambda _: [Gone()]))
    assert module.Supervisor._group_present(12345) is False


@pytest.mark.parametrize('error',[PermissionError(),OSError(5,'simulated I/O error')])
def test_unobservable_proc_still_fails_cleanup(tmp_path,monkeypatch,error):
    from types import SimpleNamespace
    from washbot_debug_control.supervisor import process as module
    class Unreadable:
        def __truediv__(self,name):return self
        def read_text(self):raise error
    monkeypatch.setattr(module,'Path',lambda _:SimpleNamespace(glob=lambda _: [Unreadable()]))
    with pytest.raises(ControlError,match='Cannot observe'):
        module.Supervisor._group_present(12345)
