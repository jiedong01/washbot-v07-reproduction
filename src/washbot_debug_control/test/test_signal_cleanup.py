import signal
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.model import CommandPlan, CheckResult, CheckStatus
from washbot_debug_control.safety.client import SafetyClient
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.supervisor.process import Supervisor
import pytest


@pytest.mark.parametrize('number', [signal.SIGINT, signal.SIGTERM])
def test_signal_runs_existing_stop_before_cleanup_and_restores_handler(root, tmp_path, number):
    events = []
    original = signal.getsignal(number)
    class Observed(Supervisor):
        def rollback(self):
            events.append('cleanup')
            return []
    def interrupt(supervisor):
        signal.getsignal(number)(number, None)
    def safety(operation, args):
        events.append(operation)
        return CheckResult(operation, CheckStatus.PASS)
    plan = CommandPlan('test', 'test', 'workbay_follow', 'native_v2', True, (),runtime_supported=True)
    result = SessionRunner(SessionStore(tmp_path),SafetyClient(safety),Observed).execute(
        plan,{},root,{},[],[],workload=interrupt,confirm=lambda:'START')
    assert events == ['query','stop','cleanup']
    assert result.result == 'USER_ABORT'
    assert signal.getsignal(number) == original
