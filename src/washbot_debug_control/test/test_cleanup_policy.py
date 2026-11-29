import sys
import pytest
from washbot_debug_control.model import CheckResult, CheckStatus, CommandPlan, ControlError, FailureCode
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.safety.client import SafetyClient


def test_abort_stops_authority_before_owned_cleanup(root, tmp_path):
    events = []
    def transport(operation, arguments):
        events.append(operation)
        return CheckResult(operation, CheckStatus.PASS)
    from washbot_debug_control.supervisor.process import Supervisor
    class ObservedSupervisor(Supervisor):
        def rollback(self):
            events.append("cleanup")
            return super().rollback()
    plan = CommandPlan("synthetic", "synthetic", "utility", "native_v2", True, (), runtime_supported=True)
    result = SessionRunner(SessionStore(tmp_path), SafetyClient(transport), ObservedSupervisor).execute(
        plan, {}, root, {}, [], [("child", [sys.executable, "-c", "import time; time.sleep(30)"])], confirm=lambda: "CANCEL")
    assert events == ["query", "stop", "cleanup"]
    assert result.result == "USER_ABORT" and result.processes[0]["state"] == "stopped"


def test_missing_dependency_rolls_back_without_motion(root, tmp_path):
    plan = CommandPlan("synthetic", "synthetic", "utility", "native_v2", False, (), runtime_supported=True)
    result = SessionRunner(SessionStore(tmp_path)).execute(plan, {}, root, {}, [], [("missing", [str(tmp_path / "not-executable")])])
    assert result.result == "PROCESS_START_FAILED"


def test_skip_readiness_is_not_pass(root, tmp_path):
    plan = CommandPlan("synthetic", "synthetic", "utility", "native_v2", False, (), runtime_supported=True)
    result = SessionRunner(SessionStore(tmp_path)).execute(plan, {}, root, {}, [CheckResult("ros", CheckStatus.SKIP)], [])
    assert result.result == "READINESS_FAILED" and not result.processes


@pytest.mark.parametrize("already_exited", [False, True])
def test_remaining_group_members_never_report_cleanup_success(tmp_path, monkeypatch, already_exited):
    from types import SimpleNamespace
    from washbot_debug_control.supervisor import process as module
    supervisor = module.Supervisor("synthetic", tmp_path)
    record = SimpleNamespace(component="child", pid=1234, pgid=1234, state="running", shutdown_signals=[])
    class Child:
        returncode = 0 if already_exited else None
        def poll(self):
            return self.returncode
        def wait(self, timeout):
            self.returncode = 0
    signals = []
    monkeypatch.setattr(module, "os", SimpleNamespace(name="posix", killpg=lambda group, sig: signals.append((group, sig))))
    monkeypatch.setattr(module.signal, "SIGKILL", 9, raising=False)
    monkeypatch.setattr(supervisor, "owns", lambda item: True)
    supervisor.records["child"], supervisor.handles["child"] = record, Child()
    with pytest.raises(ControlError) as failure:
        supervisor.stop(record)
    assert failure.value.code == FailureCode.CLEANUP_FAILED
    assert record.state == "running"
    assert signals[-1] == (1234, 0)
    assert len(signals) == (1 if already_exited else 2)
