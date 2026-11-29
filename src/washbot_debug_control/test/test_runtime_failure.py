import sys
import time
import pytest
from washbot_debug_control.model import CheckResult, CheckStatus, CommandPlan
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.session.runner import SessionRunner
from washbot_debug_control.safety.client import SafetyClient


@pytest.mark.parametrize("failure", ["exit", "lease", "timeout", "interrupt"])
def test_runtime_fault_records_stop_and_cleanup(root, tmp_path, failure):
    operations = []
    def safety(operation, args):
        operations.append(operation)
        return CheckResult(operation, CheckStatus.PASS)
    plan = CommandPlan("synthetic", "synthetic", "utility", "native_v2", True, (), runtime_supported=True)
    def workload(supervisor):
        if failure == "interrupt":
            raise KeyboardInterrupt
        if failure == "exit":
            supervisor.handles["child"].terminate()
            supervisor.handles["child"].wait(timeout=5)
        supervisor.monitor(lambda: False, lease_check=(lambda: [CheckResult("lease", CheckStatus.FAIL)]) if failure == "lease" else None, timeout=0.02)
    result = SessionRunner(SessionStore(tmp_path), SafetyClient(safety)).execute(plan, {}, root, {}, [], [("child", [sys.executable, "-c", "import time; time.sleep(30)"])], workload, confirm=lambda: "START")
    assert operations == ["query", "stop"]
    assert result.result == {"exit": "RUNTIME_PROCESS_DIED", "lease": "READINESS_FAILED", "timeout": "TIMEOUT", "interrupt": "USER_ABORT"}[failure]


def test_unknown_raw_process_output_is_not_saved(tmp_path):
    from washbot_debug_control.supervisor.process import Supervisor
    supervisor = Supervisor("a", tmp_path)
    record = supervisor.start("child", [sys.executable, "-c", "import time; print('opaque-unlabelled-secret', flush=True); time.sleep(30)"])
    try:
        time.sleep(0.1)
    finally:
        supervisor.stop(record)
    content = (tmp_path / "logs/child.log").read_text(encoding="utf-8")
    assert "opaque-unlabelled-secret" not in content
    assert "PROCESS_STARTED" in content
