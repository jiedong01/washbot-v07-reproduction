from dataclasses import replace
import sys
import pytest
from washbot_debug_control.model import ControlError
from washbot_debug_control.supervisor.process import Supervisor


def test_foreign_record_cannot_be_signalled(tmp_path):
    supervisor = Supervisor("session-a", tmp_path)
    record = supervisor.start("child", [sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        assert supervisor.owns(record)
        with pytest.raises(ControlError):
            supervisor.stop(replace(record, session_id="foreign"))
        assert supervisor.handles["child"].poll() is None
        old_identity = record.birth_identity
        record.birth_identity = "recycled"
        with pytest.raises(ControlError):
            supervisor.stop(record)
        record.birth_identity = old_identity
    finally:
        supervisor.stop(record)


def test_duplicate_component_does_not_start_again(tmp_path):
    supervisor = Supervisor("a", tmp_path)
    record = supervisor.start("child", [sys.executable, "-c", "import time; time.sleep(30)"])
    try:
        with pytest.raises(ControlError):
            supervisor.start("child", [sys.executable, "-c", "raise SystemExit(0)"])
    finally:
        supervisor.stop(record)
