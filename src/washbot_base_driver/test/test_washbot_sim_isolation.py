"""The reusable launcher must execute commands inside its private sandbox."""
from pathlib import Path
import subprocess
import sys
import uuid

import pytest

ROOT = Path(__file__).resolve().parents[3]
WRAPPER = ROOT / 'tools/washbot_sim/isolation/run_isolated.sh'


def task_dir(tmp_path):
    if not tmp_path.resolve().is_relative_to((ROOT / 'codex_product').resolve()):
        pytest.skip('use a unique --basetemp inside workspace codex_product')
    return tmp_path


def test_executes_command_with_private_tmp(tmp_path):
    task = task_dir(tmp_path)
    name = 'washbot_isolation_' + uuid.uuid4().hex
    host_file = Path('/tmp') / name
    assert not host_file.exists()
    code = "from pathlib import Path; Path('/tmp/" + name + "').write_text('private'); print('ISOLATED_COMMAND_EXECUTED')"
    result = subprocess.run([str(WRAPPER), '--artifacts', str(task), '--', sys.executable, '-c', code],
                            cwd=ROOT, capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert 'PASS: isolated network, loopback and device visibility' in result.stdout
    assert 'ISOLATED_COMMAND_EXECUTED' in result.stdout
    assert not host_file.exists(), 'sandbox /tmp escaped into the host'


def test_propagates_failure_exit_code(tmp_path):
    task = task_dir(tmp_path)
    result = subprocess.run([str(WRAPPER), '--artifacts', str(task), '--', sys.executable, '-c',
                             "print('FAILURE_COMMAND_EXECUTED'); raise SystemExit(7)"],
                            cwd=ROOT, capture_output=True, text=True, timeout=30)
    assert result.returncode == 7
    assert 'FAILURE_COMMAND_EXECUTED' in result.stdout


def test_rejects_artifacts_outside_workspace():
    result = subprocess.run([str(WRAPPER), '--artifacts', '/tmp', '--', '/usr/bin/true'],
                            cwd=ROOT, capture_output=True, text=True, timeout=10)
    assert result.returncode == 2
    assert 'artifacts must be below' in result.stderr
