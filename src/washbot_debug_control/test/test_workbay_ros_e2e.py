"""Opt-in end-to-end V2 runner -> real DDS/types -> failure/cleanup evidence."""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import pytest

ENABLED = os.environ.get('WASHBOT_V2_ROS_TEST') == '1'
pytestmark = pytest.mark.skipif(not ENABLED, reason='Requires explicit isolated ROS backend, Humble and real washbot interfaces')
from washbot_debug_tests.workbay import IsolatedBackend, WorkbayRunner, compile_execution, MODES
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.supervisor.ownership import inspect_pid
from washbot_debug_control.supervisor.process import Supervisor
from washbot_debug_control.storage import atomic_json

CASES = [('complete', 'COMPLETED'), ('readiness_reject', 'READINESS_FAILED'),
         ('service_reject', 'READINESS_FAILED'), ('service_timeout', 'TIMEOUT'),
         ('data_stop', 'READINESS_FAILED'), ('status_stop', 'READINESS_FAILED'), ('stale_header', 'READINESS_FAILED'),
         ('session_mismatch', 'READINESS_FAILED'), ('generation_mismatch', 'READINESS_FAILED'),
         ('process_exit', 'CLEANUP_FAILED'), ('cancel', 'USER_ABORT'),
         ('cancel_unconfirmed', 'CLEANUP_FAILED'), ('cancel_nonzero', 'CLEANUP_FAILED'), ('abort_reject', 'CLEANUP_FAILED')]


def request_cancel_after_start(directory, event, stop):
    while not stop.wait(.02):
        for path in directory.glob('*/execution_trace.json'):
            trace = json.loads(path.read_text())
            if any(row['step'] == 'task_request' for row in trace):
                event.set()
                return


@pytest.mark.parametrize('mode', MODES)
@pytest.mark.parametrize('scenario,expected', CASES)
def test_workbay_real_chain(planner, tmp_path, mode, scenario, expected):
    backend = IsolatedBackend(scenario=scenario)
    backend.validate()
    plan = planner.plan(mode, environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'start': 'START'})
    store = SessionStore(tmp_path / 'sessions')
    runner = WorkbayRunner(store)
    event, stop = threading.Event(), threading.Event()
    thread = None
    if scenario in ('cancel', 'cancel_unconfirmed', 'cancel_nonzero', 'abort_reject'):
        thread = threading.Thread(target=request_cancel_after_start, args=(store.directory, event, stop))
        thread.start()
    try:
        session = runner.execute(planner, plan, backend=backend, cancel=event.is_set)
    finally:
        stop.set()
        if thread:
            thread.join(timeout=2)
            assert not thread.is_alive()
    path = store.directory / session.session_id
    assert session.result == expected, (session.failure_reason, path)
    trace = json.loads((path / 'execution_trace.json').read_text())
    steps = [row['step'] for row in trace]
    assert steps[0] == 'inputs_config'
    assert steps[-1] == 'cleanup'
    assert all(p['state'] in ('stopped', 'exited') for p in session.processes)
    assert runner.supervisor.rollback() == []  # Real repeated cleanup, not a stub.
    assert json.loads((path / 'result.json').read_text())['hardware_acceptance'] == 'NOT_TESTED'
    if scenario == 'complete':
        assert session.state.value == 'COMPLETED'
        assert steps.index('readiness') < steps.index('user_gate') < steps.index('task_request') < steps.index('monitor')
        bound = json.loads((path / 'execution.json').read_text())
        for process in session.processes:
            row = next(r for r in trace if r['step'] == 'start' and r['component'] == process['component'])
            assert process['command'] == row['argv']
        assert bound['inputs']['start'] == 'START'
        peer_configs = [r['evidence'] for r in trace if r['step'] == 'peer_config']
        assert len(peer_configs) == 2
        assert all(p['source_argv'] == bound['source_argv'] for p in peer_configs)
        if mode == '48.1':
            assert 'nav2_readiness' in steps
    elif scenario == 'readiness_reject':
        assert 'task_request' not in steps
    elif scenario in ('cancel_unconfirmed', 'cancel_nonzero', 'abort_reject', 'process_exit'):
        assert 'abort_unconfirmed' in steps
        primary = session.failure_reason['primary_failure']['code']
        assert primary == ('RUNTIME_PROCESS_DIED' if scenario == 'process_exit' else 'USER_ABORT')
    else:
        assert 'abort_confirmed' in steps
        if scenario not in ('service_reject', 'service_timeout'):
            assert 'task_request' in steps
        expected_reason = {'data_stop': 'lease expired', 'status_stop': 'monitor data expired', 'stale_header': 'lease expired',
                           'session_mismatch': 'boot/session mismatch',
                           'generation_mismatch': 'generation changed',
                           'service_reject': 'Task service rejected', 'service_timeout': 'Service timeout'}
        if scenario in expected_reason:
            assert expected_reason[scenario] in session.failure_reason['reason']


@pytest.mark.parametrize('mode', MODES)
def test_user_gate_refusal_before_task(planner, tmp_path, mode):
    plan = planner.plan(mode, environment={}, inputs={'serial': '/dev/washbot_debug_fake'})
    store = SessionStore(tmp_path / 'gate')
    result = WorkbayRunner(store).execute(planner, plan, backend=IsolatedBackend(), confirm=lambda stage: 'no')
    assert result.result == 'USER_ABORT', result.failure_reason
    trace = json.loads((store.directory / result.session_id / 'execution_trace.json').read_text())
    assert not any(row['step'] == 'task_request' for row in trace)
    assert any(row['step'] == 'abort_confirmed' for row in trace)


def test_external_fake_base_reused_and_never_killed(planner, tmp_path):
    plan = planner.plan('48.1-legacy', environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'start': 'START'})
    backend = IsolatedBackend()
    execution = compile_execution(planner, plan, backend)
    owner_path = tmp_path / 'external_owner'
    owner_path.mkdir()
    atomic_json(owner_path / 'execution.json', execution)
    owner = Supervisor('fixture-owner', owner_path)
    owner.start('base_driver', backend.command('base_driver', execution, owner_path / 'execution.json'), dict(os.environ))
    try:
        identity = inspect_pid(owner.records['base_driver'].pid)
        runner = WorkbayRunner(SessionStore(tmp_path / 'reuse'))
        result = runner.execute(planner, plan, backend=backend, external={'base_driver': identity})
        assert result.result == 'COMPLETED', result.failure_reason
        assert inspect_pid(identity.pid) == identity
        assert runner.supervisor.rollback() == []
        assert owner.poll('base_driver') is None
        external = next(p for p in result.processes if p['component'] == 'base_driver')
        assert external['ownership'] == 'EXTERNAL_REUSED' and not external['started_by_session']
    finally:
        assert owner.rollback() == []  # Only creator can terminate this fixture.


def test_unrelated_external_process_is_rejected_and_survives(planner, tmp_path):
    child = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'])
    try:
        identity = inspect_pid(child.pid)
        plan = planner.plan('48.2', environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'start': 'START'})
        result = WorkbayRunner(SessionStore(tmp_path)).execute(planner, plan, backend=IsolatedBackend(), external={'base_driver': identity})
        assert result.result == 'CONFIG_ERROR'
        assert child.poll() is None
        assert not result.processes
    finally:
        child.terminate()
        child.wait(timeout=3)


@pytest.mark.parametrize('mode', MODES)
def test_receive_lease_survives_slow_evidence_writes(planner, tmp_path, monkeypatch, mode):
    import washbot_debug_tests.workbay as runner_module
    write = runner_module.atomic_json
    delayed = []
    def slow_trace(path, value):
        if path.name == 'execution_trace.json' and value[-1]['step'] in ('readiness', 'user_gate'):
            delayed.append(value[-1]['step'])
            time.sleep(.45)  # Longer than the unchanged 300 ms lease.
        return write(path, value)
    monkeypatch.setattr(runner_module, 'atomic_json', slow_trace)
    plan = planner.plan(mode, environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'start': 'START'})
    result = WorkbayRunner(SessionStore(tmp_path / 'slow_write')).execute(planner, plan, backend=IsolatedBackend())
    assert result.result == 'COMPLETED', result.failure_reason
    assert delayed == ['readiness', 'user_gate']
    assert all(p['state'] in ('stopped', 'exited') for p in result.processes)
    assert not any(t.name == 'workbay-ros-receiver' for t in threading.enumerate())


@pytest.mark.parametrize('mode', MODES)
def test_short_task_transition_survives_delayed_post_request_evidence(planner, tmp_path, monkeypatch, mode):
    import washbot_debug_tests.workbay as runner_module
    write = runner_module.atomic_json
    delayed = []
    def slow_trace(path, value):
        if path.name == 'execution_trace.json' and value[-1]['step'] == 'task_request':
            delayed.append('task_request')
            time.sleep(1.6)  # Beyond fake task completion, not a longer monitor lease.
        return write(path, value)
    monkeypatch.setattr(runner_module, 'atomic_json', slow_trace)
    plan = planner.plan(mode, environment={}, inputs={'serial': '/dev/washbot_debug_fake', 'start': 'START'})
    result = WorkbayRunner(SessionStore(tmp_path / 'slow_request')).execute(planner, plan, backend=IsolatedBackend())
    assert result.result == 'COMPLETED', result.failure_reason
    assert delayed == ['task_request']
    assert all(p['state'] in ('stopped', 'exited') for p in result.processes)
