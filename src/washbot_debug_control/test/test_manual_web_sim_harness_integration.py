"""Human preview harness is loopback-only and exercises the actual web workflow."""
import asyncio
import json
import os
from pathlib import Path
import pty
import re
import select
import signal
import subprocess
import sys
import time
import urllib.request
from urllib.parse import urlsplit

import pytest
import yaml

from test_manual_web_server import action, claim

ROOT = Path(__file__).resolve().parents[3]
HARNESS = ROOT / 'src/washbot_debug_control/test/manual_web_sim_harness.py'


@pytest.mark.parametrize('exit_method', ['stop', 'sustained', 'process_stall', 'disconnect', 'terminal', 'terminal_disconnect'])
def test_interactive_simulation_serves_marked_web_and_stops(tmp_path, exit_method):
    driver = Path(os.environ['WASHBOT_TEST_ISOLATED_DRIVER']).resolve(strict=True)
    if not tmp_path.resolve().is_relative_to((ROOT / 'codex_product').resolve()):
        pytest.skip('specify --basetemp under the task-owned codex_product directory')
    master, slave = pty.openpty()
    child = None
    try:
        child = subprocess.Popen(
            [sys.executable, '-u', str(HARNESS), '--driver', str(driver),
             '--output-root', str(tmp_path), '--duration-seconds', '60'],
            stdin=slave, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            env=os.environ.copy())
        os.close(slave)
        slave = None
        deadline = time.monotonic() + 25
        output = bytearray()
        match = None
        while time.monotonic() < deadline and child.poll() is None:
            ready, _, _ = select.select([child.stdout], [], [], .2)
            if ready:
                chunk = os.read(child.stdout.fileno(), 4096)
                if not chunk:
                    break
                output.extend(chunk)
                match = re.search(rb'SIM_URL=(http://127\.0\.0\.1:\d+/#([A-Za-z0-9_-]+))', output)
                if match:
                    break
        assert match is not None, 'simulation preview did not start; inspect its task-owned logs'
        url, token = match.group(1).decode(), match.group(2).decode()
        parsed = urlsplit(url)
        origin = f'{parsed.scheme}://{parsed.netloc}'
        with urllib.request.urlopen(origin + '/', timeout=2) as response:
            assert b'id="simulation-badge"' in response.read()

        stalled = {}
        async def exercise():
            nonlocal master
            ws, grant = await claim(f'ws://{parsed.netloc}/ws', origin, token)
            try:
                assert grant['role'] == 'controller'
                ready = False
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    state = json.loads(await asyncio.wait_for(ws.recv(), 1))
                    if state.get('type') == 'state':
                        assert state['status'].get('simulated') is True
                        if state['status'].get('ready') is True:
                            ready = True
                            break
                assert ready
                # The longer case exercises real elapsed time and repeated GC scheduling.
                for seq in range(1, 501 if exit_method == 'sustained' else 13):
                    response = await action(ws, 'input', seq, sequence=seq,
                                            keyboard=['w'], mouse=[])
                    assert response['ok']
                    await asyncio.sleep(.06)
                seen_velocity = False
                deadline = time.monotonic() + .25
                while time.monotonic() < deadline:
                    state = json.loads(await asyncio.wait_for(ws.recv(), 1))
                    if (state.get('type') == 'state'
                            and (state['status'].get('actual_vx_mps') or 0) > .005):
                        seen_velocity = True
                        break
                assert seen_velocity, 'synthetic plant did not report forward motion'
                if exit_method in ('stop', 'sustained'):
                    assert (await action(ws, 'stop', 1000))['ok']
                elif exit_method == 'process_stall':
                    # Suspend only the test web/control process. The separate
                    # simulated MCU must stop and must not accept a stale restart.
                    stalled['start'] = time.monotonic()
                    os.kill(child.pid, signal.SIGSTOP)
                    try:
                        await asyncio.sleep(.4)
                    finally:
                        stalled['resume'] = time.monotonic()
                        os.kill(child.pid, signal.SIGCONT)
                    await asyncio.to_thread(child.wait, 8)
                elif exit_method == 'terminal':
                    os.write(master, b'Q')
                    await asyncio.to_thread(child.wait, 8)
                elif exit_method == 'terminal_disconnect':
                    os.close(master)
                    master = None
                    await asyncio.to_thread(child.wait, 8)
                else:
                    assert (await action(ws, 'input', 99, sequence=13,
                                         keyboard=['w'], mouse=[]))['ok']
            finally:
                await ws.close()

        asyncio.run(exercise())
        child.wait(timeout=8)
        assert child.returncode == (0 if exit_method in ('stop', 'sustained', 'terminal') else 1)
        runs = [p for p in tmp_path.glob('manual_sim_*') if p.is_dir()]
        assert len(runs) == 1
        result = json.loads((runs[0] / 'result.json').read_text())
        params = yaml.safe_load((runs[0] / 'driver.yaml').read_text())['/**']['ros__parameters']
        assert not result['cleanup_errors']
        if exit_method == 'stop':
            diagnostic_path = runs[0] / 'web_liveness_diagnostics.json'
            assert diagnostic_path.is_file(), '模拟会话未生成租约时序诊断文件'
            diagnostic_text = diagnostic_path.read_text(encoding='utf-8')
            if token in diagnostic_text:
                pytest.fail('模拟诊断文件包含会话访问凭据', pytrace=False)
            diagnostic = json.loads(diagnostic_text)
            assert diagnostic['schema_version'] == 1
            assert isinstance(diagnostic['dropped_events'], int)
            events = diagnostic['events']
            assert isinstance(events, list)
            kinds = {event['event'] for event in events}
            assert {'claim', 'input', 'ping_sent', 'pong_received',
                    'session_end'} <= kinds
            allowed_fields = {'event', 'monotonic_ms', 'role', 'result',
                              'ping_rtt_ms', 'input_count', 'reason',
                              'session_status', 'simulated'}
            assert all(set(event) <= allowed_fields for event in events)
        if exit_method in ('stop', 'sustained'):
            assert result['outcome'] == 'stopped' and result['reason'] == 'operator_requested_exit'
        elif exit_method == 'terminal':
            assert result['outcome'] == 'stopped' and result['reason'] == 'terminal_requested_exit'
        elif exit_method == 'process_stall':
            assert result['reason'] in ('heading_input_latched_stop', 'lease_timeout',
                                        'input_timeout', 'feedback_unavailable')
            evidence = json.loads((runs[0] / 'simulator_evidence.json').read_text())
            assert not evidence['final_active']
            assert any(stalled['start'] <= at <= stalled['resume'] and not active
                       for at, active, _source in evidence['transitions'])
            assert not any(at >= stalled['resume'] and mode == 1 and accepted
                           for at, _sequence, mode, accepted in evidence['commands'])
        elif exit_method == 'terminal_disconnect':
            assert result['reason'] == 'terminal_closed'
            assert result['outcome'] == 'stopped' and result['configuration'] == 'discarded'
        else:
            assert result['reason'] == 'controller_disconnected'
        assert (params['local_ip'], params['mcu_ip'], params['transport']) == (
            '127.0.0.1', '127.0.0.2', 'udp')
        assert token not in (runs[0] / 'result.json').read_text()
        assert token not in (runs[0] / 'driver.log').read_text()
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=5)
        if slave is not None:
            os.close(slave)
        if master is not None:
            os.close(master)


def test_harness_rejects_non_test_driver_and_invalid_duration(tmp_path):
    driver = Path(os.environ['WASHBOT_TEST_BASE_DRIVER']).resolve(strict=True)
    result = subprocess.run([sys.executable, str(HARNESS), '--driver', str(driver),
                             '--output-root', str(tmp_path), '--duration-seconds', '60'],
                            capture_output=True, text=True, timeout=5)
    assert result.returncode != 0
    assert 'isolated test executable' in result.stderr
    result = subprocess.run([sys.executable, str(HARNESS), '--driver', str(driver),
                             '--output-root', str(tmp_path), '--duration-seconds', '0'],
                            capture_output=True, text=True, timeout=5)
    assert result.returncode != 0
    assert 'duration must be between' in result.stderr
