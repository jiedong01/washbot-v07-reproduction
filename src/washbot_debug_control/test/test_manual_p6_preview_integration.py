"""Exercise the host-loopback preview without opening a real browser."""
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

import pytest
from websockets.sync.client import connect
from websockets.exceptions import ConnectionClosed

ROOT = Path(__file__).resolve().parents[3]


@pytest.mark.parametrize('exit_method', ['web_stop', 'terminal', 'disconnect', 'parent_loss', 'duration_limit'])
def test_isolated_preview_websocket_and_shutdown(tmp_path, exit_method):
    if not tmp_path.resolve().is_relative_to((ROOT / 'codex_product').resolve()):
        pytest.skip('use a unique --basetemp under this workspace codex_product')
    master, slave = pty.openpty()
    child = subprocess.Popen([sys.executable, '-u', '-m',
                              'tools.washbot_sim.p6_rc1.manual_preview',
                              '--artifacts', str(tmp_path), '--duration-seconds',
                              '15' if exit_method == 'duration_limit' else '90'],
                             cwd=ROOT, stdin=slave, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, env=os.environ.copy(), start_new_session=True)
    os.close(slave)
    output = bytearray()
    token = None
    try:
        deadline = time.monotonic() + 45
        match = None
        while time.monotonic() < deadline and child.poll() is None:
            ready, _, _ = select.select((child.stdout,), (), (), .2)
            if ready:
                chunk = os.read(child.stdout.fileno(), 4096)
                if not chunk:
                    break
                output.extend(chunk)
                match = re.search(rb'SIM_URL=http://127\.0\.0\.1:(\d+)/#([A-Za-z0-9_-]+)', output)
                if match:
                    break
        if match is None:
            # Report only launcher diagnostics. Web URLs and access tokens remain private.
            diagnostics = [line.decode(errors='replace') for line in output.splitlines()
                           if line.startswith((b'unshare:', b'mount:', b'Refusing:'))]
            pytest.fail(f'preview did not advertise its isolated URL (exit={child.poll()}): {diagnostics}')
        port, token = int(match.group(1)), match.group(2).decode('ascii')
        origin = 'http://127.0.0.1:' + str(port)
        for resource in ('/', '/controller.js'):
            with urllib.request.urlopen(origin + resource, timeout=4) as response:
                assert response.status == 200 and response.read()
        with connect('ws://127.0.0.1:' + str(port) + '/ws', origin=origin,
                     open_timeout=4, close_timeout=2) as ws:
            ws.send(json.dumps({'type': 'claim', 'access_token': token}))
            claimed = ready = False
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and not (claimed and ready):
                msg = json.loads(ws.recv(timeout=2))
                claimed |= msg.get('type') == 'claimed' and msg.get('role') == 'controller'
                ready |= msg.get('type') == 'state' and msg.get('status', {}).get('ready') is True
            assert claimed and ready
            seq = 0
            accepted = False
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and not accepted:
                seq += 1
                ws.send(json.dumps({'type':'input', 'id':seq, 'sequence':seq, 'keyboard':['w'], 'mouse':[]}))
                end = time.monotonic() + .08
                while time.monotonic() < end:
                    try:
                        msg = json.loads(ws.recv(timeout=.08))
                    except TimeoutError:
                        break
                    if msg.get('type') == 'state' and msg.get('status', {}).get('goal_accepted') is True:
                        accepted = True
                        break
            assert accepted, 'simulated owner never reported the requested goal'
            if exit_method == 'web_stop':
                seq += 1
                ws.send(json.dumps({'type':'input', 'id':seq, 'sequence':seq, 'keyboard':[], 'mouse':[]}))
                stop_id = seq + 1
                ws.send(json.dumps({'type':'stop', 'id':stop_id}))
                stopped = False
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline:
                    msg = json.loads(ws.recv(timeout=2))
                    if msg.get('type') == 'result' and msg.get('id') == stop_id:
                        stopped = msg.get('ok') is True
                        break
                assert stopped, 'preview stop request was not accepted'
            elif exit_method == 'terminal':
                os.write(master, b'q\n')
            elif exit_method == 'disconnect':
                ws.close()
            elif exit_method == 'parent_loss':
                # Kill only the host preview, leaving the sandbox to detect loss.
                os.kill(child.pid, signal.SIGKILL)
            else:
                deadline = time.monotonic() + 20
                while child.poll() is None and time.monotonic() < deadline:
                    seq += 1
                    sent_at = time.monotonic()
                    try:
                        ws.send(json.dumps({'type':'input', 'id':seq, 'sequence':seq, 'keyboard':['w'], 'mouse':[]}))
                        # Drain both action replies and periodic states so the
                        # synchronous client's bounded queue cannot block ping handling.
                        while time.monotonic() - sent_at < .08:
                            try:
                                ws.recv(timeout=max(.001, .08 - (time.monotonic() - sent_at)))
                            except TimeoutError:
                                break
                    except ConnectionClosed:
                        break
            # Q/STOP keeps the page connected; disconnect and parent loss are deliberate.
            child.wait(timeout=20)
            expected_exit = 1 if exit_method == 'disconnect' else -signal.SIGKILL if exit_method == 'parent_loss' else 0
            assert child.returncode == expected_exit, 'preview exit did not match session outcome'
        cases = list(tmp_path.glob('preview_*'))
        assert len(cases) == 1
        deadline = time.monotonic() + 15
        while (cases[0] / 'web.sock').exists() and time.monotonic() < deadline:
            time.sleep(.05)
        assert not (cases[0] / 'web.sock').exists(), 'isolated owner did not clean up after parent loss'
        for path in cases[0].rglob('*'):
            if path.is_file() and not path.is_symlink():
                assert token.encode() not in path.read_bytes(), 'access token leaked into preview artifacts'
        sessions = list((cases[0] / 'sessions').glob('*/session.json'))
        assert len(sessions) == 1
        session = json.loads(sessions[0].read_text())
        if exit_method in ('disconnect', 'parent_loss'):
            assert session['result'] != 'COMPLETED' and session['failure_reason'] is not None
            if exit_method == 'disconnect':
                assert 'controller_disconnected' in session['failure_reason']['reason']
            assert any(row.get('name') == 'manual_stop' and
                       row.get('observed', {}).get('outcome') in ('stopped', 'stop_unconfirmed')
                       for row in session['readiness_results'])
        else:
            assert session['result'] == 'COMPLETED' and session['failure_reason'] is None
            assert any(row.get('name') == 'manual_stop' and row.get('status') == 'PASS'
                       and row.get('observed', {}).get('outcome') == 'stopped'
                       for row in session['readiness_results'])
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGTERM)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait(timeout=3)
        os.close(master)
