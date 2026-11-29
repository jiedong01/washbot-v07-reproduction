"""Menu -> web -> ROS -> actual P5 encoder -> isolated synthetic MCU.

This test never accesses a serial device, a non-loopback UDP address or a real
browser. Safety evidence is synthetic and must not be used by the installed driver.
"""
import asyncio
import json
import math
from contextlib import nullcontext
import os
from pathlib import Path
import random
import socket
import subprocess
import sys
import threading
import time
import uuid

import pytest
import yaml

from washbot_debug_control.manual_config import ManualConfigSession
from washbot_debug_control.manual_web_server import ManualWebServer
from washbot_debug_control.session.manifest import SessionStore
from washbot_debug_control.supervisor.ownership import inspect_pid
from test_manual_web_server import action, claim

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_base_driver/test'))
from protocol5_heading_loopback import FaultSchedule, HeadingUdpPeer  # noqa: E402
from protocol5_heading_model import decode_command  # noqa: E402


def port(ip):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


class Terminal:
    def __init__(self): self.quit = threading.Event()
    def poll(self): return 'q' if self.quit.is_set() else None


@pytest.mark.parametrize('exit_method', ['web', 'terminal', 'focus_stop', 'controller_disconnected', 'receipt_dropped', 'transitions', 'feedback_loss', 'driver_crash', 'jitter'])
def test_menu_web_and_real_driver_control_isolated_synthetic_mcu(tmp_path, monkeypatch, registry, exit_method):
    import washbot_debug_control.manual as manual
    import washbot_debug_control.manual_ros_startup as startup
    import washbot_debug_control.manual_web_entry as entry
    import washbot_debug_control.manual_web_workflow as workflow
    from washbot_debug_control.manual_ros_bridge import ManualRosBridge
    from washbot_debug_control.workflows import manual_drive

    executable = Path(os.environ['WASHBOT_TEST_ISOLATED_DRIVER']).resolve(strict=True)
    domain = random.SystemRandom().randrange(160, 190)
    prefix = '/washbot_debug_test/web_' + uuid.uuid4().hex
    topics = {name: prefix + '/' + name for name in
              ('command', 'receipt', 'mode', 'rearm', 'link', 'base', 'system', 'imu', 'diagnostics')}
    host_port, peer_port = port('127.0.0.1'), port('127.0.0.2')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(ROOT/'src/washbot_debug_control/config/isolated_udp.xml')}.items():
        monkeypatch.setenv(key, value)
    source = ROOT/'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    params = yaml.safe_load(source.read_text())['base_driver_node']['ros__parameters']
    params.update(transport='udp', local_ip='127.0.0.1', mcu_ip='127.0.0.2',
                  local_port=host_port, mcu_port=peer_port, serial_port='/__washbot_isolated__/no_serial',
                  verify_mcu_ip=True, verify_mcu_port=True, autonomous_mode=False)
    driver_config = tmp_path/'isolated_driver.yaml'
    driver_config.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    argv = [str(executable), '--ros-args', '--params-file', str(driver_config), '-r', f'__ns:={prefix}',
            '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1', '-p', 'mcu_ip:=127.0.0.2',
            '-p', f'local_port:={host_port}', '-p', f'mcu_port:={peer_port}',
            '-p', 'autonomous_mode:=false', '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true',
            '-p', 'state_timeout_ms:=200', '-p', 'cmd_timeout_ms:=250', '-p', 'session_id:=4660',
            '-p', f'cmd_topic:={prefix}/no_twist', '-p', f'base_state_topic:={topics["base"]}',
            '-p', f'base_link_state_topic:={topics["link"]}', '-p', f'system_state_topic:={topics["system"]}',
            '-p', f'imu_topic:={topics["imu"]}', '-p', f'diagnostics_topic:={topics["diagnostics"]}',
            '-p', f'mode_command_topic:={topics["mode"]}', '-p', f'communication_rearm_ack_topic:={topics["rearm"]}',
            '-r', f'/base/heading_command:={topics["command"]}',
            '-r', f'/base/heading_stop_receipt:={topics["receipt"]}']
    values = dict(state_timeout_ms=200, system_state_timeout_ms=300, imu_stale_threshold_ms=200,
                  cmd_timeout_ms=250, valid_ms=100, stopped_confirm_frames=3,
                  stopped_linear_threshold=.02, stopped_angular_threshold=.03)
    config_path = tmp_path/'manual.yaml'
    config_path.write_bytes((ROOT/'src/washbot_debug_control/config/manual_heading.yaml').read_bytes())
    if exit_method == 'transitions':
        # Exaggerated simulated turn input forces the lead limiter to engage;
        # the production default remains 5 degrees/s.
        config = yaml.safe_load(config_path.read_text())
        config['turn_degrees_per_second'] = 90.0
        config_path.write_text(yaml.safe_dump(config))
    peer = HeadingUdpPeer(('127.0.0.2', peer_port), ('127.0.0.1', host_port), 'synthetic')
    peer.model.robot_mode = 1; peer.model.task_state = 2
    received = []
    receive_timing, sent_timing, link_timing, input_timing = [], [], [], []
    jitter = {'heading_sends': 0, 'start': None, 'end': None}
    original_receive = peer.model.receive
    def observe_receive(packet, now):
        command = decode_command(packet)
        before_vx, before_yaw = peer.model.actual_vx_m_s, peer.model.yaw_rad
        receive_timing.append((time.monotonic(), now, command.sequence, command.mode, command.vx_mm_s))
        accepted = original_receive(packet, now)
        received.append((command, accepted, before_vx, before_yaw))
        return accepted
    peer.model.receive = observe_receive
    telemetry = []
    original_telemetry = peer._telemetry
    def observe_telemetry(elapsed, due):
        telemetry.append((time.monotonic(), elapsed, tuple(due)))
        return original_telemetry(elapsed, due)
    peer._telemetry = observe_telemetry
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 40.})
    child = session_thread = None
    state = {}; available = threading.Event(); result = {}; errors = []
    terminal = Terminal()
    drop_receipts = threading.Event()
    original_send, original_link = ManualRosBridge._send, ManualRosBridge.on_link
    def observe_ros_send(bridge, outgoing):
        if exit_method == 'jitter' and outgoing.mode == 'heading':
            jitter['heading_sends'] += 1
            if jitter['heading_sends'] == 6:
                # Simulate one upper-layer scheduling delay shorter than the
                # last wire lease and the original request validity.
                jitter['start'] = time.monotonic()
                time.sleep(.075)
                jitter['end'] = time.monotonic()
        sent_timing.append((time.monotonic(), outgoing.sequence, outgoing.mode, outgoing.valid_ms))
        return original_send(bridge, outgoing)
    def observe_ros_link(bridge, message):
        link_timing.append((time.monotonic(), message.reason, message.motion_allowed,
                            message.motion_inhibited, message.fresh_twist_required))
        return original_link(bridge, message)
    monkeypatch.setattr(ManualRosBridge, '_send', observe_ros_send)
    monkeypatch.setattr(ManualRosBridge, 'on_link', observe_ros_link)
    original_receipt = ManualRosBridge.on_receipt
    def on_receipt_unless_dropped(bridge, message):
        if not drop_receipts.is_set():
            original_receipt(bridge, message)
    monkeypatch.setattr(ManualRosBridge, 'on_receipt', on_receipt_unless_dropped)
    actual_run = workflow.run_web_session
    actual_open = entry.open_web_control

    class LoopbackWebServer(ManualWebServer):
        def __init__(self, authority, _host, requested_port, status_provider):
            super().__init__(authority, '127.0.0.1', requested_port, status_provider)
            state['status'] = status_provider

    def access(listening_port, token):
        state.update(port=listening_port, token=token)
        available.set()
        return {'urls': [], 'ssh_tunnels': [], 'forwarded_url': 'local-only'}

    def run_restricted(*args, **kwargs):
        return actual_run(*args, **kwargs, server_factory=LoopbackWebServer,
                          access_factory=access, output=lambda _line: None)

    def run_menu():
        try: result['session'] = manual_drive(SessionStore(tmp_path/'sessions'), registry)
        except BaseException as error: errors.append(error)

    try:
        worker.start()
        with (tmp_path/'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(argv, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            monkeypatch.setattr(sys, 'stdin', type('TTY', (), {'isatty': lambda _self: True})())
            monkeypatch.setattr(manual, 'control_lock', lambda _name: nullcontext())
            monkeypatch.setattr(manual, 'ensure_driver', lambda supervisor, _root:
                                supervisor.reuse('base_driver', inspect_pid(child.pid), read_only=True))
            monkeypatch.setattr(startup, 'query_heading_driver', lambda _root: (values, topics, {'synthetic': True}))
            monkeypatch.setattr(entry, 'open_manual_config', lambda _root: ManualConfigSession(config_path))
            monkeypatch.setattr(entry, 'open_web_control',
                                lambda root, config, terminal, supervisor: actual_open(
                                    root, config, terminal, supervisor, namespace=prefix))
            monkeypatch.setattr(entry, 'run_web_session', run_restricted)
            monkeypatch.setattr(workflow, 'terminal_input', lambda: nullcontext(terminal))
            session_thread = threading.Thread(target=run_menu, daemon=True); session_thread.start()
            assert available.wait(16.), f'web session did not start; errors={errors}; inspect driver.log'

            async def exercise():
                origin = f'http://127.0.0.1:{state["port"]}'
                url = f'ws://127.0.0.1:{state["port"]}/ws'
                owner, own = await claim(url, origin, state['token'])
                observer, obs = await claim(url, origin, state['token'])
                assert own['role'] == 'controller' and obs['role'] == 'observer'
                assert not (await action(observer, 'stop', 1))['ok']
                sequence = 0
                request_id = 1

                async def send(keys=(), mouse=()):
                    nonlocal sequence, request_id
                    sequence += 1; request_id += 1
                    response = await action(owner, 'input', request_id, sequence=sequence,
                                            keyboard=list(keys), mouse=list(mouse))
                    input_timing.append((time.monotonic(), sequence, tuple(keys), tuple(mouse),
                                         response['ok'], response.get('reason')))
                    assert response['ok'], response

                async def hold(keys, duration=.8, mouse=()):
                    deadline = time.monotonic() + duration
                    while time.monotonic() < deadline:
                        await send(keys, mouse)
                        await asyncio.sleep(.06)

                async def release_and_wait():
                    deadline = time.monotonic() + 2.
                    while time.monotonic() < deadline:
                        await send()
                        if not peer.model.active and state['status']().get('stopped_confirmed'):
                            return
                        await asyncio.sleep(.05)
                    raise AssertionError('synthetic STOP feedback was not confirmed')

                await asyncio.sleep(.12)
                start_x = peer.model.x_m
                await hold(('w',), mouse=('w',))
                if exit_method == 'jitter':
                    assert jitter['start'] is not None and jitter['end'] is not None
                    assert jitter['end'] - jitter['start'] >= .07
                    assert not any(row[1] == 'heading_input_latched_stop' and row[0] >= jitter['start']
                                   for row in link_timing), 'short renewal gap latched motion'
                    assert peer.model.active, 'short renewal gap interrupted the synthetic MCU'
                assert peer.model.x_m > start_x + .005 and abs(peer.model.target_vx_m_s) <= .051
                await release_and_wait()
                before_yaw = peer.model.yaw_rad
                await hold(('a',))
                assert peer.model.yaw_rad > before_yaw + .005
                await release_and_wait()
                before_yaw = peer.model.yaw_rad
                await hold(('d',))
                assert peer.model.yaw_rad < before_yaw - .005
                await release_and_wait()
                before_x = peer.model.x_m
                await hold(('s',))
                assert peer.model.x_m < before_x - .005
                await release_and_wait()
                await hold(('w',), .4)
                await hold(('w', 'a'), .35)
                assert not peer.model.active
                await hold(('w',), .35)
                assert not peer.model.active
                await release_and_wait()
                await hold(('w',), .5)
                assert peer.model.active
                if exit_method == 'transitions':
                    # Switching directly from forward to reverse sends STOP,
                    # then executes the still-held reverse only after stopping.
                    start = len(received)
                    await hold(('s',), 1.3)
                    frames = received[start:]
                    reverse = next((i for i, (cmd, ok, _, _) in enumerate(frames)
                                    if ok and cmd.mode == 1 and cmd.vx_mm_s < 0), None)
                    assert reverse is not None, 'held reverse did not start after stopping'
                    assert any(ok and cmd.mode == 0 for cmd, ok, _, _ in frames[:reverse])
                    assert abs(frames[reverse][2]) <= .025, 'reverse began before simulated stop'
                    assert peer.model.actual_vx_m_s < 0

                    # Release the next direction while STOP is pending; it must
                    # not be queued and executed after the stop confirmation.
                    start = len(received)
                    deadline = time.monotonic() + 1.
                    waiting = False
                    while time.monotonic() < deadline:
                        await send(('a',))
                        if state['status']().get('phase') == 'waiting_stop':
                            waiting = True
                            break
                        await asyncio.sleep(.02)
                    assert waiting, 'direction switch never entered waiting_stop'
                    await hold((), .8)
                    frames = received[start:]
                    stop = next((i for i, (cmd, ok, _, _) in enumerate(frames)
                                 if ok and cmd.mode == 0), None)
                    assert stop is not None
                    assert not any(ok and cmd.mode == 1 for cmd, ok, _, _ in frames[stop + 1:])
                    assert not peer.model.active

                    # Use a faster configured target advance to exercise the
                    # 10-degree bound against the simulated finite-rate plant.
                    errors = []
                    deadline = time.monotonic() + 1.
                    while time.monotonic() < deadline:
                        await send(('a',))
                        status = state['status']()
                        if status.get('phase') == 'active' and status.get('heading_error_rad') is not None:
                            errors.append(status['heading_error_rad'])
                        await asyncio.sleep(.05)
                    assert errors and max(errors) >= math.radians(8), errors
                    assert max(abs(error) for error in errors) <= math.radians(10) + .005, errors
                    assert peer.model.actual_wz_rad_s > 0

                    # Opposite turn first stops and then starts its new target
                    # near the measured, stopped heading, not the old target.
                    start = len(received)
                    await hold(('d',), 1.2)
                    frames = received[start:]
                    stopped = next((i for i, (cmd, ok, _, _) in enumerate(frames)
                                    if ok and cmd.mode == 0), None)
                    assert stopped is not None
                    turn = next((i for i in range(stopped + 1, len(frames))
                                 if frames[i][1] and frames[i][0].mode == 1), None)
                    assert turn is not None, 'held opposite turn did not start'
                    cmd, _, _, yaw = frames[turn]
                    error = math.atan2(math.sin(cmd.heading_mrad / 1000. - yaw),
                                       math.cos(cmd.heading_mrad / 1000. - yaw))
                    assert abs(error) < .04, error
                    assert peer.model.actual_wz_rad_s < 0
                if exit_method == 'focus_stop':
                    sequence += 1; request_id += 1
                    assert (await action(owner, 'focus', request_id, sequence=sequence))['ok']
                    sequence += 1; request_id += 1
                    denied = await action(owner, 'input', request_id, sequence=sequence,
                                          keyboard=['w'], mouse=[])
                    assert not denied['ok'], 'held input resumed after focus loss'
                    await release_and_wait()
                    assert not peer.model.active
                    await hold(('w',), .5)
                    assert peer.model.active, 'fresh input did not resume after neutral'
                if exit_method in ('web', 'focus_stop', 'receipt_dropped', 'transitions', 'jitter'):
                    if exit_method == 'receipt_dropped':
                        drop_receipts.set()
                    assert (await action(owner, 'stop', request_id + 1))['ok']
                elif exit_method == 'terminal':
                    terminal.quit.set()
                    await asyncio.to_thread(session_thread.join, 5.)
                    assert not session_thread.is_alive(), 'terminal Q did not end the session'
                elif exit_method == 'driver_crash':
                    # Only the isolated, loopback-only test driver is killed;
                    # the synthetic MCU remains running to exercise watchdog.
                    child.kill()
                    await asyncio.to_thread(child.wait, 3.)
                    await asyncio.to_thread(session_thread.join, 6.)
                    assert not session_thread.is_alive(), 'driver crash did not end session'
                    deadline = time.monotonic() + 2.
                    while time.monotonic() < deadline and peer.model.active:
                        await asyncio.sleep(.02)
                    assert not peer.model.active, 'synthetic MCU watchdog did not stop'
                elif exit_method == 'feedback_loss':
                    # Explicitly interrupt both directions of the synthetic UDP
                    # peer. When it returns, the old web input must stay dead.
                    peer.faults = FaultSchedule(disconnect_at=time.monotonic() - peer._origin,
                                                disconnect_duration=.7)
                    await asyncio.to_thread(session_thread.join, 6.)
                    assert not session_thread.is_alive(), 'feedback loss did not end session'
                    start = len(received)
                    await asyncio.sleep(.9)
                    assert not peer.model.active, 'old input resumed after synthetic link returned'
                    assert not any(ok and cmd.mode == 1 for cmd, ok, _, _ in received[start:])
                else:
                    await owner.close()
                    await asyncio.to_thread(session_thread.join, 6.)
                    assert not session_thread.is_alive(), 'disconnect did not end the session'
                await observer.close(); await owner.close()

            asyncio.run(exercise())
            session_thread.join(timeout=6)
            assert not session_thread.is_alive(), 'menu did not finish after STOP'
            assert not errors, errors
            if exit_method in ('controller_disconnected', 'receipt_dropped', 'feedback_loss', 'driver_crash'):
                assert result['session'].result != 'COMPLETED'
                if exit_method == 'controller_disconnected':
                    assert 'controller_disconnected' in str(result['session'].failure_reason)
            else:
                assert result['session'].result == 'COMPLETED'
            assert not peer.model.active
            from washbot_debug_control.logs import read_recent
            rows = read_recent(tmp_path, SessionStore(tmp_path / 'sessions'), 'task', limit=1000)
            evidence = '\n'.join(line for row in rows for line in row['lines'])
            for field in ('target_heading_rad', 'actual_heading_rad', 'heading_error_rad',
                          'feedback_fresh', 'feedback_age_s', 'stopped_confirmed',
                          'manual_settings', 'configuration'):
                assert field in evidence, f'missing task log field: {field}'
            assert state['token'] not in evidence, 'session credential leaked to task logs'
            if exit_method in ('receipt_dropped', 'feedback_loss', 'driver_crash'):
                assert ('stop_unconfirmed' in evidence or '停稳未确认' in evidence
                        or 'stop_not_confirmed' in evidence), 'missing stop-unconfirmed reason'
            if exit_method != 'driver_crash':
                assert child.poll() is None, 'reused external test driver was unexpectedly terminated'
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try: child.wait(timeout=4)
            except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=4)
        peer.stop()
        if worker.is_alive(): worker.join(timeout=3)
        if session_thread is not None and session_thread.is_alive(): session_thread.join(timeout=3)
        # Bounded synthetic-only timing evidence for any intermittent failure.
        (tmp_path/'sim_timing.json').write_text(json.dumps({
            'jitter': jitter, 'telemetry': telemetry[-3000:], 'receive_timing': receive_timing[-3000:],
            'sent_timing': sent_timing[-3000:], 'link_timing': link_timing[-3000:],
            'input_timing': input_timing[-3000:],
            'commands': [{'seq': cmd.sequence, 'mode': cmd.mode, 'vx_mm_s': cmd.vx_mm_s,
                          'heading_mrad': cmd.heading_mrad, 'accepted': ok,
                          'before_vx': vx, 'before_yaw': yaw}
                         for cmd, ok, vx, yaw in received[-3000:]],
        }))
        assert not worker.is_alive()
