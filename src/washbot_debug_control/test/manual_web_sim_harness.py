#!/usr/bin/env python3
"""Human-operated P5 web preview using only an isolated synthetic MCU.

Run on Sunrise in a dedicated terminal. The server listens on 127.0.0.1;
use SSH port forwarding from the operator's computer. It cannot control hardware.
"""
import argparse
from collections import deque
import json
import multiprocessing
import os
from pathlib import Path
import random
import socket
import subprocess
import sys
import time
import uuid

import yaml

from manual_web_liveness_diagnostics import (
    PingTracingWebSocket, WebLivenessDiagnostics, observe_transport_failures)


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_base_driver/test'))
from protocol5_heading_loopback import HeadingUdpPeer  # noqa: E402
from protocol5_heading_model import decode_command  # noqa: E402


def _port(address):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((address, 0))
        return sock.getsockname()[1]


def _synthetic_peer(peer_port, host_port, duration, started, stop, run_dir):
    # A separate process represents an independently scheduled MCU. Its UDP
    # implementation enforces loopback-only addresses as an additional guard.
    peer = HeadingUdpPeer(('127.0.0.2', peer_port), ('127.0.0.1', host_port), 'synthetic')
    peer.model.robot_mode = 1
    peer.model.task_state = 2
    peer._stop = stop
    commands, transitions = deque(maxlen=2048), deque(maxlen=512)
    receive, tick = peer.model.receive, peer.model.tick
    def record_receive(packet, now):
        command = decode_command(packet)
        previous = peer.model.active
        accepted = receive(packet, now)
        now_monotonic = time.monotonic()
        commands.append((now_monotonic, command.sequence, command.mode, accepted))
        if peer.model.active != previous:
            transitions.append((now_monotonic, peer.model.active, 'receive'))
        return accepted
    def record_tick(now):
        previous = peer.model.active
        tick(now)
        if peer.model.active != previous:
            transitions.append((time.monotonic(), peer.model.active, 'tick'))
    peer.model.receive, peer.model.tick = record_receive, record_tick
    started.set()
    try:
        peer.serve(duration)
    finally:
        (run_dir / 'simulator_evidence.json').write_text(json.dumps({
            'commands': list(commands), 'transitions': list(transitions),
            'final_active': peer.model.active}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--driver', required=True, type=Path,
                        help='path to the non-installed base_driver_sim_isolated binary')
    parser.add_argument('--output-root', required=True, type=Path,
                        help='task-owned directory for non-secret simulation logs')
    parser.add_argument('--duration-seconds', type=int, default=600,
                        help='maximum synthetic MCU lifetime (30 to 1800 seconds)')
    args = parser.parse_args()
    if not 30 <= args.duration_seconds <= 1800:
        parser.error('duration must be between 30 and 1800 seconds')
    driver = args.driver.resolve(strict=True)
    task_root = (ROOT / 'codex_product').resolve()
    if (driver.name != 'base_driver_sim_isolated' or not driver.is_relative_to(task_root)
            or not driver.is_file() or not os.access(driver, os.X_OK)):
        parser.error('driver must be the isolated test executable under codex_product')
    # The synthetic executable emits this marker and independently enforces its
    # DDS/namespace/UDP boundary. A production binary is never accepted here.
    if b'ISOLATED SIMULATOR: synthetic safety evidence only' not in driver.read_bytes():
        parser.error('driver is missing the isolated simulator marker')
    if not sys.stdin.isatty():
        parser.error('an interactive SSH terminal is required')

    output_root = args.output_root.resolve()
    if not output_root.is_relative_to(task_root):
        parser.error('output-root must be under this workspace codex_product')
    run_dir = output_root / ('manual_sim_' + uuid.uuid4().hex)
    run_dir.mkdir(mode=0o700, parents=True, exist_ok=False)
    domain = random.SystemRandom().randrange(160, 190)
    prefix = '/washbot_debug_test/human_' + uuid.uuid4().hex
    os.environ.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1',
        RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
        FASTRTPS_DEFAULT_PROFILES_FILE=str(ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'),
        ROS_LOG_DIR=str(run_dir / 'ros_logs'))

    # Import ROS only after the isolated domain and DDS profile are set.
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from washbot_debug_control.manual_config import ManualConfigSession
    from washbot_debug_control.manual_ros_bridge import ManualRosBridge
    from washbot_debug_control.manual_web_entry import BackgroundExecutor, ManualWebControl
    from washbot_debug_control.manual_web_server import ManualWebServer
    from washbot_debug_control.manual_web_workflow import (
        ManualWebSessionFailure, run_web_session, terminal_input)
    from washbot_debug_control.storage import atomic_json

    host_port, peer_port = _port('127.0.0.1'), _port('127.0.0.2')
    params = yaml.safe_load((ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml').read_text())[
        'base_driver_node']['ros__parameters']
    topics = {name: prefix + '/' + name for name in
              ('command', 'receipt', 'mode', 'rearm', 'link', 'base', 'system', 'imu', 'diagnostics')}
    params.update(transport='udp', local_ip='127.0.0.1', mcu_ip='127.0.0.2',
                  local_port=host_port, mcu_port=peer_port,
                  serial_port='/__washbot_isolated__/no_serial',
                  verify_mcu_ip=True, verify_mcu_port=True,
                  autonomous_mode=False, cmd_timeout_ms=250, state_timeout_ms=200)
    config_path = run_dir / 'driver.yaml'
    config_path.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    manual_path = run_dir / 'manual.yaml'
    manual_path.write_bytes((ROOT / 'src/washbot_debug_control/config/manual_heading.yaml').read_bytes())
    config = ManualConfigSession(manual_path)
    argv = [str(driver), '--ros-args', '--params-file', str(config_path), '-r', f'__ns:={prefix}',
            '-p', f'cmd_topic:={prefix}/no_twist', '-p', f'base_state_topic:={topics["base"]}',
            '-p', f'base_link_state_topic:={topics["link"]}', '-p', f'system_state_topic:={topics["system"]}',
            '-p', f'imu_topic:={topics["imu"]}', '-p', f'diagnostics_topic:={topics["diagnostics"]}',
            '-p', f'mode_command_topic:={topics["mode"]}',
            '-p', f'communication_rearm_ack_topic:={topics["rearm"]}',
            '-r', f'/base/heading_command:={topics["command"]}',
            '-r', f'/base/heading_stop_receipt:={topics["receipt"]}']
    values = {name: params[name] for name in (
        'state_timeout_ms', 'system_state_timeout_ms', 'imu_stale_threshold_ms',
        'cmd_timeout_ms', 'valid_ms', 'stopped_confirm_frames',
        'stopped_linear_threshold', 'stopped_angular_threshold')}

    diagnostics = WebLivenessDiagnostics()

    class LoopbackSimulationServer(ManualWebServer):
        def __init__(self, authority, _host, port, status_provider):
            def marked_status():
                return {**status_provider(), 'simulated': True}
            super().__init__(authority, '127.0.0.1', port, marked_status)
            self._recorded_status = False
            observe_transport_failures(authority, diagnostics)

        async def _send(self, websocket, message):
            await super()._send(websocket, message)
            if message.get('type') == 'claimed':
                diagnostics.record('claim', role=message.get('role'), result='sent')
            elif message.get('type') == 'state' and not self._recorded_status:
                self._recorded_status = True
                status = message.get('status') or {}
                diagnostics.record('state_sent', simulated=status.get('simulated') is True)

        async def _action(self, websocket, role, token, message):
            if message.get('type') == 'input':
                sources = (message.get('keyboard'), message.get('mouse'))
                count = sum(len(value) for value in sources if isinstance(value, list))
                diagnostics.record('input', role=role, input_count=min(count, 8))
            finished = await super()._action(websocket, role, token, message)
            if finished:
                state = self.authority.snapshot()
                diagnostics.record('session_end', role=role, result='action',
                                   session_status=state.status, reason=state.reason)
            return finished

        async def _pings(self, websocket, role, token):
            try:
                traced = PingTracingWebSocket(websocket, diagnostics, role)
                return await super()._pings(traced, role, token)
            finally:
                state = self.authority.snapshot()
                if state.status != 'open':
                    diagnostics.record('session_end', role=role, result='ping_loop',
                                       session_status=state.status, reason=state.reason)

    def access(port, token):
        return {'urls': [],
                'ssh_tunnels': [f'ssh -N -L 127.0.0.1:{port}:127.0.0.1:{port} SUNRISE_SSH_HOST'],
                'forwarded_url': f'SIM_URL=http://127.0.0.1:{port}/#{token}'}

    process_context = multiprocessing.get_context('spawn')
    peer_started, peer_stop = process_context.Event(), process_context.Event()
    worker = process_context.Process(target=_synthetic_peer, args=(
        peer_port, host_port, float(args.duration_seconds), peer_started, peer_stop, run_dir))
    context = Context()
    node = pump = bridge = child = None
    result = {'outcome': 'not_started', 'reason': 'initializing'}
    cleanup_errors = []
    failed = False
    print('模拟环境：仅本机回环，不能连接或控制真实底盘。', flush=True)
    print(f'本次模拟最长 {args.duration_seconds} 秒；终端按 Q 或网页停止可退出。', flush=True)
    try:
        worker.start()
        if not peer_started.wait(5.) or not worker.is_alive():
            raise RuntimeError('isolated simulator did not start')
        with (run_dir / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(argv, env=os.environ.copy(), stdout=log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = Node('washbot_manual_sim', context=context, namespace=prefix,
                        start_parameter_services=False)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            bridge = ManualRosBridge(node, values, stop_timeout_s=config.applied.stop_timeout_s,
                                     topics=topics)
            pump = BackgroundExecutor(executor)
            pump.start()
            with terminal_input() as terminal:
                control = ManualWebControl(bridge, pump, terminal, config,
                                           driver_alive=lambda: child.poll() is None and worker.is_alive())
                control.initialize()
                result = run_web_session(bridge, pump, config, terminal,
                    feedback_timeout_s=min(values['state_timeout_ms'], values['imu_stale_threshold_ms']) / 1000.,
                    server_factory=LoopbackSimulationServer, access_factory=access)
    except ManualWebSessionFailure as error:
        failed = True
        result = error.result
    except KeyboardInterrupt:
        failed = True
        result = {'outcome': 'interrupted', 'reason': 'terminal_interrupt'}
    except Exception as error:
        failed = True
        result = {'outcome': 'failed', 'reason': type(error).__name__}
    finally:
        if bridge is not None and result.get('outcome') != 'stopped':
            try:
                bridge.attempt_emergency_stop()
            except Exception as error:
                cleanup_errors.append('emergency_stop:' + type(error).__name__)
        if pump is not None:
            try:
                pump.shutdown()
            except Exception as error:
                cleanup_errors.append('executor:' + type(error).__name__)
        if node is not None and (pump is None or not pump.is_alive()):
            try:
                node.destroy_node()
            except Exception as error:
                cleanup_errors.append('node:' + type(error).__name__)
        if context.ok():
            try:
                context.shutdown()
            except Exception as error:
                cleanup_errors.append('context:' + type(error).__name__)
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=4)
        peer_stop.set()
        if worker.pid is not None:
            worker.join(timeout=3)
            if worker.is_alive():
                worker.terminate()
                worker.join(timeout=3)
                cleanup_errors.append('simulator:forced_termination')
            elif worker.exitcode != 0:
                cleanup_errors.append('simulator:exit_' + str(worker.exitcode))
        result['cleanup_errors'] = cleanup_errors
        try:
            atomic_json(run_dir / 'web_liveness_diagnostics.json', diagnostics.snapshot())
        except Exception as error:
            result['diagnostics_error'] = type(error).__name__
            print('模拟诊断写入失败：' + type(error).__name__, file=sys.stderr, flush=True)
        atomic_json(run_dir / 'result.json', result)
        print('模拟会话结束：' + str(result.get('outcome')) + '，原因：'
              + str(result.get('reason')) + '；记录：' + str(run_dir), flush=True)
    normal = result.get('reason') in ('operator_requested_exit', 'terminal_requested_exit')
    return 0 if result.get('outcome') == 'stopped' and normal and not failed and not cleanup_errors else 1


if __name__ == '__main__':
    raise SystemExit(main())
