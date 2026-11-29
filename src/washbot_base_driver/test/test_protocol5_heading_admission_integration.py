"""P5 typed STOP initialization with a synthetic loopback-only MCU."""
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

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import UInt8
from diagnostic_msgs.msg import DiagnosticArray
from washbot_msgs.msg import AbsoluteHeadingCommand, AbsoluteHeadingStopReceipt, BaseLinkState, SystemState

sys.path.insert(0, str(Path(__file__).resolve().parent))
from protocol5_heading_loopback import FaultSchedule, HeadingUdpPeer  # noqa: E402
from protocol5_heading_model import decode_command  # noqa: E402


def _port(ip):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


@pytest.mark.parametrize('initial_mode', ['manual', 'idle', 'trace_only'])
def test_current_identity_typed_stop_satisfies_fresh_input_without_twist(tmp_path, monkeypatch, initial_mode):
    root = Path(__file__).resolve().parents[3]
    driver = Path(os.environ['WASHBOT_TEST_ISOLATED_DRIVER']).resolve(strict=True)
    source_config = root / 'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    parameters = yaml.safe_load(source_config.read_text())['base_driver_node']['ros__parameters']
    config = tmp_path / 'isolated_driver.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    dds = root / 'src/washbot_debug_control/config/isolated_udp.xml'
    domain = random.SystemRandom().randrange(160, 190)
    name = '/washbot_debug_test/heading_admission_' + uuid.uuid4().hex
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds)}.items():
        monkeypatch.setenv(key, value)
    args = [str(driver), '--ros-args', '--params-file', str(config), '-r', f'__ns:={name}',
            '-p', 'transport:=udp', '-p', 'serial_port:=/__washbot_isolated__/no_serial',
            '-p', 'local_ip:=127.0.0.1', '-p', 'mcu_ip:=127.0.0.2',
            '-p', f'local_port:={host_port}', '-p', f'mcu_port:={mcu_port}',
            '-p', 'autonomous_mode:=false',
            '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true',
            '-p', 'state_timeout_ms:=200', '-p', 'session_id:=4660',
            '-p', f'cmd_topic:={name}/no_twist', '-p', f'base_link_state_topic:={name}/link',
            '-p', f'system_state_topic:={name}/system', '-p', f'mode_command_topic:={name}/mode',
            '-p', f'diagnostics_topic:={name}/diagnostics',
            '-p', f'communication_rearm_ack_topic:={name}/no_rearm',
            '-r', f'/base/heading_command:={name}/command',
            '-r', f'/base/heading_stop_receipt:={name}/receipt']
    faults = FaultSchedule(trace_only_at=0.) if initial_mode == 'trace_only' else None
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port),
                          'synthetic', faults=faults)
    if initial_mode == 'manual':
        peer.model.robot_mode = 1
        peer.model.task_state = 2
    trace = []
    receive = peer.model.receive
    def record_command(packet, now):
        command = decode_command(packet)
        accepted = receive(packet, now)
        trace.append((round(now, 3), command.session, command.sequence, command.mode, accepted))
        return accepted
    peer.model.receive = record_command
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 15.0})
    context = Context()
    child = node = executor = None
    state = {'link': None, 'system': None, 'receipts': 0, 'diag': {}}
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(args, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node('heading_admission_probe', context=context)
            executor = SingleThreadedExecutor(context=context); executor.add_node(node)
            command_pub = node.create_publisher(AbsoluteHeadingCommand, name + '/command', 20)
            mode_pub = node.create_publisher(UInt8, name + '/mode', 10)
            node.create_subscription(BaseLinkState, name + '/link', lambda msg: state.update(link=msg), 20)
            node.create_subscription(SystemState, name + '/system', lambda msg: state.update(system=msg), 20)
            node.create_subscription(DiagnosticArray, name + '/diagnostics', lambda msg: state.update(diag={row.name: {v.key: v.value for v in row.values} for row in msg.status}), 20)
            node.create_subscription(AbsoluteHeadingStopReceipt, name + '/receipt', lambda msg: state.update(receipts=state['receipts'] + 1), 20)
            if initial_mode == 'trace_only':
                # A stream of private diagnostics cannot create identity,
                # acknowledge mode, or substitute for normal safety feedback.
                mode = UInt8(); mode.data = 1
                deadline, next_send = time.monotonic() + 3., 0.
                while time.monotonic() < deadline and child.poll() is None:
                    now = time.monotonic()
                    if now >= next_send:
                        mode_pub.publish(mode); next_send = now + .1
                    executor.spin_once(timeout_sec=.03)
                    diag = state['diag'].get('washbot_base_driver/protocol5/communication', {})
                    if state['link'] and int(diag.get('bench_trace_frames', '0')) >= 1:
                        break
                assert child.poll() is None
                assert peer.fault_counts['trace'] >= 1
                assert int(state['diag']['washbot_base_driver/protocol5/communication']['bench_trace_frames']) >= 1
                assert state['link'] and not state['link'].communication_ready
                assert not state['link'].motion_allowed and state['system'] is None
                assert state['receipts'] == 0 and not peer.model.active
                return
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and child.poll() is None:
                executor.spin_once(timeout_sec=.05)
                link = state['link']
                if (link and state['system'] and link.communication_ready
                        and link.odom_availability == link.ultrasonic_availability == link.imu_availability == 1
                        and mode_pub.get_subscription_count() and command_pub.get_subscription_count()):
                    break
            assert child.poll() is None, 'driver exited; inspect driver.log'
            assert link and link.communication_ready and link.odom_availability == 1
            mode = UInt8(); mode.data = 1; mode_pub.publish(mode)
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.05)
                link, system = state['link'], state['system']
                if (link and system and system.mode == 1 and system.state == 2
                        and link.communication_ready and not link.motion_inhibited
                        and not link.communication_rearm_required):
                    break
            assert system and system.mode == 1 and system.state == 2, f'last simulated command frames: {trace[-30:]}'
            assert link and not link.motion_inhibited and link.fresh_twist_required
            identity = (link.boot_id, link.session_id, link.command_generation)
            sequence = 0
            next_send = time.monotonic()
            deadline = next_send + 2
            while time.monotonic() < deadline and not state['link'].motion_allowed:
                now = time.monotonic()
                if now >= next_send:
                    sequence += 1
                    command = AbsoluteHeadingCommand()
                    command.header.stamp = node.get_clock().now().to_msg()
                    command.mode = command.MODE_STOP
                    command.reference = command.REFERENCE_IMU_POWER_ON
                    command.boot_id, command.session_id, command.command_generation = identity
                    command.sequence, command.valid_ms = sequence, 200
                    command_pub.publish(command)
                    next_send = now + .05
                executor.spin_once(timeout_sec=.01)
            assert state['link'].motion_allowed, (
                'typed STOP did not satisfy fresh input: ' + state['link'].reason + f'; receipts={state["receipts"]} mode_request={peer._mode_request} bound={peer.model._bound_session} task={peer.model.task_state} session={peer.model.session_id} diag={state["diag"].get("washbot_base_driver/protocol5/mode_camera_echo")} trace={trace[-5:]}')
    finally:
        if executor is not None: executor.shutdown()
        if node is not None: node.destroy_node()
        if context.ok(): rclpy.shutdown(context=context)
        if child is not None and child.poll() is None:
            child.terminate()
            try: child.wait(timeout=4)
            except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=4)
        peer.stop()
        if worker.is_alive(): worker.join(timeout=2)
        assert not worker.is_alive()
