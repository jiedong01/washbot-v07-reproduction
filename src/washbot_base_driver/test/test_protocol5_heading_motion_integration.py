"""Isolated real-driver heading command test with a synthetic MCU.

The test-only driver is restricted to loopback transport, a reserved ROS domain
and namespace, and synthetic safety evidence. It is never installed.
"""
import os
import json
from collections import deque
from pathlib import Path
import random
import socket
import subprocess
import sys
import threading
import time
import uuid
import yaml
import pytest

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import UInt8
from diagnostic_msgs.msg import DiagnosticArray
from washbot_msgs.msg import AbsoluteHeadingCommand, AbsoluteHeadingStopReceipt, BaseLinkState, SystemState

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from protocol5_heading_loopback import FaultSchedule, HeadingUdpPeer  # noqa: E402
from protocol5_heading_model import decode_command  # noqa: E402


def _port(ip):
    # Keep the test transport away from Fast DDS ports in domains 160..189
    # and from the host's usual ephemeral-port range. A released UDP port
    # can still be claimed by another process; a bind failure remains a failure.
    rng = random.SystemRandom()
    for _ in range(100):
        port = rng.randrange(20000, 30000)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            try:
                sock.bind((ip, port))
            except OSError:
                continue
            return port
    raise RuntimeError('no free isolated UDP test port')


@pytest.mark.parametrize('driver_kind, expire_input, system_delay, fault', [
    ('isolated', False, 0., 'none'), ('isolated', True, 0., 'none'),
    ('isolated', False, .12, 'none'), ('isolated', False, 0., 'bad_frames'),
    ('isolated', False, 0., 'imu_loss'), ('isolated', False, 0., 'ultrasonic_loss'),
    ('isolated', False, 0., 'odom_loss'), ('isolated', False, 0., 'feedback_freeze'),
    ('isolated', False, 0., 'trace_only'), ('isolated', False, 0., 'transport_loss'),
    ('isolated', False, 0., 'imu_delay'), ('isolated', False, 0., 'ultrasonic_delay'),
    ('isolated', False, 0., 'reboot'), ('isolated', False, 0., 'restart_owner'),
    ('production', False, 0., 'none'),
])
def test_synthetic_heading_reaches_real_wire_and_stop_cancels(
        tmp_path, monkeypatch, driver_kind, expire_input, system_delay, fault):
    variable = 'WASHBOT_TEST_ISOLATED_DRIVER' if driver_kind == 'isolated' else 'WASHBOT_TEST_BASE_DRIVER'
    driver = Path(os.environ[variable]).resolve(strict=True)
    source_config = ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    dds = ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'
    domain = random.SystemRandom().randrange(160, 190)
    prefix = '/washbot_debug_test/heading_' + uuid.uuid4().hex
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    (tmp_path / 'isolated_endpoints.json').write_text(json.dumps({
        'domain': domain, 'host_port': host_port, 'mcu_port': mcu_port}))
    parameters = yaml.safe_load(source_config.read_text())['base_driver_node']['ros__parameters']
    parameters.update(transport='udp', local_ip='127.0.0.1', mcu_ip='127.0.0.2',
                      local_port=host_port, mcu_port=mcu_port, serial_port='/__washbot_isolated__/no_serial',
                      verify_mcu_ip=True, verify_mcu_port=True, autonomous_mode=False)
    config = tmp_path / 'isolated_driver.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds)}.items():
        monkeypatch.setenv(key, value)
    args = [str(driver), '--ros-args', '--params-file', str(config),
            '-r', f'__ns:={prefix}', '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1',
            '-p', 'mcu_ip:=127.0.0.2', '-p', f'local_port:={host_port}', '-p', f'mcu_port:={mcu_port}',
            '-p', 'autonomous_mode:=false', '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true',
            '-p', f'diagnostics_topic:={prefix}/diagnostics',
            '-p', 'debug_raw_frames:=true',
            '-p', 'state_timeout_ms:=200', '-p', 'cmd_timeout_ms:=250', '-p', 'session_id:=4660',
            '-p', f'cmd_topic:={prefix}/no_twist', '-p', f'base_link_state_topic:={prefix}/link',
            '-p', f'system_state_topic:={prefix}/system', '-p', f'mode_command_topic:={prefix}/mode',
            '-p', f'communication_rearm_ack_topic:={prefix}/no_rearm',
            '-r', f'/base/heading_command:={prefix}/command',
            '-r', f'/base/heading_stop_receipt:={prefix}/receipt']
    faults = FaultSchedule(
        bad_frames_at=.5 if fault == 'bad_frames' else None,
        system_delay_at=.5 if system_delay else None, system_delay_s=system_delay)
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port),
                          'synthetic', faults=faults)
    peer.model.robot_mode = 1; peer.model.task_state = 2
    received = deque(maxlen=1024)
    original_receive = peer.model.receive
    def observe_receive(packet, now):
        command = decode_command(packet)
        before = {'session': peer.model.session_id, 'last_seq': peer.model._last_seq,
                  'robot_mode': peer.model.robot_mode, 'task_state': peer.model.task_state,
                  'fault': peer.model.fault_code}
        accepted = original_receive(packet, now)
        received.append({'t': now, 'seq': command.sequence, 'session': command.session,
                         'flags': command.flags, 'mode': command.mode, 'vx': command.vx_mm_s,
                         'heading': command.heading_mrad, 'accepted': accepted,
                         'active': peer.model.active, 'before': before})
        return accepted
    peer.model.receive = observe_receive
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 16.})
    context = Context(); child = node = executor = None
    state = {'link': None, 'system': None, 'receipt': None, 'diagnostics': {}}
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(args, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node('heading_motion_probe', context=context, namespace=prefix)
            executor = SingleThreadedExecutor(context=context); executor.add_node(node)
            commands = node.create_publisher(AbsoluteHeadingCommand, prefix + '/command', 20)
            modes = node.create_publisher(UInt8, prefix + '/mode', 10)
            node.create_subscription(BaseLinkState, prefix + '/link', lambda m: state.update(link=m), 20)
            node.create_subscription(SystemState, prefix + '/system', lambda m: state.update(system=m), 20)
            def on_diagnostics(message):
                for status in message.status:
                    state['diagnostics'].update({v.key: v.value for v in status.values})
            node.create_subscription(DiagnosticArray, prefix + '/diagnostics', on_diagnostics, 20)
            node.create_subscription(AbsoluteHeadingStopReceipt, prefix + '/receipt',
                                     lambda m: state.update(receipt=m), 20)
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and child.poll() is None:
                executor.spin_once(timeout_sec=.03)
                link = state['link']
                if (link and state['system'] and link.communication_ready
                        and link.odom_availability == link.ultrasonic_availability == link.imu_availability == 1
                        and modes.get_subscription_count() and commands.get_subscription_count()):
                    break
            assert child.poll() is None, 'isolated driver exited; inspect driver.log'
            assert link and link.communication_ready
            mode = UInt8(); mode.data = 1; modes.publish(mode)
            identity = (link.boot_id, link.session_id, link.command_generation)
            sequence = 0
            def publish(kind, vx, heading):
                nonlocal sequence
                sequence += 1
                message = AbsoluteHeadingCommand()
                message.header.stamp = node.get_clock().now().to_msg()
                message.mode = kind; message.reference = message.REFERENCE_IMU_POWER_ON
                message.boot_id, message.session_id, message.command_generation = identity
                message.sequence, message.valid_ms = sequence, 200
                message.linear_velocity_mps, message.target_heading_rad = vx, heading
                commands.publish(message)
                return sequence
            deadline, next_send = time.monotonic() + 4, 0.
            while time.monotonic() < deadline and state['link'].fresh_twist_required:
                now = time.monotonic()
                if now >= next_send:
                    publish(AbsoluteHeadingCommand.MODE_STOP, 0., 0.); next_send = now + .05
                executor.spin_once(timeout_sec=.01)
            assert not state['link'].fresh_twist_required, state['link'].reason
            if driver_kind == 'isolated':
                assert state['link'].motion_allowed, state['link'].reason
            else:
                assert not state['link'].motion_allowed
                assert state['link'].reason == 'heading_physical_safety_evidence_unavailable'
            deadline, next_send = time.monotonic() + (3 if driver_kind == 'isolated' else 1), 0.
            saw_active = False
            host_inhibited_at = None
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_send:
                    publish(AbsoluteHeadingCommand.MODE_HEADING, 0., .2); next_send = now + .05
                executor.spin_once(timeout_sec=.01)
                saw_active |= peer.model.active
                if driver_kind == 'isolated' and saw_active and peer.model.yaw_rad > .01:
                    break
            if driver_kind == 'isolated':
                assert saw_active and peer.model.yaw_rad > .01, 'synthetic heading never reached the MCU model'
            else:
                assert not saw_active and abs(peer.model.yaw_rad) < .001, 'production accepted unverified evidence'
            if fault == 'bad_frames':
                # One bad CRC, one invalid length, and a bounded 162-byte trace
                # are injected before motion. Production driver counters must
                # prove that each frame actually reached the parser.
                deadline = time.monotonic() + 2.
                keys = ('parser_crc_errors', 'parser_length_errors', 'bench_trace_frames')
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.01)
                    if all(int(state['diagnostics'].get(key, '0')) >= 1 for key in keys):
                        break
                assert all(peer.fault_counts[k] == 1 for k in ('bad_crc', 'bad_length', 'trace'))
                assert all(int(state['diagnostics'].get(key, '0')) >= 1 for key in keys), state['diagnostics']
            if fault in ('imu_loss', 'ultrasonic_loss', 'odom_loss', 'feedback_freeze',
                         'trace_only', 'transport_loss', 'imu_delay', 'ultrasonic_delay', 'reboot'):
                # Keep sending the old input during and after fault recovery.
                # Receiving a new valid sample must not silently revive it.
                if fault == 'imu_loss':
                    peer.model.imu_valid = False
                elif fault == 'ultrasonic_loss':
                    peer.model.ultrasonic_valid_mask = 0
                elif fault == 'odom_loss':
                    peer.model.odom_valid = False
                elif fault == 'feedback_freeze':
                    peer.faults = FaultSchedule(feedback_freeze_at=time.monotonic() - peer._origin)
                elif fault == 'trace_only':
                    peer.faults = FaultSchedule(trace_only_at=time.monotonic() - peer._origin)
                elif fault == 'transport_loss':
                    peer.faults = FaultSchedule(disconnect_at=time.monotonic() - peer._origin,
                                                disconnect_duration=1.)
                elif fault == 'imu_delay':
                    peer.faults = FaultSchedule(imu_delay_at=time.monotonic() - peer._origin,
                                                imu_delay_s=.5)
                elif fault == 'ultrasonic_delay':
                    peer.faults = FaultSchedule(ultrasonic_delay_at=time.monotonic() - peer._origin,
                                                ultrasonic_delay_s=.5)
                else:
                    peer.faults = FaultSchedule(reboot_at=time.monotonic() - peer._origin + .02)
                deadline, next_send = time.monotonic() + 3., 0.
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        publish(AbsoluteHeadingCommand.MODE_HEADING, 0., .2); next_send = now + .05
                    executor.spin_once(timeout_sec=.01)
                    if (not peer.model.active and state['link'] and
                            (not state['link'].motion_allowed or state['link'].boot_id != identity[0])):
                        break
                assert not peer.model.active and state['link']
                assert not state['link'].motion_allowed or state['link'].boot_id != identity[0]
                host_inhibited_at = time.monotonic() - peer._origin
                if fault == 'trace_only':
                    assert peer.fault_counts['trace'] >= 1, 'long diagnostic trace was not injected'
                if fault == 'imu_loss':
                    peer.model.imu_valid = True
                elif fault == 'ultrasonic_loss':
                    peer.model.ultrasonic_valid_mask = 0x0F
                elif fault == 'odom_loss':
                    peer.model.odom_valid = True
                else:
                    peer.faults = FaultSchedule()
                deadline, next_send = time.monotonic() + .8, 0.
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        publish(AbsoluteHeadingCommand.MODE_HEADING, 0., .2); next_send = now + .05
                    executor.spin_once(timeout_sec=.01)
                    assert not peer.model.active, 'motion resumed after fault recovery with old input'
                if fault == 'reboot':
                    assert peer.boot_id != identity[0], 'synthetic reboot was not observed'
            if fault == 'restart_owner':
                # Let the first publisher expire, then remove it before starting
                # a distinct publisher. Only a fresh STOP may claim ownership;
                # previously published motion must not revive.
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.01)
                    if (not peer.model.active and state['link'] and
                            state['link'].reason == 'heading_input_latched_stop'):
                        break
                assert not peer.model.active and state['link'].reason == 'heading_input_latched_stop'
                node.destroy_publisher(commands)
                deadline = time.monotonic() + 2.
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.02)
                    if not node.get_publishers_info_by_topic(prefix + '/command'):
                        break
                assert not node.get_publishers_info_by_topic(prefix + '/command')
                deadline = time.monotonic() + .4
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.02)
                commands = node.create_publisher(AbsoluteHeadingCommand, prefix + '/command', 20)
                sequence, state['receipt'] = 0, None
                deadline = time.monotonic() + 2.
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.02)
                    infos = node.get_publishers_info_by_topic(prefix + '/command')
                    if len(infos) == 1 and commands.get_subscription_count():
                        break
                assert len(infos) == 1 and commands.get_subscription_count()
                new_gid = bytes(infos[0].endpoint_gid)
                deadline, next_send, accepted = time.monotonic() + 3., 0., False
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        publish(AbsoluteHeadingCommand.MODE_STOP, 0., 0.); next_send = now + .05
                    executor.spin_once(timeout_sec=.01)
                    receipt = state['receipt']
                    if receipt and bytes(receipt.publisher_gid) == new_gid:
                        accepted = True
                    if accepted and state['link'] and state['link'].motion_allowed:
                        break
                assert accepted, 'new publisher did not obtain its own STOP receipt'
                assert state['link'].motion_allowed, state['link'].reason
                assert not peer.model.active, 'old motion revived during ownership claim'
                deadline, next_send, moved = time.monotonic() + 2., 0., False
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if now >= next_send:
                        publish(AbsoluteHeadingCommand.MODE_HEADING, 0., .2); next_send = now + .05
                    executor.spin_once(timeout_sec=.01)
                    if peer.model.active:
                        moved = True
                        break
                assert moved, 'fresh heading from the new owner was not accepted'
            if expire_input:
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.01)
                    if (not peer.model.active and state['link'] and
                            state['link'].reason == 'heading_input_latched_stop'):
                        break
                assert not peer.model.active and state['link'].reason == 'heading_input_latched_stop'
                deadline, next_send = time.monotonic() + .5, 0.
                while time.monotonic() < deadline:
                    if time.monotonic() >= next_send:
                        publish(AbsoluteHeadingCommand.MODE_HEADING, 0., .2)
                        next_send = time.monotonic() + .05
                    executor.spin_once(timeout_sec=.01)
                    assert not peer.model.active, 'expired input resumed without a new session'
                stop_sequence = publish(AbsoluteHeadingCommand.MODE_STOP, 0., 0.)
                deadline = time.monotonic() + 1.
                while time.monotonic() < deadline:
                    executor.spin_once(timeout_sec=.01)
                    if state['receipt'] and state['receipt'].command_sequence == stop_sequence:
                        break
                assert state['receipt'] and state['receipt'].command_sequence == stop_sequence
                assert state['link'].reason == 'heading_input_latched_stop'
            deadline, next_send = time.monotonic() + 2, 0.
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_send:
                    publish(AbsoluteHeadingCommand.MODE_STOP, 0., 0.); next_send = now + .05
                executor.spin_once(timeout_sec=.01)
                if not peer.model.active:
                    break
            assert not peer.model.active, 'explicit STOP did not cancel heading control'
            if driver_kind == 'isolated':
                running = [row['t'] for row in received if row['mode'] == 1
                           and row['accepted'] and row['before']['task_state'] == 2]
                assert running, 'no accepted running motion recorded'
                first_running = min(running)
                premature = [row for row in received if row['mode'] == 1
                             and row['before']['task_state'] != 2 and row['t'] < first_running]
                assert not premature, f'heading sent before initial RUNNING: {premature[:3]}'
                fault_accepted = [row for row in received if row['mode'] == 1
                                  and row['before']['task_state'] != 2 and row['accepted']]
                assert not fault_accepted, f'MCU model accepted motion while not RUNNING: {fault_accepted[:3]}'
                if host_inhibited_at is not None:
                    # A command may already be in flight before the host learns
                    # of a fault. Once inhibited, allow one 100 ms reporting /
                    # scheduling window, then require no additional heading.
                    late = [row for row in received if row['mode'] == 1
                            and row['t'] > host_inhibited_at + .1]
                    assert not late, f'heading sent after host inhibited: {late[:3]}'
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
        (tmp_path / 'simulated_command_trace.json').write_text(json.dumps(list(received), indent=2))
        assert not worker.is_alive()
