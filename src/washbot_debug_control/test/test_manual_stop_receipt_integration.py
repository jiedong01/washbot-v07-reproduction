"""Real P5 STOP receipt and feedback over a loopback-only synthetic MCU.

No live firmware, robot movement, or hardware braking is tested here.
"""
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
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from washbot_msgs.msg import AbsoluteHeadingCommand, AbsoluteHeadingStopReceipt, BaseLinkState, BaseState

from washbot_debug_control.manual_stop_confirmation import BaseStopSample
from washbot_debug_control.manual_stop_receipt import StopReceipt, StopReceiptGuard

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_base_driver/test'))
from protocol5_heading_loopback import HeadingUdpPeer  # noqa: E402
from protocol5_heading_model import decode_command  # noqa: E402


def _port(ip):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


@pytest.mark.parametrize('fault', ['none', 'mcu_drops_stop', 'receipt_dropped'])
def test_request_receipt_and_fresh_mcu_feedback_are_required(tmp_path, monkeypatch, fault):
    driver = Path(os.environ['WASHBOT_TEST_BASE_DRIVER']).resolve(strict=True)
    config = ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    dds = ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'
    domain = random.SystemRandom().randrange(160, 190)
    name = '/stop_receipt_' + uuid.uuid4().hex
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds)}.items():
        monkeypatch.setenv(key, value)
    env = os.environ.copy()
    args = [str(driver), '--ros-args', '--params-file', str(config),
            '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1', '-p', 'mcu_ip:=127.0.0.2',
            '-p', f'local_port:={host_port}', '-p', f'mcu_port:={mcu_port}',
            '-p', 'autonomous_mode:=false',
            '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true',
            '-p', 'state_timeout_ms:=200', '-p', 'session_id:=4660',
            '-p', f'cmd_topic:={name}/no_twist', '-p', f'base_state_topic:={name}/state',
            '-p', f'base_link_state_topic:={name}/link',
            '-p', f'mode_command_topic:={name}/no_mode',
            '-p', f'camera_command_topic:={name}/no_camera',
            '-p', f'communication_rearm_ack_topic:={name}/no_rearm',
            '-r', f'/base/heading_command:={name}/command',
            '-r', f'/base/heading_stop_receipt:={name}/receipt']
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port), 'bench')
    drop_stop = threading.Event()
    receive = peer.model.receive
    def receive_or_drop(packet, now):
        if drop_stop.is_set() and decode_command(packet).mode != 1:
            return False
        return receive(packet, now)
    peer.model.receive = receive_or_drop
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 15.0})
    context = Context()
    child = node = executor = None
    state = {'link': None, 'base': None, 'guard': None, 'result': 'waiting',
             'receipts': 0, 'moving': False, 'identity': None}
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(args, env=env, stdout=log, stderr=subprocess.STDOUT)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node('stop_receipt_probe', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            pub = node.create_publisher(AbsoluteHeadingCommand, name + '/command', 20)

            def on_link(message):
                state['link'] = message

            def on_base(message):
                state['base'] = message
                if state['guard'] is None:
                    return
                now = time.monotonic()
                sample = BaseStopSample(
                    (message.boot_id, message.session_id_echo, state['identity'][2]),
                    message.frame_seq, message.cmd_seq_echo, message.control_mode,
                    message.vx_actual_mm_s, message.wz_actual_mrad_s, now)
                state['moving'] |= abs(message.vx_actual_mm_s) > 20
                result = state['guard'].observe(now, sample)
                if abs(message.vx_actual_mm_s) > 20:
                    assert result != 'confirmed'
                state['result'] = result

            def on_receipt(message):
                if fault == 'receipt_dropped':
                    return
                if state['guard'] is None:
                    return
                row = StopReceipt((message.boot_id, message.session_id,
                                   message.command_generation),
                                  message.command_sequence, message.wire_sequence,
                                  bytes(message.publisher_gid))
                if state['guard'].accept(row, time.monotonic()):
                    state['receipts'] += 1

            node.create_subscription(BaseState, name + '/state', on_base, 20)
            node.create_subscription(BaseLinkState, name + '/link', on_link, 20)
            node.create_subscription(AbsoluteHeadingStopReceipt, name + '/receipt', on_receipt, 20)
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline and child.poll() is None:
                executor.spin_once(timeout_sec=.05)
                link = state['link']
                infos = node.get_publishers_info_by_topic(name + '/command')
                if (link and link.communication_ready and state['base'] and pub.get_subscription_count()
                        and len(infos) == 1):
                    break
            assert child.poll() is None, 'driver exited; inspect driver.log'
            assert link and link.communication_ready and state['base'] and len(infos) == 1
            assert state['base'].status_flags & BaseState.STATUS_ODOM_INVALID
            assert not link.motion_allowed  # negative bench gate remains active
            gid = bytes(infos[0].endpoint_gid)
            identity = (link.boot_id, link.session_id, link.command_generation)
            start = time.monotonic()
            guard = StopReceiptGuard(identity=identity, publisher_gid=gid,
                baseline_command_sequence=link.last_tx_seq, started_at=start,
                timeout_s=2.0, feedback_timeout_s=.2, required_frames=3,
                linear_threshold_mm_s=20, angular_threshold_mrad_s=30)
            state['guard'], state['identity'] = guard, identity
            if fault == 'mcu_drops_stop':
                drop_stop.set()
            peer.model.actual_vx_m_s = .20  # simulated feedback, not a motor command
            sequence, next_send = 0, start
            while time.monotonic() < start + 2.4 and state['result'] == 'waiting':
                now = time.monotonic()
                if now >= next_send and now < start + 1.9:
                    sequence += 1
                    assert guard.register(sequence, now)
                    message = AbsoluteHeadingCommand()
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.mode = message.MODE_STOP
                    message.reference = message.REFERENCE_IMU_POWER_ON
                    message.boot_id, message.session_id, message.command_generation = identity
                    message.sequence, message.valid_ms = sequence, 200
                    pub.publish(message)
                    next_send = now + .06
                executor.spin_once(timeout_sec=.01)
            if state['result'] == 'waiting':
                # The bridge/workflow also checks a deadline when BASE_STATE
                # goes silent; exercise that path even without another callback.
                state['result'] = guard.observe(time.monotonic(), None)
            assert state['moving'], 'simulated initial velocity was not observed'
            if fault == 'none':
                assert state['receipts'] > 0, 'no matching driver STOP receipt'
                assert state['result'] == 'confirmed', state['result']
            else:
                if fault == 'mcu_drops_stop':
                    assert state['receipts'] > 0, 'wire-send evidence was not observed'
                else:
                    assert state['receipts'] == 0, 'receipt injection did not suppress receipts'
                assert state['result'] == 'timeout', state['result']
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            rclpy.shutdown(context=context)
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait(timeout=4)
        peer.stop()
        if worker.is_alive():
            worker.join(timeout=2)
        assert not worker.is_alive(), 'loopback simulator did not stop'


def test_new_manual_process_can_claim_after_old_publisher_disappears(tmp_path, monkeypatch):
    driver = Path(os.environ['WASHBOT_TEST_BASE_DRIVER']).resolve(strict=True)
    config = ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    dds = ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'
    domain = random.SystemRandom().randrange(160, 190)
    name = '/stop_owner_' + uuid.uuid4().hex
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds)}.items():
        monkeypatch.setenv(key, value)
    args = [str(driver), '--ros-args', '--params-file', str(config),
            '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1', '-p', 'mcu_ip:=127.0.0.2',
            '-p', f'local_port:={host_port}', '-p', f'mcu_port:={mcu_port}',
            '-p', 'autonomous_mode:=false', '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true',
            '-p', 'state_timeout_ms:=200', '-p', 'session_id:=4660',
            '-p', f'cmd_topic:={name}/no_twist', '-p', f'base_state_topic:={name}/state',
            '-p', f'base_link_state_topic:={name}/link', '-p', f'mode_command_topic:={name}/no_mode',
            '-p', f'camera_command_topic:={name}/no_camera',
            '-p', f'communication_rearm_ack_topic:={name}/no_rearm',
            '-r', f'/base/heading_command:={name}/command',
            '-r', f'/base/heading_stop_receipt:={name}/receipt']
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port), 'bench')
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 15.})
    context = Context()
    child = node = executor = None
    state = {'link': None, 'receipts': []}
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(args, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node('owner_restart_probe', context=context)
            executor = SingleThreadedExecutor(context=context); executor.add_node(node)
            node.create_subscription(BaseLinkState, name + '/link', lambda m: state.update(link=m), 20)
            node.create_subscription(AbsoluteHeadingStopReceipt, name + '/receipt',
                                     lambda m: state['receipts'].append(bytes(m.publisher_gid)), 20)
            first = node.create_publisher(AbsoluteHeadingCommand, name + '/command', 20)
            deadline = time.monotonic() + 7
            while time.monotonic() < deadline and child.poll() is None:
                executor.spin_once(timeout_sec=.03)
                infos = node.get_publishers_info_by_topic(name + '/command')
                if state['link'] and state['link'].communication_ready and first.get_subscription_count() and len(infos) == 1:
                    break
            assert state['link'] and state['link'].communication_ready and len(infos) == 1
            identity = (state['link'].boot_id, state['link'].session_id, state['link'].command_generation)
            first_gid = bytes(infos[0].endpoint_gid)
            def send(pub, sequence):
                message = AbsoluteHeadingCommand()
                message.header.stamp = node.get_clock().now().to_msg()
                message.mode = message.MODE_STOP; message.reference = message.REFERENCE_IMU_POWER_ON
                message.boot_id, message.session_id, message.command_generation = identity
                message.sequence, message.valid_ms = sequence, 200
                pub.publish(message)
            sequence, deadline, next_send = 0, time.monotonic() + 2, 0.
            while time.monotonic() < deadline and first_gid not in state['receipts']:
                now = time.monotonic()
                if now >= next_send:
                    sequence += 1; send(first, sequence); next_send = now + .05
                executor.spin_once(timeout_sec=.01)
            assert first_gid in state['receipts'], 'first owner did not receive STOP receipt'
            competing = node.create_publisher(AbsoluteHeadingCommand, name + '/command', 20)
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                infos = node.get_publishers_info_by_topic(name + '/command')
                if len(infos) == 2 and competing.get_subscription_count():
                    break
            other_gids = {bytes(info.endpoint_gid) for info in infos} - {first_gid}
            assert len(other_gids) == 1
            competing_gid = next(iter(other_gids))
            deadline, next_send, other_sequence = time.monotonic() + .6, 0., 0
            while time.monotonic() < deadline:
                now = time.monotonic()
                if now >= next_send:
                    other_sequence += 1
                    send(competing, other_sequence)
                    next_send = now + .05
                executor.spin_once(timeout_sec=.01)
            assert competing_gid not in state['receipts'], 'live owner was displaced'
            node.destroy_publisher(competing)
            node.destroy_publisher(first)
            deadline = time.monotonic() + 1
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                if not node.get_publishers_info_by_topic(name + '/command'):
                    break
            assert not node.get_publishers_info_by_topic(name + '/command')
            # Wait longer than the maximum accepted 300ms ROS command lifetime.
            until = time.monotonic() + .4
            while time.monotonic() < until: executor.spin_once(timeout_sec=.02)
            second = node.create_publisher(AbsoluteHeadingCommand, name + '/command', 20)
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=.02)
                infos = node.get_publishers_info_by_topic(name + '/command')
                if len(infos) == 1 and second.get_subscription_count(): break
            assert len(infos) == 1 and second.get_subscription_count()
            second_gid = bytes(infos[0].endpoint_gid)
            assert second_gid != first_gid
            sequence, deadline, next_send = 0, time.monotonic() + 2, 0.
            while time.monotonic() < deadline and second_gid not in state['receipts']:
                now = time.monotonic()
                if now >= next_send:
                    sequence += 1; send(second, sequence); next_send = now + .05
                executor.spin_once(timeout_sec=.01)
            assert second_gid in state['receipts'], 'new manual owner was not admitted after previous publisher left'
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
