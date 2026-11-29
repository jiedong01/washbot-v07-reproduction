"""STOP feedback check via real ROS driver and loopback-only synthetic peer.

The injected velocity and finite stopping response are simulated. This test
never connects to a real device and does not establish physical braking.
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

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from washbot_msgs.msg import (AbsoluteHeadingCommand, AbsoluteHeadingStopReceipt,
                              BaseLinkState, BaseState)

from washbot_debug_control.manual_stop_confirmation import BaseStopSample
from washbot_debug_control.manual_stop_receipt import StopReceipt, StopReceiptGuard


ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_base_driver/test'))
from protocol5_heading_loopback import HeadingUdpPeer  # noqa: E402


def _port(address):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((address, 0))
        return sock.getsockname()[1]


def test_driver_stop_feedback_confirms_only_after_simulated_velocity_decelerates(tmp_path, monkeypatch):
    prefix = Path(get_package_prefix('washbot_base_driver'))
    driver = Path(os.environ.get('WASHBOT_TEST_BASE_DRIVER',
                                prefix / 'lib/washbot_base_driver/base_driver_node')).resolve(strict=True)
    config = ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    name = '/stop_feedback_' + uuid.uuid4().hex
    domain = random.SystemRandom().randrange(160, 190)
    dds = ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds)}.items():
        monkeypatch.setenv(key, value)
    env = os.environ.copy()
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port), 'bench')
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 10.0})
    args = [str(driver), '--ros-args', '--params-file', str(config),
            '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1',
            '-p', 'mcu_ip:=127.0.0.2', '-p', f'local_port:={host_port}',
            '-p', f'mcu_port:={mcu_port}', '-p', 'verify_mcu_ip:=true',
            '-p', 'verify_mcu_port:=true', '-p', 'state_timeout_ms:=200',
            '-p', 'session_id:=4660', '-p', f'cmd_topic:={name}/no_command',
            '-p', f'base_state_topic:={name}/state', '-p', f'base_link_state_topic:={name}/link',
            '-p', f'mode_command_topic:={name}/no_mode', '-p', f'camera_command_topic:={name}/no_camera',
            '-p', f'communication_rearm_ack_topic:={name}/no_rearm',
            '-r', f'/base/heading_command:={name}/command',
            '-r', f'/base/heading_stop_receipt:={name}/receipt']
    context, node, executor, child = Context(), None, None, None
    observed = {'link': None, 'link_at': 0.0, 'base': None, 'guard': None,
                'identity': None, 'result': 'waiting', 'saw_moving': False, 'receipts': 0}
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(args, env=env, stdout=log, stderr=subprocess.STDOUT)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node('stop_feedback_probe', context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            publisher = node.create_publisher(AbsoluteHeadingCommand, name + '/command', 20)
            def on_base(message):
                now = time.monotonic()
                observed['base'] = message
                guard = observed['guard']
                if guard is None:
                    return
                link = observed['link']
                assert link and now - observed['link_at'] < .2
                observed['saw_moving'] |= abs(message.vx_actual_mm_s) > 20
                sample = BaseStopSample(
                    (message.boot_id, message.session_id_echo, observed['identity'][2]),
                    message.frame_seq, message.cmd_seq_echo, message.control_mode,
                    message.vx_actual_mm_s, message.wz_actual_mrad_s, now)
                result = guard.observe(now, sample)
                if abs(message.vx_actual_mm_s) > 20:
                    assert result != 'confirmed'
                observed['result'] = result

            def on_link(message):
                observed['link'] = message
                observed['link_at'] = time.monotonic()

            def on_receipt(message):
                guard = observed['guard']
                if guard is None:
                    return
                receipt = StopReceipt((message.boot_id, message.session_id,
                                       message.command_generation),
                                      message.command_sequence, message.wire_sequence,
                                      bytes(message.publisher_gid))
                if guard.accept(receipt, time.monotonic()):
                    observed['receipts'] += 1

            node.create_subscription(BaseState, name + '/state', on_base, 20)
            node.create_subscription(BaseLinkState, name + '/link', on_link, 20)
            node.create_subscription(AbsoluteHeadingStopReceipt, name + '/receipt', on_receipt, 20)
            deadline = time.monotonic() + 6
            infos = []
            while time.monotonic() < deadline and child.poll() is None:
                executor.spin_once(timeout_sec=.05)
                infos = node.get_publishers_info_by_topic(name + '/command')
                if (observed['link'] and observed['base'] and observed['link'].communication_ready
                        and publisher.get_subscription_count() and len(infos) == 1):
                    break
            link = observed['link']
            assert link and link.communication_ready and observed['base'] and len(infos) == 1
            identity = (link.boot_id, link.session_id, link.command_generation)
            start = time.monotonic()
            guard = StopReceiptGuard(identity=identity, publisher_gid=bytes(infos[0].endpoint_gid),
                baseline_command_sequence=link.last_tx_seq, started_at=start,
                timeout_s=2.0, feedback_timeout_s=.2, required_frames=3,
                linear_threshold_mm_s=20, angular_threshold_mrad_s=30)
            observed['guard'], observed['identity'] = guard, identity
            # Inject simulated external velocity while actual typed STOP requests
            # are correlated to their own driver receipts and fresh feedback.
            peer.model.actual_vx_m_s = .05
            sequence, next_send = 0, start
            while time.monotonic() < start + 2.4 and observed['result'] == 'waiting':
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
                    publisher.publish(message)
                    next_send = now + .06
                executor.spin_once(timeout_sec=.01)
            if observed['result'] == 'waiting':
                observed['result'] = guard.observe(time.monotonic(), None)
            assert observed['saw_moving'], 'simulated initial velocity was not observed'
            assert observed['receipts'] > 0, 'no matching STOP receipt'
            assert observed['result'] == 'confirmed', observed['result']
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
