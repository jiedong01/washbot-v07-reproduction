"""ROS manual bridge + real driver + loopback-only simulated bench MCU."""
import os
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
from washbot_debug_control.manual_ros_bridge import ManualRosBridge

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_base_driver/test'))
from protocol5_heading_loopback import HeadingUdpPeer  # noqa: E402


def _port(ip):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


@pytest.mark.parametrize('profile, driver_kind, expected_ready', [
    ('bench', 'isolated', False),
    ('bench_odom_valid', 'isolated', False),
    ('synthetic', 'isolated', True),
    ('synthetic', 'production', False),
])
def test_bridge_initialization_respects_mcu_sensor_admission(
        tmp_path, monkeypatch, profile, driver_kind, expected_ready):
    variable = 'WASHBOT_TEST_ISOLATED_DRIVER' if driver_kind == 'isolated' else 'WASHBOT_TEST_BASE_DRIVER'
    driver = Path(os.environ[variable]).resolve(strict=True)
    source_config = ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml'
    parameters = yaml.safe_load(source_config.read_text())['base_driver_node']['ros__parameters']
    config = tmp_path / 'driver.yaml'
    config.write_text(yaml.safe_dump({'/**': {'ros__parameters': parameters}}))
    dds = ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'
    domain = random.SystemRandom().randrange(160, 190)
    prefix = '/washbot_debug_test/manual_bridge_' + uuid.uuid4().hex
    topics = {key: prefix + '/' + key for key in
              ('command', 'receipt', 'mode', 'rearm', 'link', 'base', 'system', 'imu', 'diagnostics')}
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds)}.items():
        monkeypatch.setenv(key, value)
    args = [str(driver), '--ros-args', '--params-file', str(config), '-r', f'__ns:={prefix}',
            '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1', '-p', 'mcu_ip:=127.0.0.2',
            '-p', f'local_port:={host_port}', '-p', f'mcu_port:={mcu_port}',
            '-p', 'autonomous_mode:=false',
            '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true',
            '-p', 'state_timeout_ms:=200', '-p', 'cmd_timeout_ms:=250', '-p', 'session_id:=4660',
            '-p', f'cmd_topic:={prefix}/no_twist', '-p', f'base_state_topic:={topics["base"]}',
            '-p', f'base_link_state_topic:={topics["link"]}', '-p', f'system_state_topic:={topics["system"]}',
            '-p', f'imu_topic:={topics["imu"]}', '-p', f'diagnostics_topic:={topics["diagnostics"]}',
            '-p', f'mode_command_topic:={topics["mode"]}',
            '-p', f'communication_rearm_ack_topic:={topics["rearm"]}',
            '-r', f'/base/heading_command:={topics["command"]}',
            '-r', f'/base/heading_stop_receipt:={topics["receipt"]}']
    values = dict(state_timeout_ms=200, system_state_timeout_ms=300, imu_stale_threshold_ms=200,
                  cmd_timeout_ms=250, valid_ms=100, stopped_confirm_frames=3,
                  stopped_linear_threshold=.02, stopped_angular_threshold=.03)
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port),
                          'bench' if profile == 'bench_odom_valid' else profile)
    if profile == 'bench_odom_valid':
        peer.model.odom_valid = True
    if profile == 'synthetic':
        peer.model.robot_mode = 1
        peer.model.task_state = 2
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 12.})
    context = Context()
    child = node = executor = None
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w', encoding='utf-8') as log:
            child = subprocess.Popen(args, env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            rclpy.init(args=[], context=context, domain_id=domain)
            node = rclpy.create_node('manual_bench_bridge', context=context)
            executor = SingleThreadedExecutor(context=context); executor.add_node(node)
            bridge = ManualRosBridge(node, values, stop_timeout_s=2., topics=topics)
            deadline = time.monotonic() + 8
            next_check = time.monotonic()
            observed, initialized = False, False
            while time.monotonic() < deadline and child.poll() is None:
                executor.spin_once(timeout_sec=.01)
                now = time.monotonic()
                if now < next_check:
                    continue
                next_check = now + .05
                initialized = bridge.initialize_step()
                link = bridge.telemetry.latest_link
                if profile == 'bench' and link and link.communication_ready and link.odom_availability != 1:
                    observed = True
                    break
                if (profile == 'bench_odom_valid' and link and link.communication_ready
                        and link.odom_availability == 1 and link.ultrasonic_availability != 1):
                    observed = True
                    break
                if (driver_kind == 'production' and link and link.communication_ready
                        and link.odom_availability == link.ultrasonic_availability == link.imu_availability == 1
                        and link.reason == 'heading_physical_safety_evidence_unavailable'):
                    observed = True
                    break
                if initialized:
                    break
            assert child.poll() is None, 'driver exited; inspect driver.log'
            if not expected_ready:
                assert observed and not initialized, 'expected safety rejection was not observed'
                assert bridge.feedback() is None
            else:
                assert initialized, f'synthetic bridge failed: {bridge.failure}, link={link}'
                assert bridge.feedback().stopped_epoch == 0
            assert not peer.model.active and not peer.model.motor_permitted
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
