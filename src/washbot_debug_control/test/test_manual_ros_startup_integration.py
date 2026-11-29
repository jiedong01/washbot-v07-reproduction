"""Actual menu startup parameter discovery with a loopback-only P5 peer."""
import os
from pathlib import Path
import random
import socket
import subprocess
import sys
import threading
import time

import pytest
import yaml

from washbot_debug_control.environment import process_sources
from washbot_debug_control.manual_ros_startup import query_heading_driver

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/washbot_base_driver/test'))
from protocol5_heading_loopback import HeadingUdpPeer  # noqa: E402


def _port(ip):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


def test_real_driver_discovery_without_hardware(tmp_path, monkeypatch):
    others = [row for row in process_sources()
              if any(Path(arg).name == 'base_driver_node' for arg in row.get('argv', [])[:3])]
    if others:
        pytest.skip('another base driver exists; no isolated global process discovery possible')
    driver = Path(os.environ['WASHBOT_TEST_BASE_DRIVER']).resolve(strict=True)
    dds = ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'
    domain = random.SystemRandom().randrange(160, 190)
    for key, value in {'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
                       'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp',
                       'FASTRTPS_DEFAULT_PROFILES_FILE': str(dds),
                       'ROS_LOG_DIR': str(tmp_path / 'ros_logs')}.items():
        monkeypatch.setenv(key, value)
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    raw = yaml.safe_load((ROOT / 'src/washbot_base_driver/config/base_driver_protocol5.yaml').read_text())
    params = raw['base_driver_node']['ros__parameters']
    params.update(transport='udp', local_ip='127.0.0.1', mcu_ip='127.0.0.2',
                  local_port=host_port, mcu_port=mcu_port,
                  serial_port='/__washbot_isolated__/no_serial',
                  verify_mcu_ip=True, verify_mcu_port=True,
                  autonomous_mode=False, cmd_topic='/cmd_vel_real_test',
                  max_vx=.2, max_wz=.4, cmd_timeout_ms=250,
                  manual_ultrasonic_gate=True, active_brake_on_stop=True)
    config = tmp_path / 'loopback_driver.yaml'
    config.write_text(yaml.safe_dump({'base_driver_node': {'ros__parameters': params}}))
    peer = HeadingUdpPeer(('127.0.0.2', mcu_port), ('127.0.0.1', host_port), 'bench')
    worker = threading.Thread(target=peer.serve, kwargs={'duration': 18.})
    child = None
    try:
        worker.start()
        with (tmp_path / 'driver.log').open('w') as log:
            child = subprocess.Popen([str(driver), '--ros-args', '--params-file', str(config)],
                                     env=os.environ.copy(), stdout=log, stderr=subprocess.STDOUT)
            time.sleep(.5)
            assert child.poll() is None, 'driver exited; inspect driver.log'
            values, topics, source = query_heading_driver(ROOT)
            assert source['pid'] == child.pid
            assert values['protocol_version'] == '5.0'
            assert values['autonomous_mode'] is False
            assert topics['command'] == '/base/heading_command'
            assert topics['receipt'] == '/base/heading_stop_receipt'
            assert not peer.model.active and not peer.model.motor_permitted
    finally:
        if child is not None and child.poll() is None:
            child.terminate()
            try: child.wait(timeout=4)
            except subprocess.TimeoutExpired: child.kill(); child.wait(timeout=4)
        peer.stop()
        if worker.is_alive(): worker.join(timeout=2)
        assert not worker.is_alive()
