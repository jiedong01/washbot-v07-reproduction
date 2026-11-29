"""Exercise startup restrictions without opening any physical endpoint."""
import os
from pathlib import Path
import random
import resource
import shutil
import socket
import subprocess

import pytest

ROOT = Path(__file__).resolve().parents[3]


def port(ip):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((ip, 0))
        return sock.getsockname()[1]


@pytest.mark.parametrize('fault', ['namespace', 'serial'])
def test_test_driver_refuses_unsafe_context_before_opening_hardware(tmp_path, fault):
    driver = Path(os.environ['WASHBOT_TEST_ISOLATED_DRIVER']).resolve(strict=True)
    env = os.environ.copy()
    env.update(ROS_LOG_DIR=str(tmp_path / 'ros_logs'),
               ROS_DOMAIN_ID=str(random.SystemRandom().randrange(160, 190)),
               ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               FASTRTPS_DEFAULT_PROFILES_FILE=str(
                   ROOT/'src/washbot_debug_control/config/isolated_udp.xml'))
    namespace = '/not_a_test' if fault == 'namespace' else '/washbot_debug_test/guard'
    transport = 'serial' if fault == 'serial' else 'udp'
    args = [str(driver), '--ros-args', '-r', f'__ns:={namespace}',
            '-p', 'protocol_version:="5.0"', '-p', f'transport:={transport}',
            '-p', 'serial_port:=/__washbot_isolated__/never_open',
            '-p', 'local_ip:=127.0.0.1', '-p', 'mcu_ip:=127.0.0.2',
            '-p', f'local_port:={port("127.0.0.1")}', '-p', f'mcu_port:={port("127.0.0.2")}',
            '-p', 'verify_mcu_ip:=true', '-p', 'verify_mcu_port:=true']
    def disable_core_dump():
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
    result = subprocess.run(args, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            text=True, timeout=5, preexec_fn=disable_core_dump)
    assert result.returncode != 0
    assert 'Opened' not in result.stdout
    if fault == 'namespace':
        assert 'isolated simulator requires loopback UDP' in result.stdout



def test_isolated_dds_is_checked_before_ros_initialization(tmp_path):
    driver = Path(os.environ['WASHBOT_TEST_ISOLATED_DRIVER']).resolve(strict=True)
    env = os.environ.copy()
    # Invalid domain makes the old ROS initialization fail before participant
    # creation; the new test guard must reject it first. The valid DDS profile
    # and localhost-only setting keep even a regression off physical networks.
    env.update(ROS_LOG_DIR=str(tmp_path / 'ros_logs'), ROS_DOMAIN_ID='invalid',
               ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
               FASTRTPS_DEFAULT_PROFILES_FILE=str(
                   ROOT / 'src/washbot_debug_control/config/isolated_udp.xml'))
    trace = tmp_path / 'network.strace'
    tracer = shutil.which('strace')
    command = ([tracer, '-f', '-e', 'trace=network', '-o', str(trace), str(driver)]
               if tracer else [str(driver)])
    result = subprocess.run(command, env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, timeout=5)
    assert result.returncode != 0
    assert 'isolated DDS environment before ROS initialization' in result.stdout
    if tracer:
        assert not any(call in trace.read_text() for call in (
            'socket(', 'connect(', 'bind(', 'sendto(', 'sendmsg('))
