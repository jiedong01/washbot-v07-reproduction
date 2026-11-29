"""Real P5 driver + loopback-only synthetic peer; no physical endpoint.

The peer implements a limited GET_PARAM subset with synthetic defaults. This
checks the driver's transaction path and bench refusal, not physical values,
movement, RTOS behavior or an acceptance of the new heading control chain.
"""
import os
from pathlib import Path
import random
import socket
import subprocess
import sys
import time
import uuid

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from washbot_msgs.msg import BaseLinkState, BaseState, UltrasonicState
from washbot_msgs.srv import GetBaseParameter


def _port(address):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((address, 0))
        return sock.getsockname()[1]


def test_candidate_driver_reads_simulated_parameters_without_admitting_bench_motion(tmp_path):
    source = Path(__file__).resolve().parents[1]
    simulator = source / 'test/protocol5_heading_loopback.py'
    config = source / 'config/base_driver_protocol5.yaml'
    driver = Path(os.environ['WASHBOT_TEST_BASE_DRIVER']).resolve(strict=True)
    assert driver.is_file() and simulator.is_file() and config.is_file()
    host_port, mcu_port = _port('127.0.0.1'), _port('127.0.0.2')
    domain = random.SystemRandom().randrange(160, 190)
    name = '/heading_parameter_test_' + uuid.uuid4().hex
    env = os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(domain), ROS_LOCALHOST_ONLY='1')
    previous_localhost = os.environ.get('ROS_LOCALHOST_ONLY')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    simulator_args = [sys.executable, str(simulator), '--listen-ip', '127.0.0.2',
                      '--listen-port', str(mcu_port), '--host-ip', '127.0.0.1',
                      '--host-port', str(host_port), '--profile', 'bench', '--duration', '15']
    driver_args = [str(driver), '--ros-args', '--params-file', str(config),
                   '-p', 'transport:=udp', '-p', 'local_ip:=127.0.0.1',
                   '-p', 'mcu_ip:=127.0.0.2', '-p', f'local_port:={host_port}',
                   '-p', f'mcu_port:={mcu_port}', '-p', 'verify_mcu_ip:=true',
                   '-p', 'verify_mcu_port:=true', '-p', 'state_timeout_ms:=200',
                   '-p', 'session_id:=4660', '-p', f'cmd_topic:={name}/no_command',
                   '-p', f'base_state_topic:={name}/state',
                   '-p', f'base_link_state_topic:={name}/link',
                   '-p', f'ultrasonic_state_topic:={name}/ultrasound',
                   '-p', f'device_info_topic:={name}/device',
                   '-p', f'system_state_topic:={name}/system',
                   '-p', f'mode_command_topic:={name}/no_mode',
                   '-p', f'camera_command_topic:={name}/no_camera',
                   '-p', f'communication_rearm_ack_topic:={name}/no_rearm',
                   '-p', f'get_parameter_service:={name}/get_parameter',
                   '-p', f'set_parameter_service:={name}/no_set',
                   '-p', f'clear_fault_service:={name}/no_clear']
    children, logs = [], []
    context = Context()
    node = None
    executor = None
    try:
        for label, args in (('simulator', simulator_args), ('driver', driver_args)):
            log = (tmp_path / (label + '.log')).open('w', encoding='utf-8')
            logs.append(log)
            children.append(subprocess.Popen(args, env=env, stdout=log, stderr=subprocess.STDOUT))
            time.sleep(0.2)
        rclpy.init(args=[], context=context, domain_id=domain)
        node = rclpy.create_node('heading_parameter_probe', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        observed = {}
        for message_type, suffix in ((BaseState, 'state'), (BaseLinkState, 'link'),
                                     (UltrasonicState, 'ultrasound')):
            node.create_subscription(message_type, f'{name}/{suffix}',
                                     lambda msg, key=suffix: observed.__setitem__(key, msg), 20)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and all(p.poll() is None for p in children):
            executor.spin_once(timeout_sec=0.1)
            if len(observed) == 3 and observed['link'].communication_ready:
                break
        assert all(p.poll() is None for p in children), 'simulator or driver exited early'
        assert len(observed) == 3 and observed['link'].communication_ready
        assert observed['state'].status_flags & BaseState.STATUS_ODOM_INVALID
        assert observed['ultrasound'].valid_mask == 0
        assert not observed['link'].motion_allowed
        client = node.create_client(GetBaseParameter, f'{name}/get_parameter')
        assert client.wait_for_service(timeout_sec=3.0)
        for parameter, expected in ((0x0007, 750), (0x0011, 70), (0x0012, 150),
                                    (0x0013, 400), (0x0014, 100), (0x001E, 2)):
            request = GetBaseParameter.Request()
            request.param_id = parameter
            future = client.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=3.0)
            assert future.done() and future.exception() is None
            response = future.result()
            assert response.success, response.message
            assert response.transaction_id != 0 and response.uint_value == expected
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if context.ok():
            rclpy.shutdown(context=context)
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    child.kill()
                    child.wait(timeout=4)
        for log in logs:
            log.close()
        if previous_localhost is None:
            os.environ.pop('ROS_LOCALHOST_ONLY', None)
        else:
            os.environ['ROS_LOCALHOST_ONLY'] = previous_localhost
