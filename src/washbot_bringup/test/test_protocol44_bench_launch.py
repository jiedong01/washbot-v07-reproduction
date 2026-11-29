#!/usr/bin/env python3
"""Static contracts for the locked Protocol 4.4 localhost bench."""

import importlib.util
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SOURCE_ROOT = PACKAGE_ROOT.parent
BASE_CONFIG = (
    SOURCE_ROOT
    / 'washbot_base_driver'
    / 'config'
    / 'base_driver_protocol44.yaml'
)
MOTION_CONFIG = PACKAGE_ROOT / 'config' / 'motion_chain_protocol44.yaml'
LAUNCH_PATH = (
    PACKAGE_ROOT / 'launch' / 'washbot_protocol44_bench.launch.py'
)
MOTION_GATE_SOURCE = (
    PACKAGE_ROOT / 'washbot_bringup' / 'motion_gate_node.py'
)


def load_launch_module():
    """Load launch helpers without starting ROS processes."""
    specification = importlib.util.spec_from_file_location(
        'washbot_protocol44_bench_launch', LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def load_node_parameters(path, node_name):
    """Load one node's ROS parameters from YAML."""
    value = yaml.safe_load(path.read_text(encoding='utf-8'))
    return value[node_name]['ros__parameters']


def test_protocol44_motion_config_keeps_product_output_locked():
    """The installed Protocol 4.4 chain cannot publish final velocity."""
    gate = load_node_parameters(MOTION_CONFIG, 'motion_gate')

    assert gate['output_topic'] == '/cmd_vel_final'
    assert gate['output_enabled'] is False
    assert gate['protocol44_base_acceptance_authorized'] is False
    assert gate['evaluation_rate_hz'] == 50.0
    assert gate['selected_topic'] == '/cmd_vel_selected'
    assert gate['collision_safe_topic'] == '/cmd_vel_collision_safe'
    assert gate['link_state_topic'] == '/base/link_state'


def test_bench_defaults_use_isolated_topic_and_loopback_endpoints():
    """Default validation accepts only the zero-motion localhost contract."""
    module = load_launch_module()

    module.validate_protocol44_bench_options(
        module.DEFAULT_BENCH_COMMAND_TOPIC,
        '127.0.0.1',
        '127.0.0.1',
        25445,
        25444,
        False,
        False,
    )
    assert module.FINAL_MOTION_CHAIN_READY is False
    assert module.DEFAULT_BENCH_COMMAND_TOPIC == (
        '/protocol44/bench/base_cmd'
    )


@pytest.mark.parametrize(
    'values',
    [
        {'command_topic': '/cmd_vel'},
        {'command_topic': '/cmd_vel_final'},
        {'local_ip': '192.168.10.2'},
        {'mcu_ip': '192.168.10.5'},
        {'local_port': 25444},
        {'local_port': 0},
        {'mcu_port': 65536},
        {'connect_upper_velocity_sources': True},
        {'enable_motion_gate_output': True},
    ],
)
def test_bench_rejects_motion_or_real_network_configuration(values):
    """Unsafe launch options fail before either ROS node is created."""
    module = load_launch_module()
    options = {
        'command_topic': module.DEFAULT_BENCH_COMMAND_TOPIC,
        'local_ip': '127.0.0.1',
        'mcu_ip': '127.0.0.1',
        'local_port': 25445,
        'mcu_port': 25444,
        'connect_upper_velocity_sources': False,
        'enable_motion_gate_output': False,
    }
    options.update(values)

    with pytest.raises(RuntimeError):
        module.validate_protocol44_bench_options(**options)


def test_bench_builds_only_base_and_locked_gate(tmp_path, monkeypatch):
    """The launch contains no arbiter, smoother, collision, or Nav2 node."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    module = load_launch_module()
    actions = module.build_protocol44_bench_actions(
        str(BASE_CONFIG),
        str(MOTION_CONFIG),
        module.DEFAULT_BENCH_COMMAND_TOPIC,
        '127.0.0.1',
        '127.0.0.1',
        25445,
        25444,
    )
    rendered = LAUNCH_PATH.read_text(encoding='utf-8')

    assert len(actions) == 2
    assert "package='washbot_base_driver'" in rendered
    assert "executable='motion_gate'" in rendered
    assert "'output_enabled': False" in rendered
    assert "package='nav2_" not in rendered
    assert "executable='cmd_vel_arbiter'" not in rendered


def test_bench_graph_has_no_legacy_or_final_base_subscription():
    """Bench base input is isolated from both public command endpoints."""
    base = load_node_parameters(BASE_CONFIG, 'base_driver_node')
    gate = load_node_parameters(MOTION_CONFIG, 'motion_gate')
    module = load_launch_module()

    assert base['cmd_topic'] == '/cmd_vel_final'
    assert gate['output_topic'] == '/cmd_vel_final'
    assert module.DEFAULT_BENCH_COMMAND_TOPIC not in {
        '/cmd_vel',
        '/cmd_vel_final',
        gate['selected_topic'],
        gate['collision_safe_topic'],
    }


def test_gate_input_qos_accepts_volatile_base_status_publishers():
    """Link and external inhibit inputs must match normal ROS publishers."""
    source = MOTION_GATE_SOURCE.read_text(encoding='utf-8')

    assert 'input_status_qos = QoSProfile(' in source
    assert 'durability=DurabilityPolicy.VOLATILE' in source
    assert 'self._link_callback,\n            input_status_qos,' in source
    assert 'self._external_inhibit_callback,\n            input_status_qos,' in source
