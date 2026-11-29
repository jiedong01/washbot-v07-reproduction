#!/usr/bin/env python3
"""Static contracts for the integrated Protocol 5 runtime launch."""

import importlib.util
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
LAUNCH_PATH = PACKAGE_ROOT / 'launch' / 'washbot_protocol5.launch.py'
CONFIG_PATH = PACKAGE_ROOT / 'config' / 'motion_chain_protocol5.yaml'
MAPPING_LAUNCH = PACKAGE_ROOT / 'launch' / 'washbot_mapping.launch.py'
NAVIGATION_LAUNCH = (
    PACKAGE_ROOT / 'launch' / 'washbot_navigation.launch.py'
)
WORKBAY_LAUNCH = (
    PACKAGE_ROOT / 'launch' / 'washbot_workbay_mapping.launch.py'
)


def load_launch_module():
    specification = importlib.util.spec_from_file_location(
        'washbot_protocol5_launch', LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def load_parameters():
    value = yaml.safe_load(CONFIG_PATH.read_text(encoding='utf-8'))
    return {
        name: node['ros__parameters'] for name, node in value.items()
    }


def test_protocol5_chain_has_one_final_velocity_route():
    parameters = load_parameters()
    arbiter = parameters['cmd_vel_arbiter']
    collision = parameters['collision_monitor']
    gate = parameters['motion_gate']

    assert arbiter['output_topic'] == '/cmd_vel_selected'
    assert collision['cmd_vel_in_topic'] == '/cmd_vel_smoothed'
    assert collision['cmd_vel_out_topic'] == '/cmd_vel_collision_safe'
    assert gate['selected_topic'] == '/cmd_vel_selected'
    assert gate['collision_safe_topic'] == '/cmd_vel_collision_safe'
    assert gate['output_topic'] == '/cmd_vel_final'
    assert gate['protocol_profile'] == '5.0'
    assert gate['output_enabled'] is False


def test_protocol5_runtime_starts_one_base_and_no_legacy_imu_owner(
    tmp_path, monkeypatch
):
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    module = load_launch_module()
    actions = module.build_protocol5_actions(
        '/base.yaml', '/motion.yaml', {}, 'mapping', False,
        True, False
    )
    source = LAUNCH_PATH.read_text(encoding='utf-8')

    assert len(actions) == 7
    assert source.count("executable='base_driver_node'") == 1
    assert "executable='protocol5_task_coordinator'" in source
    assert 'mcu_imu_bridge' not in source


def test_protocol5_output_requires_an_active_task_role():
    module = load_launch_module()

    module.validate_protocol5_options('idle', False)
    module.validate_protocol5_options('mapping', True)
    with pytest.raises(RuntimeError):
        module.validate_protocol5_options('idle', True)
    with pytest.raises(RuntimeError):
        module.validate_protocol5_options('unknown', False)


def test_task_owner_uses_external_inhibit_without_velocity_publication():
    coordinator = (
        PACKAGE_ROOT.parent
        / 'washbot_decision'
        / 'washbot_decision'
        / 'protocol5_task_coordinator.py'
    ).read_text(encoding='utf-8')

    assert "'/motion_gate/external_inhibit'" in coordinator
    for topic in (
        '/cmd_vel',
        '/cmd_vel_nav',
        '/cmd_vel_task',
        '/cmd_vel_selected',
        '/cmd_vel_final',
    ):
        assert topic not in coordinator


def test_mapping_and_navigation_select_protocol5_admission_semantics():
    mapping = MAPPING_LAUNCH.read_text(encoding='utf-8')
    navigation = NAVIGATION_LAUNCH.read_text(encoding='utf-8')
    workbay = WORKBAY_LAUNCH.read_text(encoding='utf-8')

    assert "'task_role': 'mapping'" in mapping
    assert "'allow_unverified_camera'" in mapping
    assert "'task_role': role" in navigation
    assert 'camera_command' not in navigation
    assert "'protocol_profile': protocol_profile" in workbay
    assert "'start_protocol5_task_coordinator': 'false'" in workbay
    assert "executable='rectangle_wheel_stop_node'" in workbay
    assert 'enable_semantic_capture' in workbay
    assert 'UnlessCondition' in workbay


def test_protocol5_ekf_is_selected_without_duplicate_gyro_input():
    mapping = MAPPING_LAUNCH.read_text(encoding='utf-8')
    navigation = NAVIGATION_LAUNCH.read_text(encoding='utf-8')
    ekf = (
        PACKAGE_ROOT.parent
        / 'washbot_mapping'
        / 'config'
        / 'ekf_localization_imu.yaml'
    ).read_text(encoding='utf-8')

    assert 'ekf_localization_imu.yaml' in mapping
    assert 'ekf_localization_imu.yaml' in navigation
    assert 'enable_odom_trust' in mapping
    assert 'enable_odom_trust' in navigation
    assert "package='washbot_mapping'" in mapping
    assert "package='washbot_mapping'" in navigation
    assert 'odom_trust_scheduler' in mapping
    assert 'odom_trust_scheduler' in navigation
    active_ekf = '\n'.join(
        line.split('#', maxsplit=1)[0] for line in ekf.splitlines()
    )
    assert 'imu0: /imu/data_ekf' in active_ekf
    assert 'odom0: /wheel/odom_ekf' in active_ekf
    assert '/imu/gyro' not in active_ekf
