#!/usr/bin/env python3
# Copyright 2026 WashBot Project Contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Static contracts for the isolated Stage D software motion chain."""

import importlib.util
from pathlib import Path

import pytest
import yaml

from washbot_bringup.motion_gate import DEFAULT_BLOCKING_STATUS_MASK


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = PACKAGE_ROOT / 'config' / 'motion_chain.yaml'
LAUNCH_PATH = PACKAGE_ROOT / 'launch' / 'washbot_motion_chain.launch.py'


def load_launch_module():
    """Load the launch source without starting any ROS node."""
    specification = importlib.util.spec_from_file_location(
        'washbot_motion_chain_launch', LAUNCH_PATH
    )
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def load_parameters():
    """Return all node parameter dictionaries from the Stage D YAML."""
    value = yaml.safe_load(CONFIG_PATH.read_text(encoding='utf-8'))
    return {
        name: node['ros__parameters'] for name, node in value.items()
    }


def test_motion_chain_yaml_preserves_topic_contract():
    """Each output must feed exactly the next Stage D component."""
    parameters = load_parameters()
    arbiter = parameters['cmd_vel_arbiter']
    collision = parameters['collision_monitor']
    gate = parameters['motion_gate']

    assert arbiter['output_topic'] == '/cmd_vel_selected'
    assert gate['selected_topic'] == arbiter['output_topic']
    assert collision['cmd_vel_in_topic'] == '/cmd_vel_smoothed'
    assert collision['cmd_vel_out_topic'] == '/cmd_vel_collision_safe'
    assert gate['collision_safe_topic'] == collision['cmd_vel_out_topic']
    assert gate['base_state_topic'] == '/base/state'
    assert gate['link_state_topic'] == '/base/link_state'
    assert gate['external_inhibit_topic'] == (
        '/motion_gate/external_inhibit'
    )
    assert gate['output_topic'] == '/cmd_vel_final'
    assert gate['policy_reason_topic'] == '/motion_gate/policy_reason'
    assert gate['inhibit_topic'] == '/motion_gate/inhibit'
    assert gate['rearm_service'] == '/motion_gate/rearm'


def test_motion_chain_yaml_keeps_final_output_locked():
    """Installing the YAML cannot enable a final velocity publication."""
    gate = load_parameters()['motion_gate']

    assert gate['output_enabled'] is False
    assert gate['allowed_safety_states'] == [0, 1]
    assert gate['blocking_status_mask'] == DEFAULT_BLOCKING_STATUS_MASK
    assert gate['selected_timeout_s'] <= 0.25
    assert gate['collision_timeout_s'] <= 0.25
    assert gate['base_state_timeout_s'] <= 0.50
    assert gate['link_state_timeout_s'] <= 0.50
    assert gate['max_linear_x'] <= 0.30
    assert gate['max_angular_z'] <= 0.60


def test_motion_chain_yaml_arbiter_inputs_are_unique():
    """Teleop, task, and navigation sources must remain distinguishable."""
    arbiter = load_parameters()['cmd_vel_arbiter']
    topics = [
        arbiter['teleop_topic'],
        arbiter['task_topic'],
        arbiter['nav_topic'],
    ]

    assert len(set(topics)) == 3
    assert arbiter['output_topic'] not in topics
    assert arbiter['priority'] == ['teleop', 'task', 'nav']


def test_stage_d_smoother_limits_match_gate_contract():
    """Smoothing cannot expand the gate's velocity envelope."""
    parameters = load_parameters()
    smoother = parameters['velocity_smoother']
    gate = parameters['motion_gate']

    assert smoother['feedback'] == 'OPEN_LOOP'
    assert smoother['max_velocity'] == [gate['max_linear_x'], 0.0,
                                        gate['max_angular_z']]
    assert smoother['min_velocity'] == [-gate['max_linear_x'], 0.0,
                                        -gate['max_angular_z']]
    assert smoother['velocity_timeout'] <= gate['selected_timeout_s']
    assert smoother['max_accel'][1] == 0.0
    assert smoother['max_decel'][1] == 0.0


def test_stage_d_collision_monitor_is_fail_closed_scaffold():
    """Use the expected scan and conservative collision zone."""
    collision = load_parameters()['collision_monitor']
    stop_zone = collision['ChassisStop']

    assert collision['observation_sources'] == ['scan']
    assert collision['scan']['topic'] == '/scan'
    assert collision['scan']['enabled'] is True
    assert collision['source_timeout'] <= 0.25
    assert collision['stop_pub_timeout'] <= 0.25
    assert collision['base_shift_correction'] is False
    assert collision['polygons'] == ['ChassisStop']
    assert stop_zone['action_type'] == 'stop'
    assert stop_zone['max_points'] == 1
    assert stop_zone['enabled'] is True


def test_stage_d_launch_builds_full_isolated_chain(tmp_path, monkeypatch):
    """Default actions contain the four components and lifecycle manager."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    module = load_launch_module()
    nodes = module.build_stage_d_actions(
        str(CONFIG_PATH), True, True, True, True
    )

    assert len(nodes) == 5
    rendered = LAUNCH_PATH.read_text(encoding='utf-8')
    assert "package='washbot_base_driver'" not in rendered
    assert "package='nav2_velocity_smoother'" in rendered
    assert "package='nav2_collision_monitor'" in rendered
    assert "('cmd_vel', '/cmd_vel_selected')" in rendered
    assert "('cmd_vel_smoothed', '/cmd_vel_smoothed')" in rendered
    assert "name='motion_chain_lifecycle_manager'" in rendered
    assert "'autostart': True" in rendered
    assert "{'output_enabled': False}" in rendered


def test_stage_d_optional_processors_manage_only_started_nodes(
    tmp_path, monkeypatch
):
    """Diagnostic subsets must not manage an absent lifecycle node."""
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    module = load_launch_module()
    smoother_only = module.build_stage_d_actions(
        str(CONFIG_PATH), False, True, False, False
    )
    no_processors = module.build_stage_d_actions(
        str(CONFIG_PATH), True, False, False, True
    )

    assert len(smoother_only) == 2
    assert len(no_processors) == 2


def test_stage_d_launch_boundary_keeps_base_disconnected():
    """Stage D accepts software processors but always rejects the real base."""
    module = load_launch_module()

    module.validate_stage_d_options(False)
    with pytest.raises(RuntimeError):
        module.validate_stage_d_options(True)


def test_stage_d_readiness_constant_remains_false():
    """A software-chain milestone cannot declare the final chain ready."""
    module = load_launch_module()

    assert module.FINAL_MOTION_CHAIN_READY is False


def test_stage_d_resolves_only_versioned_configurations():
    """Rollback selection is explicit and cannot escape the config folder."""
    module = load_launch_module()

    development = module.resolve_motion_configuration(
        str(PACKAGE_ROOT), 'development'
    )
    protocol44 = module.resolve_motion_configuration(
        str(PACKAGE_ROOT), 'protocol44'
    )
    protocol5 = module.resolve_motion_configuration(
        str(PACKAGE_ROOT), 'protocol5'
    )

    assert development.endswith('/config/motion_chain.yaml')
    assert protocol44.endswith('/config/motion_chain_protocol44.yaml')
    assert protocol5.endswith('/config/motion_chain_protocol5.yaml')
    with pytest.raises(RuntimeError):
        module.resolve_motion_configuration(str(PACKAGE_ROOT), '../unsafe')
