"""Policy tests for vehicle lidar follow delivery."""

import ast
from pathlib import Path


def test_vehicle_follow_publishes_task_cmd_vel_only():
    source_path = Path(__file__).parents[1] / (
        'washbot_decision/vehicle_lidar_follow_node.py'
    )
    source = source_path.read_text(encoding='utf-8')
    assert '/cmd_vel_task' in source or "cmd_vel_topic" in source
    assert '/cmd_vel_final' not in source


def test_workbay_manager_entry_points_to_follow_node():
    script = Path(__file__).parents[1] / 'scripts/nodes/workbay_mapping_manager'
    text = script.read_text(encoding='utf-8')
    assert 'vehicle_lidar_follow_node' in text
