from pathlib import Path

import yaml


PACKAGE = Path(__file__).resolve().parents[1]


def test_default_contract_is_exact_time_metric_and_odom():
    config = yaml.safe_load((PACKAGE / 'config' / 'polygon_tf.yaml').read_text())
    parameters = config['polygon_tf_node']['ros__parameters']
    assert parameters['target_frame'] == 'odom'
    assert parameters['input_semantics'] == 'metric_3d'
    assert parameters['allow_latest_tf_fallback'] is False
    assert parameters['project_to_ground'] is False
    assert parameters['tf_timeout_sec'] == 0.2


def test_node_source_has_no_motion_publisher():
    source = (PACKAGE / 'washbot_sight' / 'perception' / 'polygon_tf_node.py').read_text()
    for topic in ('/cmd_vel', '/cmd_vel_nav', '/cmd_vel_final', '/cmd_vel_real_test'):
        assert topic not in source


def test_planner_and_mapping_packages_are_not_dependencies():
    package_xml = (PACKAGE / 'package.xml').read_text()
    assert 'washbot_planner' not in package_xml
    assert 'washbot_bringup' not in package_xml


def test_visualization_uses_test_only_camera_frame():
    source = (
        PACKAGE / 'washbot_sight' / 'perception' / 'visualization_fixture.py'
    ).read_text()
    assert 'SIMULATED / TEST ONLY' in source
    assert 'test_camera_optical_frame' in source
