"""Tests for isolated Mapping/Localization validation contracts."""

import ast
import importlib.util
from pathlib import Path

import yaml


PACKAGE = Path(__file__).resolve().parents[1]
VALIDATION = PACKAGE / 'mapping_validation'
WORKSPACE = PACKAGE.parents[1]


def load_script(name):
    """Load a source script as a module."""
    path = VALIDATION / 'scripts' / name
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_launch_files_are_syntax_valid_and_motion_free():
    """Validation launch files must never acquire hardware or velocity."""
    for path in (VALIDATION / 'launch').glob('*.launch.py'):
        text = path.read_text(encoding='utf-8')
        ast.parse(text)
        assert 'washbot_base_driver' not in text
        assert 'sllidar_ros2' not in text
        assert '/cmd_vel' not in text


def test_offline_launch_safety_defaults():
    """Offline mapping and localization retain their hard safety defaults."""
    mapping = (VALIDATION / 'launch/offline_mapping.launch.py').read_text(
        encoding='utf-8'
    )
    localization = (
        VALIDATION / 'launch/offline_localization.launch.py'
    ).read_text(encoding='utf-8')
    assert "package='robot_state_publisher'" in mapping
    assert "executable='ekf_node'" in mapping
    assert "executable='async_slam_toolbox_node'" in mapping
    assert "executable='localization_slam_toolbox_node'" in localization
    assert "package='nav2_" not in localization


def test_contract_declares_no_hardware_or_twist():
    """The machine-readable safety contract must remain fail-closed."""
    contract = yaml.safe_load(
        (VALIDATION / 'config/validation_contract.yaml').read_text(
            encoding='utf-8'
        )
    )['mapping_validation']
    assert contract['default_ros_domain_id'] != 0
    assert contract['ros_localhost_only'] is True
    assert contract['safety'] == {
        'real_hardware_launch': False,
        'publish_twist': False,
        'nav2_autostart': False,
        'overwrite_existing_map': False,
    }


def test_current_repository_contract_passes():
    """The package must match the committed production candidates."""
    module = load_script('validate_mapping_contract.py')
    report = module.validate(WORKSPACE)
    assert report['status'] == 'PASS_STATIC', report['failures']


def write_metadata(path, topics):
    """Create a minimal rosbag2 metadata fixture."""
    storage = path / 'bag_0.db3'
    storage.write_bytes(b'fixture')
    data = {
        'rosbag2_bagfile_information': {
            'storage_identifier': 'sqlite3',
            'relative_file_paths': [storage.name],
            'duration': {'nanoseconds': 1000},
            'message_count': sum(item[2] for item in topics),
            'topics_with_message_count': [
                {
                    'topic_metadata': {'name': name, 'type': type_name},
                    'message_count': count,
                }
                for name, type_name, count in topics
            ],
        }
    }
    metadata = path / 'metadata.yaml'
    metadata.write_text(yaml.safe_dump(data), encoding='utf-8')
    return metadata


def test_bag_contract_accepts_complete_recording(tmp_path):
    """A complete bag exposes scan, odom, tf, and tf_static."""
    module = load_script('inspect_bag_contract.py')
    metadata = write_metadata(tmp_path, [
        ('/scan', 'sensor_msgs/msg/LaserScan', 10),
        ('/wheel/odom', 'nav_msgs/msg/Odometry', 10),
        ('/tf', 'tf2_msgs/msg/TFMessage', 10),
        ('/tf_static', 'tf2_msgs/msg/TFMessage', 1),
    ])
    report = module.inspect(metadata)
    assert report['status'] == 'PASS_STATIC'
    assert report['odom_replay_source'] == '/wheel/odom'
    assert report['recorded_tf_is_not_replayed'] is True


def test_bag_contract_rejects_incomplete_recording(tmp_path):
    """Missing TF or odometry cannot be called a complete SLAM bag."""
    module = load_script('inspect_bag_contract.py')
    metadata = write_metadata(tmp_path, [
        ('/scan', 'sensor_msgs/msg/LaserScan', 10),
    ])
    report = module.inspect(metadata)
    assert report['status'] == 'FAIL'
    assert any('/tf' in failure for failure in report['failures'])
    assert any('odom' in failure for failure in report['failures'])


def test_rviz_contains_required_mapping_displays():
    """The isolated RViz profile covers the field acceptance views."""
    text = (VALIDATION / 'rviz/mapping_validation.rviz').read_text(
        encoding='utf-8'
    )
    for display in (
        'rviz_default_plugins/TF',
        'rviz_default_plugins/RobotModel',
        'rviz_default_plugins/LaserScan',
        'rviz_default_plugins/Map',
        'rviz_default_plugins/Odometry',
        'rviz_default_plugins/Pose',
        'rviz_default_plugins/Path',
        'nav2_rviz_plugins/ParticleCloud',
    ):
        assert display in text


def test_synthetic_fixture_has_no_motion_output():
    """The synthetic fixture may publish sensors, never a velocity command."""
    text = (VALIDATION / 'scripts/synthetic_mapping_fixture.py').read_text(
        encoding='utf-8'
    )
    ast.parse(text)
    assert 'Twist' not in text
    assert '/cmd_vel' not in text
    assert "'/scan'" in text
    assert "'/wheel/odom'" in text


def test_graph_inspector_enforces_isolation_and_no_speed_publishers():
    """Live diagnostics must fail closed and enumerate speed endpoints."""
    text = (VALIDATION / 'scripts/check_mapping_graph.py').read_text(
        encoding='utf-8'
    )
    ast.parse(text)
    assert "os.environ.get('ROS_DOMAIN_ID'" in text
    assert "os.environ.get('ROS_LOCALHOST_ONLY') == '1'" in text
    for topic in ('/cmd_vel', '/cmd_vel_final', '/cmd_vel_real_test'):
        assert topic in text
