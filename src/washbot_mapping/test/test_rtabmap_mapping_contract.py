# Copyright 2026 WashBot Project Contributors

from pathlib import Path

_PACKAGE_ROOT = Path(__file__).resolve().parents[1]
_MAPPING_YAML = _PACKAGE_ROOT / 'config' / 'rtabmap_mapping.yaml'
_MAPPING_LAUNCH = _PACKAGE_ROOT / 'launch' / 'rtabmap_mapping.launch.py'
_EXPORT_SCRIPT = _PACKAGE_ROOT / 'tools' / 'export_rtabmap_cloud.sh'


def test_rtabmap_mapping_files_exist():
    assert _MAPPING_YAML.is_file()
    assert _MAPPING_LAUNCH.is_file()
    assert _EXPORT_SCRIPT.is_file()


def test_rtabmap_mapping_yaml_is_real_robot_scan_plus_rgbd():
    text = _MAPPING_YAML.read_text(encoding='utf-8')
    assert 'frame_id: base_footprint' in text
    assert 'subscribe_rgb: true' in text
    assert 'subscribe_depth: true' in text
    assert 'subscribe_scan: true' in text
    assert 'subscribe_scan_cloud: false' in text
    assert 'Grid/Sensor: "0"' in text
    assert 'Reg/Strategy: "1"' in text
    assert 'publish_tf:' not in text
    launch_text = _MAPPING_LAUNCH.read_text(encoding='utf-8')
    assert '/washbot/camera/color/image_raw' in launch_text
    assert 'washbot_sight' in launch_text
    assert 'rtabmap_slam' in launch_text
    assert 'rtabmap_mapping.yaml' in launch_text
    assert 'parameters=[params]' in launch_text
    assert 'OpaqueFunction' in launch_text


def test_export_script_filters_depth_edge_bleeding():
    text = _EXPORT_SCRIPT.read_text(encoding='utf-8')
    assert '--edge_bleeding_error' in text
    assert '--noise_radius' in text
    assert '--noise_k' in text
    assert '--cloud' in text
