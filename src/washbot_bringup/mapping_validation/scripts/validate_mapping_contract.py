#!/usr/bin/env python3

"""Validate the committed Mapping/Localization ownership contract."""

import argparse
import json
from pathlib import Path
import sys

import yaml


def load_yaml(path, failures):
    """Load one YAML file and append a readable failure."""
    try:
        return yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        failures.append(f'{path}: {error}')
        return {}


def expect(failures, condition, message):
    """Record a failed invariant."""
    if not condition:
        failures.append(message)


def validate(workspace):
    """Validate current production candidates without starting ROS nodes."""
    failures = []
    source = workspace / 'src'
    bringup = source / 'washbot_bringup'
    validation = bringup / 'mapping_validation'

    ekf = load_yaml(bringup / 'config/ekf_localization.yaml', failures)
    mapping = load_yaml(
        bringup / 'config/slam_toolbox_mapping.yaml', failures
    )
    localization = load_yaml(
        bringup / 'config/slam_toolbox_localization.yaml', failures
    )
    base = load_yaml(
        source / 'washbot_base_driver/config/base_driver.yaml', failures
    )
    contract = load_yaml(
        validation / 'config/validation_contract.yaml', failures
    )

    ekf_p = ekf.get('ekf_filter_node', {}).get('ros__parameters', {})
    expect(failures, ekf_p.get('frequency') == 50.0, 'EKF frequency != 50')
    expect(failures, ekf_p.get('two_d_mode') is True, 'EKF is not 2D')
    expect(
        failures, ekf_p.get('publish_tf') is True,
        'EKF publish_tf != true',
    )
    expect(
        failures, ekf_p.get('world_frame') == 'odom',
        'EKF world_frame != odom',
    )
    expect(
        failures, ekf_p.get('base_link_frame') == 'base_footprint',
        'EKF base_link_frame != base_footprint',
    )
    expect(
        failures, ekf_p.get('odom0') == '/wheel/odom',
        'EKF odom0 mismatch',
    )
    odom_config = ekf_p.get('odom0_config', [])
    enabled = [index for index, value in enumerate(odom_config) if value]
    expect(
        failures, enabled == [6, 11],
        f'EKF fusion fields changed: {enabled}',
    )

    ekf_imu = load_yaml(
        source / 'washbot_mapping/config/ekf_localization_imu.yaml', failures
    )
    ekf_imu_p = ekf_imu.get('ekf_filter_node', {}).get('ros__parameters', {})
    expect(
        failures, ekf_imu_p.get('odom0') == '/wheel/odom_ekf',
        'IMU EKF odom0 mismatch',
    )
    expect(
        failures, ekf_imu_p.get('imu0') == '/imu/data_ekf',
        'IMU EKF imu0 mismatch',
    )
    trust = load_yaml(
        source / 'washbot_mapping/config/odom_trust_scheduler.yaml', failures
    )
    trust_p = trust.get('odom_trust_scheduler', {}).get('ros__parameters', {})
    expect(
        failures,
        trust_p.get('wheel_odom_topic') == '/wheel/odom',
        'trust scheduler must subscribe raw /wheel/odom',
    )
    expect(
        failures,
        trust_p.get('imu_topic') == '/imu/data',
        'trust scheduler must subscribe raw /imu/data',
    )
    expect(
        failures,
        trust_p.get('wheel_odom_ekf_topic') == '/wheel/odom_ekf',
        'trust scheduler wheel ekf topic',
    )
    expect(
        failures,
        trust_p.get('imu_ekf_topic') == '/imu/data_ekf',
        'trust scheduler imu ekf topic',
    )
    expect(
        failures,
        float(trust_p.get('imu_steady_scale', 0.0) or 0.0) > 1.0,
        'imu_steady_scale must inflate IMU in STEADY',
    )
    expect(
        failures,
        float(trust_p.get('odom_maneuver_angular_scale', 0.0) or 0.0) > 1.0,
        'odom_maneuver_angular_scale must inflate wheel wz in MANEUVER',
    )
    imu_enabled = [
        index for index, value in enumerate(ekf_imu_p.get('imu0_config', []))
        if value
    ]
    expect(
        failures, imu_enabled == [11],
        f'IMU EKF fusion fields changed: {imu_enabled}',
    )
    odom_imu_enabled = [
        index for index, value in enumerate(ekf_imu_p.get('odom0_config', []))
        if value
    ]
    expect(
        failures, odom_imu_enabled == [6, 11],
        f'IMU EKF wheel fusion fields changed: {odom_imu_enabled}',
    )

    for label, document, mode in (
        ('mapping', mapping, 'mapping'),
        ('localization', localization, 'localization'),
    ):
        params = document.get('slam_toolbox', {}).get('ros__parameters', {})
        expect(
            failures, params.get('mode') == mode,
            f'{label} mode mismatch',
        )
        expect(
            failures, params.get('map_frame') == 'map',
            f'{label} map frame',
        )
        expect(
            failures, params.get('odom_frame') == 'odom',
            f'{label} odom frame',
        )
        expect(
            failures, params.get('base_frame') == 'base_footprint',
            f'{label} base frame',
        )
        expect(
            failures, params.get('scan_topic') == '/scan',
            f'{label} scan topic',
        )

    base_p = base.get('base_driver_node', {}).get('ros__parameters', {})
    expect(
        failures, base_p.get('odom_topic') == '/wheel/odom',
        'base odom topic',
    )
    expect(
        failures, base_p.get('publish_tf') is False,
        'base must not publish TF',
    )

    urdf_path = (
        source
        / 'washbot_description/urdf/washbot_navigation.urdf.xacro'
    )
    try:
        urdf = urdf_path.read_text(encoding='utf-8')
    except OSError as error:
        failures.append(f'{urdf_path}: {error}')
        urdf = ''
    for required in (
        'parent link="base_footprint"', 'child link="base_link"',
        'base_link_height_above_ground" default="0.085"',
        'parent link="base_link"', 'child link="rplidar_link"',
        'xyz="0.0 0.1515 0.24665"', 'rpy="0.0 0.0 1.570796"',
        'oak_camera_yaw" default="1.570796"',
    ):
        expect(
            failures, required in urdf,
            f'URDF contract missing: {required}',
        )

    launch_dir = validation / 'launch'
    for launch_path in launch_dir.glob('*.launch.py'):
        text = launch_path.read_text(encoding='utf-8')
        expect(
            failures, 'washbot_base_driver' not in text,
            f'hardware in {launch_path}',
        )
        expect(
            failures, 'sllidar_ros2' not in text,
            f'C1 hardware in {launch_path}',
        )
        expect(
            failures, '/cmd_vel' not in text,
            f'velocity path in {launch_path}',
        )
    offline_mapping = (launch_dir / 'offline_mapping.launch.py').read_text(
        encoding='utf-8'
    )
    expect(
        failures, "executable='async_slam_toolbox_node'" in offline_mapping,
        'offline mapping does not start async SLAM Toolbox',
    )
    offline_localization = (
        launch_dir / 'offline_localization.launch.py'
    ).read_text(encoding='utf-8')
    expect(
        failures,
        "executable='localization_slam_toolbox_node'" in offline_localization,
        'offline localization does not start localization SLAM Toolbox',
    )
    expect(
        failures, "package='nav2_" not in offline_localization,
        'offline localization must not start Nav2 servers',
    )

    validation_data = contract.get('mapping_validation', {})
    safety = validation_data.get('safety', {})
    for key in ('real_hardware_launch', 'publish_twist', 'nav2_autostart'):
        expect(
            failures, safety.get(key) is False,
            f'safety.{key} must be false',
        )

    scan_contract = (
        validation_data.get('expected_topics', {}).get('scan', {})
    )
    expect(
        failures, scan_contract.get('name') == '/scan',
        'contract scan topic must be /scan',
    )
    expect(
        failures, scan_contract.get('frame') == 'rplidar_link',
        'contract scan frame must be rplidar_link',
    )
    fov_rad = float(scan_contract.get('fov_rad', 0.0) or 0.0)
    fov_tol = float(scan_contract.get('fov_tolerance_rad', 0.0) or 0.0)
    expect(
        failures, abs(fov_rad - 3.1416) < 0.01,
        'contract scan fov_rad must be ~pi (stitched 180°)',
    )
    expect(
        failures, fov_tol >= 0.1,
        'contract scan fov_tolerance_rad must allow stitch edges',
    )
    mapping_launch = (
        bringup / 'launch/washbot_mapping.launch.py'
    ).read_text(encoding='utf-8')
    expect(
        failures, 'sllidar_c1_arrow_fov.launch.py' in mapping_launch,
        'mapping launch must start arrow-FOV stitch path',
    )
    expect(
        failures, 'odom_trust_scheduler' in mapping_launch,
        'mapping launch must wire odom_trust_scheduler for P5',
    )
    expect(
        failures, "package='washbot_mapping'" in mapping_launch,
        'mapping launch must run odom_trust_scheduler from washbot_mapping',
    )
    expect(
        failures, 'enable_odom_trust' in mapping_launch,
        'mapping launch must expose enable_odom_trust',
    )
    navigation_launch = (
        bringup / 'launch/washbot_navigation.launch.py'
    ).read_text(encoding='utf-8')
    expect(
        failures, 'sllidar_c1_arrow_fov.launch.py' in navigation_launch,
        'navigation launch must start arrow-FOV stitch path',
    )
    expect(
        failures, 'odom_trust_scheduler' in navigation_launch,
        'navigation launch must wire odom_trust_scheduler for P5',
    )
    expect(
        failures, "package='washbot_mapping'" in navigation_launch,
        'navigation launch must run odom_trust_scheduler from washbot_mapping',
    )

    return {
        'status': 'PASS_STATIC' if not failures else 'FAIL',
        'workspace': str(workspace),
        'checks': {
            'ekf_owner_and_fields': enabled == [6, 11],
            'slam_frames': not any('frame' in item for item in failures),
            'base_driver_publish_tf_false': base_p.get('publish_tf') is False,
            'validation_has_no_hardware_or_velocity': not any(
                word in item for item in failures
                for word in ('hardware in', 'C1 hardware', 'velocity path')
            ),
        },
        'failures': failures,
    }


def parse_args():
    """Parse command-line arguments."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace', type=Path, required=True)
    return parser.parse_args()


def main():
    """Print the static contract report."""
    args = parse_args()
    report = validate(args.workspace.expanduser().resolve())
    print(json.dumps(report, ensure_ascii=False, indent=2, sort_keys=True))
    return 0 if report['status'] == 'PASS_STATIC' else 2


if __name__ == '__main__':
    sys.exit(main())
