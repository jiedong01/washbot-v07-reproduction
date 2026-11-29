from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
MAPPING_ROOT = PACKAGE_ROOT.parent / "washbot_mapping"


def test_protocol5_ekf_uses_trust_scheduled_imu_topic():
    config = (
        MAPPING_ROOT / "config" / "ekf_localization_imu.yaml"
    ).read_text(encoding="utf-8")
    active_config = "\n".join(
        line.split("#", maxsplit=1)[0] for line in config.splitlines()
    )
    assert "imu0: /imu/data_ekf" in active_config
    assert "odom0: /wheel/odom_ekf" in active_config
    assert "/imu/gyro" not in active_config
    assert "imu1:" not in active_config


def test_bringup_has_no_legacy_mcu_imu_publisher_entrypoint():
    files = [PACKAGE_ROOT / "setup.py"]
    files.extend((PACKAGE_ROOT / "launch").glob("*.launch.py"))
    combined = "\n".join(file.read_text(encoding="utf-8") for file in files)
    assert "mcu_imu_bridge" not in combined
    assert not (
        PACKAGE_ROOT / "washbot_bringup" / "mcu_imu_bridge.py"
    ).exists()


def test_navigation_tf_owns_single_protocol5_imu_frame():
    urdf = (
        PACKAGE_ROOT.parent
        / "washbot_description"
        / "urdf"
        / "washbot_navigation.urdf.xacro"
    ).read_text(encoding="utf-8")

    assert '<link name="imu_link"/>' in urdf
    assert '<child link="imu_link"/>' in urdf
    assert '<link name="gyro_link"/>' not in urdf


def test_odom_trust_lives_in_washbot_mapping():
    path = MAPPING_ROOT / "config" / "odom_trust_scheduler.yaml"
    text = path.read_text(encoding="utf-8")
    assert "wheel_odom_ekf_topic: /wheel/odom_ekf" in text
    assert "imu_ekf_topic: /imu/data_ekf" in text
    assert "imu_steady_scale" in text
    assert (MAPPING_ROOT / "washbot_mapping" / "odom_trust_scheduler.py").is_file()
    mapping_launch = (
        PACKAGE_ROOT / "launch" / "washbot_mapping.launch.py"
    ).read_text(encoding="utf-8")
    assert "package='washbot_mapping'" in mapping_launch
    assert "odom_trust_scheduler" in mapping_launch
