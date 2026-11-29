from pathlib import Path


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
NODE_SOURCE = PACKAGE_ROOT / "src" / "base_driver_node.cpp"


def test_protocol5_mode_and_camera_commands_use_the_codec():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    assert "protocol5::encode_mode_command" in source
    assert "protocol5::encode_camera_command" in source
    assert "Protocol5ModeState" in source
    assert "MessageType::ModeCommand" in source
    assert "MessageType::CameraCommand" in source


def test_protocol5_creates_exactly_two_single_source_inertial_publishers():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    assert source.count("create_publisher<sensor_msgs::msg::Imu>") == 2
    assert "imu_pub_" in source
    assert "imu_raw_pub_" in source
    assert "gyro_pub_" not in source


def test_protocol5_interfaces_and_decoder_are_profile_gated():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    assert "if (washbot::protocol5_interfaces_enabled(profile_))" in source
    assert "create_publisher<washbot_msgs::msg::DeviceInfo>" in source
    assert "create_publisher<washbot_msgs::msg::SystemState>" in source
    assert "create_subscription<std_msgs::msg::UInt8>" in source
    assert "washbot::protocol5::decode_datagram(data, frame)" in source
    assert "washbot::protocol4::decode_datagram(data, frame)" in source


def test_inertial_parameters_are_declared_without_data_path():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    for parameter in (
        "imu_topic",
        "imu_raw_topic",
        "imu_frame",
        "imu_orientation_covariance",
        "imu_angular_velocity_covariance",
        "imu_linear_acceleration_covariance",
        "imu_stale_threshold_ms",
        "device_info_timeout_ms",
        "system_state_timeout_ms",
        "mode_command_resend_ms",
    ):
        assert f'"{parameter}"' in source


def test_protocol5_runtime_is_profile_gated_from_protocol44():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    assert "Protocol5RuntimeController" in source
    assert "Protocol44SessionController" in source
    assert (
        "profile_.kind == "
        "washbot::ProtocolProfileKind::AdvancedProtocol5"
    ) in source
    assert "apply_protocol5_transition" in source
    assert "apply_protocol44_transition" in source


def test_protocol5_bad_frames_are_counted_without_session_reset():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    assert "record_protocol5_discard" in source
    assert "Protocol5DiscardedFrameReason::Crc" in source
    assert "Protocol5DiscardedFrameReason::Length" in source
    assert "Protocol5DiscardedFrameReason::UnknownType" in source
    assert "(!protocol5 && (state.control_mode > 3U || state.safety_state > 6U ||" in source


def test_protocol5_runtime_implements_mode_and_inertial_data_paths():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    assert "on_mode_change()" in source
    assert "send_protocol5_commands(now)" in source
    assert "protocol5::decode_imu_state" in source
    assert "protocol5::decode_gyro_state" not in source
    assert "Protocol5InertialBridge" in source
    assert "deferred_inertial_frames" not in source


def test_single_imu_state_drives_both_ros_imu_topics():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    imu_handler = source.split("void handle_imu_state", maxsplit=1)[1].split(
        "bool accept_sequence", maxsplit=1
    )[0]
    assert "imu_raw_pub_->publish" in imu_handler
    assert "imu_pub_->publish" in imu_handler
    assert "make_protocol5_imu_raw_message" in imu_handler
    assert "make_protocol5_imu_message" in imu_handler
    assert "handle_gyro_state" not in source


def test_protocol5_device_info_admission_gate_is_enforced():
    source = NODE_SOURCE.read_text(encoding="utf-8")
    for marker in (
        "protocol5_device_info_admitted",
        "protocol5_device_info_has_capability",
        "protocol5_revoke_device_info",
        "update_protocol5_admission",
        "DEVICE_INFO timeout",
        "device_info_required_capability_mask",
        "device_info_required_firmware_major",
        "device_info_required_hardware_revision",
    ):
        assert marker in source
    assert "replacing control mode" in source
    assert "only STOP is permitted" in source
