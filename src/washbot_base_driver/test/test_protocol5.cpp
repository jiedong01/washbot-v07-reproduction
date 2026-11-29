#include "washbot_base_driver/protocol5.hpp"
#include "washbot_base_driver/protocol5_hardware_profile.hpp"
#include "washbot_base_driver/maintenance_transaction.hpp"
#include "washbot_base_driver/protocol_profile.hpp"

#include <gtest/gtest.h>

#include <array>
#include <chrono>
#include <string>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

TEST(Protocol5HardwareProfile, RequiresExplicitMatchingProfile)
{
  using namespace washbot::protocol5;
  EXPECT_EQ(validate_hardware_profile("full_product", 0x0B), 0x0BU);
  EXPECT_EQ(validate_hardware_profile("motion_only", 0x09), 0x09U);
  EXPECT_THROW(validate_hardware_profile("full_product", 0x09), std::invalid_argument);
  EXPECT_THROW(validate_hardware_profile("motion_only", 0x01), std::invalid_argument);
  EXPECT_THROW(validate_hardware_profile("motion_only", 0x0B), std::invalid_argument);
  EXPECT_THROW(validate_hardware_profile("typo", 0x09), std::invalid_argument);
  EXPECT_FALSE(hardware_profile_allows_mode("motion_only", RobotMode::AutoWork));
  EXPECT_TRUE(hardware_profile_allows_mode("motion_only", RobotMode::ManualNavigation));
  EXPECT_TRUE(hardware_profile_allows_mode("full_product", RobotMode::AutoWork));
}

namespace
{

using washbot::protocol4::DecodeError;
using washbot::protocol4::Frame;
using washbot::protocol4::MessageType;
using washbot::protocol5::PayloadDecodeError;

template<std::size_t Size>
std::vector<uint8_t> bytes(const std::array<uint8_t, Size> &value)
{
  return {value.begin(), value.end()};
}

constexpr std::array<uint8_t, 25U> kDeviceInfoGolden{{
  0xAA, 0x55, 0x01, 0x05, 0x34, 0x12, 0x0F, 0x00,
  0x05, 0x00, 0x01, 0x02, 0x03, 0x67, 0x45, 0x0F,
  0x00, 0x00, 0x00, 0xEF, 0xCD, 0xAB, 0x89, 0xA2, 0x68,
}};

constexpr std::array<uint8_t, 24U> kSystemStateGolden{{
  0xAA, 0x55, 0x01, 0x06, 0x45, 0x23, 0x0E, 0x00,
  0x22, 0x11, 0x44, 0x33, 0x88, 0x77, 0x66, 0x55,
  0x01, 0x02, 0x01, 0x02, 0xB2, 0xA1, 0x3A, 0x5D,
}};

constexpr std::array<uint8_t, 13U> kModeCommandGolden{{
  0xAA, 0x55, 0x01, 0x14, 0x56, 0x34, 0x03, 0x00,
  0x44, 0x33, 0x05, 0xD9, 0x97,
}};

constexpr std::array<uint8_t, 13U> kCameraCommandGolden{{
  0xAA, 0x55, 0x01, 0x16, 0x67, 0x45, 0x03, 0x00,
  0x44, 0x33, 0x02, 0x33, 0xAE,
}};

constexpr std::array<uint8_t, 54U> kImuStateGolden{{
  0xAA, 0x55, 0x01, 0x07, 0x78, 0x56, 0x2C, 0x00,
  0x04, 0x03, 0x02, 0x01, 0x64, 0x00, 0x00, 0x00,
  0xCE, 0xFF, 0xFF, 0xFF, 0xE8, 0x03, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x00, 0x4F, 0x26, 0x00, 0x00,
  0x0F, 0x03, 0xC4, 0x09, 0xE1, 0x4F,
}};

constexpr std::array<uint8_t, 35U> kUltrasonicStateGolden{{
  0xAA, 0x55, 0x01, 0x03, 0x89, 0x67, 0x19, 0x00,
  0x04, 0x03, 0x02, 0x01, 0xF4, 0x01, 0xBC, 0x02,
  0xBC, 0x02, 0xF4, 0x01, 0x0F, 0x06, 0x00, 0x00,
  0x00, 0x00, 0x00, 0x20, 0x03, 0x00, 0x00, 0xF4,
  0x01, 0xAE, 0xD3,
}};

Frame decode_protocol5_frame(const std::vector<uint8_t> &encoded)
{
  Frame frame;
  EXPECT_EQ(washbot::protocol5::decode_datagram(encoded, frame), DecodeError::None);
  return frame;
}

}  // namespace

TEST(Protocol5Profile, SelectsIndependentProductProfile)
{
  const auto protocol44 = washbot::protocol_profile_from_version("4.4");
  const auto protocol5 = washbot::protocol_profile_from_version("5.0");
  EXPECT_EQ(protocol44.kind, washbot::ProtocolProfileKind::AdvancedProtocol44);
  EXPECT_EQ(protocol5.kind, washbot::ProtocolProfileKind::AdvancedProtocol5);
  EXPECT_STREQ(protocol5.version, "5.0");
  EXPECT_TRUE(protocol5.requires_udp);
  EXPECT_TRUE(protocol5.requires_ultrasonic_readiness);
  EXPECT_TRUE(protocol5.enforce_state_sequence);
  EXPECT_FALSE(protocol5.requires_protocol41_invalid_odometry);
  EXPECT_TRUE(protocol5.enables_protocol42_odometry);
  EXPECT_EQ(protocol5.valid_ms_min, 50);
  EXPECT_EQ(protocol5.valid_ms_max, 300);
  EXPECT_EQ(protocol5.default_valid_ms, 100);
  EXPECT_DOUBLE_EQ(protocol5.default_command_send_rate_hz, 50.0);
  EXPECT_EQ(protocol5.default_command_timeout_ms, 100);
  EXPECT_EQ(washbot::protocol4::kVersion, 0x01U);
}

TEST(Protocol5Types, AddsValuesWithoutChangingGetParam)
{
  EXPECT_EQ(static_cast<uint8_t>(MessageType::DeviceInfo), 0x05U);
  EXPECT_EQ(static_cast<uint8_t>(MessageType::SystemState), 0x06U);
  EXPECT_EQ(static_cast<uint8_t>(MessageType::ImuState), 0x07U);
  EXPECT_EQ(static_cast<uint8_t>(MessageType::GetParam), 0x13U);
  EXPECT_EQ(static_cast<uint8_t>(MessageType::ModeCommand), 0x14U);
  EXPECT_EQ(static_cast<uint8_t>(MessageType::CameraCommand), 0x16U);
}

TEST(Protocol5Codec, DeviceInfoGoldenVector)
{
  washbot::protocol5::DeviceInfo info;
  info.firmware_major = 1U;
  info.firmware_minor = 2U;
  info.firmware_patch = 3U;
  info.hardware_revision = 0x4567U;
  info.capability_bits = 0x0000000FU;
  info.build_id = 0x89ABCDEFU;
  const auto encoded = washbot::protocol5::encode_device_info(0x1234U, info);
  EXPECT_EQ(encoded, bytes(kDeviceInfoGolden));
  EXPECT_EQ(encoded[2], 0x01U);

  const Frame frame = decode_protocol5_frame(bytes(kDeviceInfoGolden));
  washbot::protocol5::DeviceInfo decoded;
  ASSERT_EQ(
    washbot::protocol5::decode_device_info(frame, decoded),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded.protocol_profile_major, 5U);
  EXPECT_EQ(decoded.protocol_profile_minor, 0U);
  EXPECT_EQ(decoded.firmware_major, 1U);
  EXPECT_EQ(decoded.firmware_minor, 2U);
  EXPECT_EQ(decoded.firmware_patch, 3U);
  EXPECT_EQ(decoded.hardware_revision, 0x4567U);
  EXPECT_EQ(decoded.capability_bits, 0x0000000FU);
  EXPECT_EQ(decoded.build_id, 0x89ABCDEFU);
}

TEST(Protocol5Codec, ReusesEnvelopeVersionLengthAndCrcValidation)
{
  Frame frame;
  auto version_bad = bytes(kDeviceInfoGolden);
  version_bad[2] = 0x05U;
  EXPECT_EQ(
    washbot::protocol5::decode_datagram(version_bad, frame),
    DecodeError::UnsupportedVersion);

  auto length_bad = bytes(kDeviceInfoGolden);
  length_bad[6] = 0x0EU;
  EXPECT_EQ(
    washbot::protocol5::decode_datagram(length_bad, frame),
    DecodeError::LengthMismatch);

  auto crc_bad = bytes(kDeviceInfoGolden);
  crc_bad.back() ^= 0x01U;
  EXPECT_EQ(
    washbot::protocol5::decode_datagram(crc_bad, frame),
    DecodeError::CrcMismatch);
}

TEST(Protocol5Codec, SystemStateGoldenVector)
{
  washbot::protocol5::SystemState state;
  state.boot_id = 0x1122U;
  state.session_id_echo = 0x3344U;
  state.stamp_ms = 0x55667788U;
  state.mode = washbot::protocol5::RobotMode::ManualMapping;
  state.state = washbot::protocol5::TaskState::Running;
  state.camera_target = washbot::protocol5::CameraTarget::Level;
  state.camera_state = washbot::protocol5::CameraState::Ready;
  state.fault_code = 0xA1B2U;
  EXPECT_EQ(
    washbot::protocol5::encode_system_state(0x2345U, state),
    bytes(kSystemStateGolden));

  const Frame frame = decode_protocol5_frame(bytes(kSystemStateGolden));
  washbot::protocol5::SystemState decoded;
  ASSERT_EQ(
    washbot::protocol5::decode_system_state(frame, decoded),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded.boot_id, 0x1122U);
  EXPECT_EQ(decoded.session_id_echo, 0x3344U);
  EXPECT_EQ(decoded.stamp_ms, 0x55667788U);
  EXPECT_EQ(decoded.mode, washbot::protocol5::RobotMode::ManualMapping);
  EXPECT_EQ(decoded.state, washbot::protocol5::TaskState::Running);
  EXPECT_EQ(decoded.camera_target, washbot::protocol5::CameraTarget::Level);
  EXPECT_EQ(decoded.camera_state, washbot::protocol5::CameraState::Ready);
  EXPECT_EQ(decoded.fault_code, 0xA1B2U);
}

TEST(Protocol5Codec, DecodesFourChannelUltrasonicLayout)
{
  const Frame frame = decode_protocol5_frame(bytes(kUltrasonicStateGolden));
  washbot::protocol4::UltrasonicState state;
  ASSERT_EQ(
    washbot::protocol5::decode_ultrasonic_state(frame, state),
    PayloadDecodeError::None);
  EXPECT_EQ(state.frame_seq, 0x6789U);
  EXPECT_EQ(state.stamp_ms, 0x01020304U);
  EXPECT_EQ(state.distance_mm[0], 500U);
  EXPECT_EQ(state.distance_mm[1], 700U);
  EXPECT_EQ(state.distance_mm[2], 700U);
  EXPECT_EQ(state.distance_mm[3], 500U);
  EXPECT_EQ(state.valid_mask, 0x0FU);
  EXPECT_EQ(state.active_mask, 0x06U);
  EXPECT_EQ(state.forward_limit_mm_s, 800U);
  EXPECT_EQ(state.reverse_limit_mm_s, 0U);
  EXPECT_EQ(state.rotation_limit_mrad_s, 500U);
}

TEST(Protocol5Codec, RejectsLegacyLengthAndInvalidDistanceSemantics)
{
  washbot::protocol4::UltrasonicState state;
  Frame frame = decode_protocol5_frame(bytes(kUltrasonicStateGolden));
  frame.payload.resize(29U, 0xFFU);
  EXPECT_EQ(
    washbot::protocol5::decode_ultrasonic_state(frame, state),
    PayloadDecodeError::InvalidLength);

  frame = decode_protocol5_frame(bytes(kUltrasonicStateGolden));
  frame.payload[4] = 0xFFU;
  frame.payload[5] = 0xFFU;
  EXPECT_EQ(
    washbot::protocol5::decode_ultrasonic_state(frame, state),
    PayloadDecodeError::SemanticInvalid);

  frame = decode_protocol5_frame(bytes(kUltrasonicStateGolden));
  frame.payload[12] = 0x0DU;
  EXPECT_EQ(
    washbot::protocol5::decode_ultrasonic_state(frame, state),
    PayloadDecodeError::SemanticInvalid);

  frame = decode_protocol5_frame(bytes(kUltrasonicStateGolden));
  frame.payload[13] = 0x10U;
  ASSERT_EQ(
    washbot::protocol5::decode_ultrasonic_state(frame, state),
    PayloadDecodeError::None);
  EXPECT_EQ(state.active_mask, 0U);
  frame = decode_protocol5_frame(bytes(kUltrasonicStateGolden));
  frame.payload[18] = 7U;
  ASSERT_EQ(
    washbot::protocol5::decode_ultrasonic_state(frame, state),
    PayloadDecodeError::None);
  EXPECT_EQ(state.safety_state, 7U);
}

TEST(Protocol5UltrasonicGate, RequiresEveryInstalledP5Channel)
{
  EXPECT_TRUE(washbot::protocol5_ultrasonic_valid_mask_ready(0x0FU));
  for (uint8_t missing = 1U; missing < 16U; missing <<= 1U) {
    EXPECT_FALSE(washbot::protocol5_ultrasonic_valid_mask_ready(0x0FU ^ missing));
  }
}

TEST(Protocol5UltrasonicGate, LockedGeometryIncludesHardStopsAndCoveredReverse)
{
  const auto profile = washbot::protocol_profile_from_version("5.0");
  EXPECT_EQ(washbot::protocol5_command_sensor_mask(50, 0), 0x03U);
  EXPECT_EQ(washbot::protocol5_command_sensor_mask(-50, 0), 0x0CU);
  EXPECT_EQ(washbot::protocol5_command_sensor_mask(0, 100), 0x0FU);
  EXPECT_EQ(washbot::protocol5_command_sensor_mask(50, -100), 0x0FU);
  EXPECT_EQ(washbot::protocol5_command_sensor_mask(0, 0), 0U);
  EXPECT_FALSE(washbot::protocol5_command_blocked(profile, -50, 0, 0, 0, 0));
  EXPECT_TRUE(washbot::protocol5_command_blocked(profile, -50, 0, 8, 0, 0));
  EXPECT_TRUE(washbot::protocol5_command_blocked(profile, -50, 0, 0, 4, 0));
  EXPECT_TRUE(washbot::protocol5_command_blocked(profile, 50, 0, 0, 1, 0));
  EXPECT_TRUE(washbot::protocol5_command_blocked(profile, 0, 100, 0, 0, 8));
  EXPECT_TRUE(washbot::protocol5_command_blocked(profile, 0, -100, 0, 4, 0));
  EXPECT_FALSE(washbot::protocol5_command_blocked(profile, 50, 0, 8, 0, 0));
  EXPECT_FALSE(washbot::protocol5_command_blocked(profile, 0, 0, 15, 15, 15));
}

TEST(Protocol5UltrasonicGate, LimitsBothDirectionsAndRotationWithoutChangingCurvature)
{
  EXPECT_DOUBLE_EQ(washbot::protocol5_ultrasonic_limit_scale(.03, 0, 500, 0, 200), 1.0);
  EXPECT_DOUBLE_EQ(washbot::protocol5_ultrasonic_limit_scale(-.03, 0, 500, 0, 200), 0.0);
  EXPECT_DOUBLE_EQ(washbot::protocol5_ultrasonic_limit_scale(0, -.4, 500, 500, 200), .5);
  EXPECT_DOUBLE_EQ(washbot::protocol5_ultrasonic_limit_scale(.4, .4, 100, 500, 200), .25);
  EXPECT_DOUBLE_EQ(washbot::protocol5_ultrasonic_limit_scale(0, 0, 0, 0, 0), 1.0);
}

TEST(Protocol5Codec, ModeCommandGoldenVector)
{
  washbot::protocol5::ModeCommand command;
  command.session_id = 0x3344U;
  command.mode = washbot::protocol5::RobotMode::AutoWork;
  EXPECT_EQ(
    washbot::protocol5::encode_mode_command(0x3456U, command),
    bytes(kModeCommandGolden));

  const Frame frame = decode_protocol5_frame(bytes(kModeCommandGolden));
  washbot::protocol5::ModeCommand decoded;
  ASSERT_EQ(
    washbot::protocol5::decode_mode_command(frame, decoded),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded.session_id, 0x3344U);
  EXPECT_EQ(decoded.mode, washbot::protocol5::RobotMode::AutoWork);
}

TEST(Protocol5Codec, CameraCommandGoldenVector)
{
  washbot::protocol5::CameraCommand command;
  command.session_id = 0x3344U;
  command.target = washbot::protocol5::CameraTarget::Down;
  EXPECT_EQ(
    washbot::protocol5::encode_camera_command(0x4567U, command),
    bytes(kCameraCommandGolden));

  const Frame frame = decode_protocol5_frame(bytes(kCameraCommandGolden));
  washbot::protocol5::CameraCommand decoded;
  ASSERT_EQ(
    washbot::protocol5::decode_camera_command(frame, decoded),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded.session_id, 0x3344U);
  EXPECT_EQ(decoded.target, washbot::protocol5::CameraTarget::Down);
}

TEST(Protocol5Codec, ImuStateGoldenVector)
{
  washbot::protocol5::ImuState state;
  state.stamp_ms = 0x01020304U;
  state.roll = 100;
  state.pitch = -50;
  state.yaw = 1000;
  state.accel_z = 9807;
  state.status = 0x0FU;
  state.calib_state = washbot::protocol5::ImuCalibrationState::Calibrated;
  state.temperature_cdeg = 2500;
  EXPECT_EQ(
    washbot::protocol5::encode_imu_state(0x5678U, state),
    bytes(kImuStateGolden));

  const Frame frame = decode_protocol5_frame(bytes(kImuStateGolden));
  washbot::protocol5::ImuState decoded;
  ASSERT_EQ(
    washbot::protocol5::decode_imu_state(frame, decoded),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded.stamp_ms, 0x01020304U);
  EXPECT_EQ(decoded.roll, 100);
  EXPECT_EQ(decoded.pitch, -50);
  EXPECT_EQ(decoded.yaw, 1000);
  EXPECT_EQ(decoded.gyro_x, 0);
  EXPECT_EQ(decoded.gyro_y, 0);
  EXPECT_EQ(decoded.gyro_z, 0);
  EXPECT_EQ(decoded.accel_x, 0);
  EXPECT_EQ(decoded.accel_y, 0);
  EXPECT_EQ(decoded.accel_z, 9807);
  EXPECT_EQ(decoded.status, 0x0FU);
  EXPECT_EQ(
    decoded.calib_state,
    washbot::protocol5::ImuCalibrationState::Calibrated);
  EXPECT_EQ(decoded.temperature_cdeg, 2500);
}

TEST(Protocol5Codec, PreservesSignedFieldsAndUnknownReservedBits)
{
  washbot::protocol5::ImuState imu;
  imu.stamp_ms = 7U;
  imu.roll = -3142;
  imu.pitch = -1571;
  imu.yaw = -3142;
  imu.gyro_x = -1;
  imu.gyro_y = std::numeric_limits<int32_t>::min();
  imu.gyro_z = std::numeric_limits<int32_t>::max();
  imu.accel_x = -9807;
  imu.accel_y = -2;
  imu.accel_z = 3;
  imu.status = 0xE0U;
  imu.calib_state = washbot::protocol5::ImuCalibrationState::Unknown;
  imu.temperature_cdeg = std::numeric_limits<int16_t>::min();
  const Frame imu_frame = decode_protocol5_frame(
    washbot::protocol5::encode_imu_state(1U, imu));
  washbot::protocol5::ImuState decoded_imu;
  ASSERT_EQ(
    washbot::protocol5::decode_imu_state(imu_frame, decoded_imu),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded_imu.roll, imu.roll);
  EXPECT_EQ(decoded_imu.pitch, imu.pitch);
  EXPECT_EQ(decoded_imu.yaw, imu.yaw);
  EXPECT_EQ(decoded_imu.gyro_x, imu.gyro_x);
  EXPECT_EQ(decoded_imu.gyro_y, imu.gyro_y);
  EXPECT_EQ(decoded_imu.gyro_z, imu.gyro_z);
  EXPECT_EQ(decoded_imu.accel_x, imu.accel_x);
  EXPECT_EQ(decoded_imu.accel_y, imu.accel_y);
  EXPECT_EQ(decoded_imu.accel_z, imu.accel_z);
  EXPECT_EQ(decoded_imu.status, 0xE0U);
  EXPECT_EQ(decoded_imu.temperature_cdeg, std::numeric_limits<int16_t>::min());

  washbot::protocol5::DeviceInfo info;
  info.capability_bits = 0xFFFF'FFE0U;
  const Frame info_frame = decode_protocol5_frame(
    washbot::protocol5::encode_device_info(3U, info));
  washbot::protocol5::DeviceInfo decoded_info;
  ASSERT_EQ(
    washbot::protocol5::decode_device_info(info_frame, decoded_info),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded_info.capability_bits, 0xFFFF'FFE0U);
}

TEST(Protocol5Codec, ReportsLengthAndSemanticErrorsExplicitly)
{
  Frame frame;
  washbot::protocol5::DeviceInfo info;
  frame.type = MessageType::DeviceInfo;
  frame.payload.assign(washbot::protocol5::kDeviceInfoPayloadSize - 1U, 0U);
  EXPECT_EQ(
    washbot::protocol5::decode_device_info(frame, info),
    PayloadDecodeError::InvalidLength);
  frame.payload.assign(washbot::protocol5::kDeviceInfoPayloadSize, 0U);
  frame.payload[0] = 4U;
  EXPECT_EQ(
    washbot::protocol5::decode_device_info(frame, info),
    PayloadDecodeError::SemanticInvalid);

  washbot::protocol5::SystemState system_state;
  frame.type = MessageType::SystemState;
  frame.payload.assign(washbot::protocol5::kSystemStatePayloadSize - 1U, 0U);
  EXPECT_EQ(
    washbot::protocol5::decode_system_state(frame, system_state),
    PayloadDecodeError::InvalidLength);
  frame.payload.assign(washbot::protocol5::kSystemStatePayloadSize, 0U);
  EXPECT_EQ(
    washbot::protocol5::decode_system_state(frame, system_state),
    PayloadDecodeError::SemanticInvalid);
  frame.payload[0] = 1U;
  frame.payload[8] = 6U;
  frame.payload[9] = 7U;
  frame.payload[10] = 3U;
  frame.payload[11] = 5U;
  EXPECT_EQ(
    washbot::protocol5::decode_system_state(frame, system_state),
    PayloadDecodeError::None);
  EXPECT_EQ(static_cast<uint8_t>(system_state.mode), 6U);
  EXPECT_EQ(static_cast<uint8_t>(system_state.state), 7U);
  EXPECT_EQ(static_cast<uint8_t>(system_state.camera_target), 3U);
  EXPECT_EQ(static_cast<uint8_t>(system_state.camera_state), 5U);

  washbot::protocol5::ModeCommand mode;
  frame.type = MessageType::ModeCommand;
  frame.payload.assign(washbot::protocol5::kModeCommandPayloadSize - 1U, 0U);
  EXPECT_EQ(
    washbot::protocol5::decode_mode_command(frame, mode),
    PayloadDecodeError::InvalidLength);
  frame.payload = {0U, 0U, 0U};
  EXPECT_EQ(
    washbot::protocol5::decode_mode_command(frame, mode),
    PayloadDecodeError::SemanticInvalid);
  frame.payload = {1U, 0U, 6U};
  EXPECT_EQ(
    washbot::protocol5::decode_mode_command(frame, mode),
    PayloadDecodeError::SemanticInvalid);

  washbot::protocol5::CameraCommand camera;
  frame.type = MessageType::CameraCommand;
  frame.payload.assign(washbot::protocol5::kCameraCommandPayloadSize - 1U, 0U);
  EXPECT_EQ(
    washbot::protocol5::decode_camera_command(frame, camera),
    PayloadDecodeError::InvalidLength);
  frame.payload = {0U, 0U, 1U};
  EXPECT_EQ(
    washbot::protocol5::decode_camera_command(frame, camera),
    PayloadDecodeError::SemanticInvalid);
  frame.payload = {1U, 0U, 0U};
  EXPECT_EQ(
    washbot::protocol5::decode_camera_command(frame, camera),
    PayloadDecodeError::SemanticInvalid);
  frame.payload = {1U, 0U, 3U};
  EXPECT_EQ(
    washbot::protocol5::decode_camera_command(frame, camera),
    PayloadDecodeError::SemanticInvalid);

  washbot::protocol5::ImuState imu;
  frame.type = MessageType::ImuState;
  frame.payload.assign(washbot::protocol5::kImuStatePayloadSize - 1U, 0U);
  EXPECT_EQ(
    washbot::protocol5::decode_imu_state(frame, imu),
    PayloadDecodeError::InvalidLength);
  frame.payload.assign(washbot::protocol5::kImuStatePayloadSize, 0U);
  frame.payload[41] = 4U;
  EXPECT_EQ(
    washbot::protocol5::decode_imu_state(frame, imu),
    PayloadDecodeError::None);
  EXPECT_EQ(static_cast<uint8_t>(imu.calib_state), 4U);

  EXPECT_STREQ(
    washbot::protocol5::payload_decode_error_name(
      PayloadDecodeError::SemanticInvalid),
    "semantic_invalid");
}

TEST(Protocol5Codec, RejectsInvalidValuesDuringEncoding)
{
  washbot::protocol5::DeviceInfo info;
  info.protocol_profile_major = 4U;
  EXPECT_THROW(
    washbot::protocol5::encode_device_info(1U, info), std::invalid_argument);

  washbot::protocol5::SystemState state;
  EXPECT_THROW(
    washbot::protocol5::encode_system_state(1U, state), std::invalid_argument);
  state.boot_id = 1U;
  state.mode = static_cast<washbot::protocol5::RobotMode>(6U);
  EXPECT_THROW(
    washbot::protocol5::encode_system_state(1U, state), std::invalid_argument);

  washbot::protocol5::ModeCommand mode;
  EXPECT_THROW(
    washbot::protocol5::encode_mode_command(1U, mode), std::invalid_argument);
  mode.session_id = 1U;
  mode.mode = static_cast<washbot::protocol5::RobotMode>(6U);
  EXPECT_THROW(
    washbot::protocol5::encode_mode_command(1U, mode), std::invalid_argument);

  washbot::protocol5::CameraCommand camera;
  camera.session_id = 1U;
  EXPECT_THROW(
    washbot::protocol5::encode_camera_command(1U, camera), std::invalid_argument);
  camera.target = static_cast<washbot::protocol5::CameraTarget>(3U);
  EXPECT_THROW(
    washbot::protocol5::encode_camera_command(1U, camera), std::invalid_argument);
}

TEST(Protocol5Maintenance, AppliesProtocolSpecificParameterRanges)
{
  using ValueType = washbot::protocol4::ParameterValueType;
  std::string reason;

  EXPECT_EQ(washbot::find_parameter_rule(0x001BU), nullptr);
  EXPECT_NE(washbot::find_protocol5_parameter_rule(0x001BU), nullptr);
  EXPECT_TRUE(washbot::validate_protocol5_parameter_value(
      0x001AU, ValueType::UInt32, 0U, reason));
  EXPECT_TRUE(washbot::validate_protocol5_parameter_value(
      0x001AU, ValueType::UInt32, 5000U, reason));
  EXPECT_FALSE(washbot::validate_protocol5_parameter_value(
      0x001AU, ValueType::UInt32, 5001U, reason));
  EXPECT_TRUE(washbot::validate_protocol5_parameter_value(
      0x0023U, ValueType::UInt32, 20U, reason));
  EXPECT_TRUE(washbot::validate_protocol5_parameter_value(
      0x0023U, ValueType::UInt32, 1000U, reason));
  EXPECT_FALSE(washbot::validate_protocol5_parameter_value(
      0x0023U, ValueType::UInt32, 19U, reason));
  EXPECT_FALSE(washbot::validate_protocol5_parameter_value(
      0x0023U, ValueType::UInt32, 1001U, reason));
}

TEST(Protocol5Maintenance, ClearFaultCodecEnforcesMaskAndConfirmRules)
{
  constexpr uint16_t session_id = 0x3344U;
  constexpr uint16_t request_seq = 0x0203U;
  constexpr uint16_t confirm_code = static_cast<uint16_t>(
    0xA55AU ^ session_id ^ request_seq);
  const Frame clear_all_frame = decode_protocol5_frame(
    washbot::protocol5::encode_clear_fault(
      request_seq, session_id, {0xFFFFFFFFU, confirm_code}));
  washbot::protocol5::ClearFault decoded;
  EXPECT_EQ(
    washbot::protocol5::decode_clear_fault(clear_all_frame, decoded),
    PayloadDecodeError::None);
  EXPECT_EQ(decoded.fault_mask, 0xFFFFFFFFU);

  Frame invalid_frame;
  invalid_frame.type = MessageType::ClearFault;
  invalid_frame.seq = 1U;
  invalid_frame.payload = {0U, 0U, 0U, 0U, 0x1DU, 0x94U};
  EXPECT_EQ(
    washbot::protocol5::decode_clear_fault(invalid_frame, decoded),
    PayloadDecodeError::SemanticInvalid);
  invalid_frame.payload = {0U, 0x08U, 0U, 0U, 0x1DU, 0x94U};
  EXPECT_EQ(
    washbot::protocol5::decode_clear_fault(invalid_frame, decoded),
    PayloadDecodeError::SemanticInvalid);
  invalid_frame.payload = {1U, 0U, 0U, 0U, 0x5AU, 0xA5U};
  EXPECT_EQ(
    washbot::protocol5::decode_clear_fault(invalid_frame, decoded),
    PayloadDecodeError::SemanticInvalid);
}

TEST(Protocol5Maintenance, ClearAckCompletesAndDoesNotConsumeParameterId)
{
  constexpr uint16_t session_id = 0x3344U;
  washbot::MaintenanceManagerConfig config;
  config.protocol5 = true;
  config.protocol5_session_id = session_id;
  config.initial_request_seq = session_id;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.max_attempts = 1U;
  washbot::MaintenanceTransactionManager manager(config);

  washbot::MaintenanceRequest clear_request;
  clear_request.type = MessageType::ClearFault;
  clear_request.fault_mask = 1U;
  int clear_sends = 0;
  const auto clear_outcome = manager.execute(
    clear_request,
    [&manager, &clear_sends](const std::vector<uint8_t> &bytes) {
      ++clear_sends;
      const Frame request_frame = decode_protocol5_frame(bytes);
      EXPECT_EQ(request_frame.seq, 0x3345U);
      washbot::protocol5::ClearFault request;
      EXPECT_EQ(
        washbot::protocol5::decode_clear_fault(request_frame, request),
        PayloadDecodeError::None);
      EXPECT_EQ(request.confirm_code, 0xA55BU);
      washbot::protocol5::TransactionResponse response;
      response.request_type = static_cast<uint8_t>(MessageType::ClearFault);
      response.request_seq = request_frame.seq;
      response.context_id = session_id;
      EXPECT_TRUE(manager.handle_response(decode_protocol5_frame(
        washbot::protocol5::encode_transaction_response(
          0x0100U, MessageType::Ack, response))));
      return true;
    });
  EXPECT_TRUE(clear_outcome.success);
  EXPECT_FALSE(clear_outcome.has_report);
  EXPECT_EQ(clear_outcome.attempts, 1U);
  EXPECT_EQ(clear_sends, 1);

  washbot::MaintenanceRequest get_request;
  get_request.type = MessageType::GetParam;
  get_request.param_id = 0x001BU;
  const auto get_outcome = manager.execute(
    get_request,
    [&manager](const std::vector<uint8_t> &bytes) {
      const Frame request_frame = decode_protocol5_frame(bytes);
      washbot::protocol5::GetParam request;
      EXPECT_EQ(
        washbot::protocol5::decode_get_param(request_frame, request),
        PayloadDecodeError::None);
      EXPECT_EQ(request_frame.seq, 0x3345U);
      EXPECT_EQ(request.transaction_id, 1U);
      washbot::protocol5::ParamReport report;
      report.transaction_id = request.transaction_id;
      report.param_id = request.param_id;
      report.value_type = 1U;
      report.value_bits = 20U;
      EXPECT_TRUE(manager.handle_response(decode_protocol5_frame(
        washbot::protocol5::encode_param_report(0x0101U, report))));
      washbot::protocol5::TransactionResponse response;
      response.request_type = static_cast<uint8_t>(MessageType::GetParam);
      response.request_seq = request_frame.seq;
      response.context_id = request.transaction_id;
      response.detail = request.param_id;
      EXPECT_TRUE(manager.handle_response(decode_protocol5_frame(
        washbot::protocol5::encode_transaction_response(
          0x0102U, MessageType::Ack, response))));
      return true;
    });
  EXPECT_TRUE(get_outcome.success);
  EXPECT_TRUE(get_outcome.has_report);
  EXPECT_EQ(get_outcome.report.value_bits, 20U);
  EXPECT_EQ(get_outcome.transaction_id, clear_outcome.transaction_id);
}

TEST(Protocol5Maintenance, NackFailsImmediatelyWithoutRetry)
{
  washbot::MaintenanceManagerConfig config;
  config.protocol5 = true;
  config.protocol5_session_id = 0x3344U;
  config.initial_request_seq = 0x0301U;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.max_attempts = 6U;
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::GetParam;
  request.param_id = 0x001BU;
  int sends = 0;
  const auto outcome = manager.execute(
    request,
    [&manager, &sends](const std::vector<uint8_t> &bytes) {
      ++sends;
      const Frame request_frame = decode_protocol5_frame(bytes);
      washbot::protocol5::GetParam get_param;
      EXPECT_EQ(
        washbot::protocol5::decode_get_param(request_frame, get_param),
        PayloadDecodeError::None);
      washbot::protocol5::TransactionResponse response;
      response.request_type = static_cast<uint8_t>(MessageType::GetParam);
      response.result_code = washbot::protocol5::ResultCode::Busy;
      response.request_seq = request_frame.seq;
      response.context_id = get_param.transaction_id;
      response.detail = static_cast<uint16_t>(MessageType::GetParam);
      EXPECT_TRUE(manager.handle_response(decode_protocol5_frame(
        washbot::protocol5::encode_transaction_response(
          0x0200U, MessageType::Nack, response))));
      return true;
    });
  EXPECT_FALSE(outcome.success);
  EXPECT_EQ(outcome.attempts, 1U);
  EXPECT_EQ(sends, 1);
}

TEST(Protocol5Compatibility, KeepsProtocol4TypePolicyAndGetParam)
{
  Frame frame;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(bytes(kDeviceInfoGolden), frame),
    DecodeError::UnsupportedType);
  EXPECT_EQ(
    washbot::protocol5::decode_datagram(bytes(kDeviceInfoGolden), frame),
    DecodeError::None);
  EXPECT_THROW(
    washbot::protocol4::encode_frame(MessageType::DeviceInfo, 1U, {}),
    std::invalid_argument);

  const auto get_param = washbot::protocol4::encode_get_param(
    0x1234U, 0x1234U, 0x0011U);
  EXPECT_EQ(washbot::protocol4::decode_datagram(get_param, frame), DecodeError::None);
  EXPECT_EQ(frame.type, MessageType::GetParam);
  EXPECT_EQ(washbot::protocol5::decode_datagram(get_param, frame), DecodeError::None);

  const auto unknown = washbot::protocol4::encode_envelope(
    static_cast<MessageType>(0x66U), 1U, {});
  EXPECT_EQ(
    washbot::protocol5::decode_datagram(unknown, frame),
    DecodeError::UnsupportedType);
}

TEST(Protocol5Sequence, MaintainsIndependentSpacesPerNewType)
{
  washbot::TxSequenceRegistry tx(10U);
  washbot::RxSequenceRegistry rx;
  const std::array<MessageType, 5U> types{{
    MessageType::DeviceInfo,
    MessageType::SystemState,
    MessageType::ImuState,
    MessageType::ModeCommand,
    MessageType::CameraCommand,
  }};
  for (const MessageType type : types) {
    const uint8_t value = static_cast<uint8_t>(type);
    EXPECT_EQ(tx.next(value), 10U);
    EXPECT_EQ(tx.next(value), 11U);
    EXPECT_EQ(
      rx.accept(value, 100U),
      washbot::SequenceTracker::Result::Accepted);
    EXPECT_EQ(
      rx.accept(value, 100U),
      washbot::SequenceTracker::Result::Duplicate);
  }
}
