#include "washbot_base_driver/protocol5_ros.hpp"
#include "washbot_msgs/msg/ultrasonic_state.hpp"

#include <gtest/gtest.h>

#include <limits>
#include <optional>
#include <string>
#include <vector>

namespace
{

TEST(Protocol5RosSurface, InterfacesAreEnabledOnlyForProtocol5)
{
  for (const char *version : {"4.0", "4.1", "4.2", "4.3", "4.4"}) {
    EXPECT_FALSE(washbot::protocol5_interfaces_enabled(
        washbot::protocol_profile_from_version(version)));
  }
  EXPECT_TRUE(washbot::protocol5_interfaces_enabled(
      washbot::protocol_profile_from_version("5.0")));
}

TEST(Protocol5RosSurface, DeviceInfoConstantsMatchWireProtocol)
{
  using Message = washbot_msgs::msg::DeviceInfo;
  EXPECT_EQ(Message::FRAME_TYPE, 0x05U);
  EXPECT_EQ(Message::PAYLOAD_LENGTH, washbot::protocol5::kDeviceInfoPayloadSize);
  EXPECT_EQ(Message::CAPABILITY_ULTRASONIC, washbot::protocol5::kCapabilityUltrasonic);
  EXPECT_EQ(Message::CAPABILITY_CAMERA_SERVO, washbot::protocol5::kCapabilityCameraServo);
  EXPECT_EQ(
    Message::CAPABILITY_CAMERA_FEEDBACK,
    washbot::protocol5::kCapabilityCameraFeedback);
  EXPECT_EQ(Message::CAPABILITY_IMU_ON_MCU, washbot::protocol5::kCapabilityImuOnMcu);
}

TEST(Protocol5RosSurface, UltrasonicConstantMatchesCompatibilityWireLayout)
{
  using Message = washbot_msgs::msg::UltrasonicState;
  EXPECT_EQ(Message::FRAME_TYPE, 0x03U);
  EXPECT_EQ(
    Message::PAYLOAD_LENGTH,
    washbot::protocol5::kUltrasonicStatePayloadSize);
  EXPECT_EQ(Message::SENSOR_MASK_ALL, 0x0FU);
  EXPECT_EQ(Message::INVALID_DISTANCE, 0xFFFFU);
}

TEST(Protocol5RosSurface, DeviceInfoMappingPreservesEveryFieldAndFrameSequence)
{
  washbot::protocol5::DeviceInfo info;
  info.protocol_profile_major = 5U;
  info.protocol_profile_minor = 0U;
  info.firmware_major = 0x12U;
  info.firmware_minor = 0x34U;
  info.firmware_patch = 0x56U;
  info.hardware_revision = 0x789AU;
  info.capability_bits = 0x8000001FU;
  info.build_id = 0x89ABCDEFU;

  const auto message = washbot::make_device_info_message(0xFEDCU, info);
  EXPECT_EQ(message.frame_seq, 0xFEDCU);
  EXPECT_EQ(message.protocol_profile_major, info.protocol_profile_major);
  EXPECT_EQ(message.protocol_profile_minor, info.protocol_profile_minor);
  EXPECT_EQ(message.firmware_major, info.firmware_major);
  EXPECT_EQ(message.firmware_minor, info.firmware_minor);
  EXPECT_EQ(message.firmware_patch, info.firmware_patch);
  EXPECT_EQ(message.hardware_revision, info.hardware_revision);
  EXPECT_EQ(message.capability_bits, info.capability_bits);
  EXPECT_EQ(message.build_id, info.build_id);
}

TEST(Protocol5RosSurface, SystemStateConstantsMatchWireProtocol)
{
  using Message = washbot_msgs::msg::SystemState;
  EXPECT_EQ(Message::FRAME_TYPE, 0x06U);
  EXPECT_EQ(Message::PAYLOAD_LENGTH, washbot::protocol5::kSystemStatePayloadSize);
  EXPECT_EQ(Message::ROBOT_MODE_IDLE, 0x00U);
  EXPECT_EQ(Message::ROBOT_MODE_MANUAL_MAPPING, 0x01U);
  EXPECT_EQ(Message::ROBOT_MODE_MANUAL_NAVIGATION, 0x02U);
  EXPECT_EQ(Message::ROBOT_MODE_AUTO_MAPPING, 0x03U);
  EXPECT_EQ(Message::ROBOT_MODE_AUTO_NAVIGATION, 0x04U);
  EXPECT_EQ(Message::ROBOT_MODE_AUTO_WORK, 0x05U);
  EXPECT_EQ(
    Message::ROBOT_MODE_AUTO_WORK,
    static_cast<uint8_t>(washbot::protocol5::RobotMode::AutoWork));
  EXPECT_EQ(Message::TASK_STATE_IDLE, 0x00U);
  EXPECT_EQ(Message::TASK_STATE_STARTING, 0x01U);
  EXPECT_EQ(Message::TASK_STATE_RUNNING, 0x02U);
  EXPECT_EQ(Message::TASK_STATE_PAUSED, 0x03U);
  EXPECT_EQ(Message::TASK_STATE_ERROR, 0x04U);
  EXPECT_EQ(Message::TASK_STATE_NOT_IMPLEMENTED, 0x05U);
  EXPECT_EQ(
    Message::TASK_STATE_NOT_IMPLEMENTED,
    static_cast<uint8_t>(washbot::protocol5::TaskState::NotImplemented));
  EXPECT_EQ(Message::CAMERA_TARGET_UNKNOWN, 0x00U);
  EXPECT_EQ(Message::CAMERA_TARGET_LEVEL, 0x01U);
  EXPECT_EQ(Message::CAMERA_TARGET_DOWN, 0x02U);
  EXPECT_EQ(
    Message::CAMERA_TARGET_DOWN,
    static_cast<uint8_t>(washbot::protocol5::CameraTarget::Down));
  EXPECT_EQ(Message::CAMERA_STATE_UNKNOWN, 0x00U);
  EXPECT_EQ(Message::CAMERA_STATE_MOVING, 0x01U);
  EXPECT_EQ(Message::CAMERA_STATE_READY, 0x02U);
  EXPECT_EQ(Message::CAMERA_STATE_FAULT, 0x03U);
  EXPECT_EQ(Message::CAMERA_STATE_ACCEPTED_UNVERIFIED, 0x04U);
  EXPECT_EQ(
    Message::CAMERA_STATE_ACCEPTED_UNVERIFIED,
    static_cast<uint8_t>(washbot::protocol5::CameraState::AcceptedUnverified));
}

TEST(Protocol5RosSurface, SystemStateMappingPreservesEveryFieldAndFrameSequence)
{
  washbot::protocol5::SystemState state;
  state.boot_id = 0x1234U;
  state.session_id_echo = 0x5678U;
  state.stamp_ms = 0x89ABCDEFU;
  state.mode = washbot::protocol5::RobotMode::AutoWork;
  state.state = washbot::protocol5::TaskState::Paused;
  state.camera_target = washbot::protocol5::CameraTarget::Down;
  state.camera_state = washbot::protocol5::CameraState::AcceptedUnverified;
  state.fault_code = 0xBEEFU;

  const auto message = washbot::make_system_state_message(0xFEDCU, state);
  EXPECT_EQ(message.frame_seq, 0xFEDCU);
  EXPECT_EQ(message.boot_id, state.boot_id);
  EXPECT_EQ(message.session_id_echo, state.session_id_echo);
  EXPECT_EQ(message.stamp_ms, state.stamp_ms);
  EXPECT_EQ(message.mode, static_cast<uint8_t>(state.mode));
  EXPECT_EQ(message.state, static_cast<uint8_t>(state.state));
  EXPECT_EQ(message.camera_target, static_cast<uint8_t>(state.camera_target));
  EXPECT_EQ(message.camera_state, static_cast<uint8_t>(state.camera_state));
  EXPECT_EQ(message.fault_code, state.fault_code);
}

TEST(Protocol5RosSurface, ModeRequestsAcceptOnlyDefinedRobotModes)
{
  washbot::Protocol5CommandRequestStore requests;
  for (uint8_t value = 0U; value <= 5U; ++value) {
    EXPECT_TRUE(requests.accept_mode(value));
    ASSERT_TRUE(requests.latest_mode().has_value());
    EXPECT_EQ(static_cast<uint8_t>(*requests.latest_mode()), value);
  }
  EXPECT_FALSE(requests.accept_mode(6U));
  EXPECT_FALSE(requests.accept_mode(0xFFU));
  ASSERT_TRUE(requests.latest_mode().has_value());
  EXPECT_EQ(*requests.latest_mode(), washbot::protocol5::RobotMode::AutoWork);
}

TEST(Protocol5RosSurface, CameraRequestsRejectUnknownAndUndefinedTargets)
{
  washbot::Protocol5CommandRequestStore requests;
  EXPECT_FALSE(requests.accept_camera_target(0U));
  EXPECT_FALSE(requests.latest_camera_target().has_value());
  EXPECT_TRUE(requests.accept_camera_target(1U));
  EXPECT_EQ(*requests.latest_camera_target(), washbot::protocol5::CameraTarget::Level);
  EXPECT_TRUE(requests.accept_camera_target(2U));
  EXPECT_EQ(*requests.latest_camera_target(), washbot::protocol5::CameraTarget::Down);
  EXPECT_FALSE(requests.accept_camera_target(3U));
  EXPECT_FALSE(requests.accept_camera_target(0xFFU));
  EXPECT_EQ(*requests.latest_camera_target(), washbot::protocol5::CameraTarget::Down);
}

TEST(Protocol5RosSurface, CommandRequestsDoNotAdvanceWireSequences)
{
  washbot::TxSequenceRegistry sequences(42U);
  washbot::Protocol5CommandRequestStore requests;
  ASSERT_TRUE(requests.accept_mode(1U));
  ASSERT_TRUE(requests.accept_camera_target(2U));
  EXPECT_EQ(
    sequences.peek_next(static_cast<uint8_t>(washbot::protocol4::MessageType::ModeCommand)),
    42U);
  EXPECT_EQ(
    sequences.peek_next(static_cast<uint8_t>(washbot::protocol4::MessageType::CameraCommand)),
    42U);
}

TEST(Protocol5RosSurface, InertialDefaultsAndCovarianceValidationAreExplicit)
{
  EXPECT_STREQ(washbot::kDefaultImuTopic, "/imu/data");
  EXPECT_STREQ(washbot::kDefaultImuRawTopic, "/imu/data_raw");
  EXPECT_STREQ(washbot::kDefaultImuFrame, "base_link");
  EXPECT_EQ(washbot::kDefaultImuStaleThresholdMs, 200);
  EXPECT_TRUE(washbot::valid_imu_covariance(washbot::default_imu_covariance()));
  EXPECT_FALSE(washbot::valid_imu_covariance(std::vector<double>(8U, 0.0)));
  auto non_finite = washbot::default_imu_covariance();
  non_finite[4] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(washbot::valid_imu_covariance(non_finite));
}

TEST(Protocol5RosSurface, SingleImuMessageMapsEveryAvailableField)
{
  washbot::Protocol5ImuSample sample;
  sample.roll_rad = 0.0;
  sample.pitch_rad = 0.0;
  sample.yaw_rad = 1.5707963267948966;
  sample.tilt_valid = true;
  sample.yaw_valid = true;
  sample.angular_velocity_x_rad_s = -1.0;
  sample.angular_velocity_y_rad_s = 0.25;
  sample.angular_velocity_z_rad_s = 2.0;
  sample.angular_velocity_valid = true;
  sample.acceleration_x_m_s2 = 1.25;
  sample.acceleration_valid = true;
  builtin_interfaces::msg::Time stamp;
  stamp.sec = 12;
  stamp.nanosec = 34U;
  const std::vector<double> orientation_covariance(9U, 1.0);
  const std::vector<double> angular_covariance(9U, 3.0);
  const std::vector<double> acceleration_covariance(9U, 2.0);

  const auto message = washbot::make_protocol5_imu_message(
    sample, stamp, "configured_imu",
    orientation_covariance, angular_covariance, acceleration_covariance);
  EXPECT_EQ(message.header.stamp.sec, 12);
  EXPECT_EQ(message.header.stamp.nanosec, 34U);
  EXPECT_EQ(message.header.frame_id, "configured_imu");
  EXPECT_NEAR(message.orientation.w, 0.7071067811865476, 1.0e-12);
  EXPECT_NEAR(message.orientation.x, 0.0, 1.0e-12);
  EXPECT_NEAR(message.orientation.y, 0.0, 1.0e-12);
  EXPECT_NEAR(message.orientation.z, 0.7071067811865476, 1.0e-12);
  EXPECT_DOUBLE_EQ(message.orientation_covariance[0], 1.0);
  EXPECT_DOUBLE_EQ(message.angular_velocity.x, -1.0);
  EXPECT_DOUBLE_EQ(message.angular_velocity.y, 0.25);
  EXPECT_DOUBLE_EQ(message.angular_velocity.z, 2.0);
  EXPECT_DOUBLE_EQ(message.angular_velocity_covariance[0], 3.0);
  EXPECT_DOUBLE_EQ(message.linear_acceleration_covariance[0], 2.0);
  EXPECT_DOUBLE_EQ(message.linear_acceleration.x, 1.25);

  const auto raw = washbot::make_protocol5_imu_raw_message(
    sample, stamp, "configured_imu",
    angular_covariance, acceleration_covariance);
  EXPECT_DOUBLE_EQ(raw.orientation_covariance[0], -1.0);
  EXPECT_DOUBLE_EQ(raw.angular_velocity.z, 2.0);
  EXPECT_DOUBLE_EQ(raw.linear_acceleration.x, 1.25);
}

TEST(Protocol5RosSurface, OrientationRequiresTiltAndYaw)
{
  washbot::Protocol5ImuSample sample;
  sample.yaw_rad = 1.0;
  sample.yaw_valid = true;
  sample.tilt_valid = false;
  const auto message = washbot::make_protocol5_imu_message(
    sample, builtin_interfaces::msg::Time{}, "imu_link",
    std::vector<double>(9U, 1.0), std::vector<double>(9U, 2.0),
    std::vector<double>(9U, 3.0));
  EXPECT_DOUBLE_EQ(message.orientation_covariance[0], -1.0);
}

TEST(Protocol5RosSurface, InvalidFieldsUseUnavailableCovariance)
{
  washbot::Protocol5ImuSample sample;
  const auto message = washbot::make_protocol5_imu_message(
    sample, builtin_interfaces::msg::Time{}, "imu_link",
    std::vector<double>(9U, 1.0), std::vector<double>(9U, 2.0),
    std::vector<double>(9U, 3.0));
  EXPECT_DOUBLE_EQ(message.orientation_covariance[0], -1.0);
  EXPECT_DOUBLE_EQ(message.angular_velocity_covariance[0], -1.0);
  EXPECT_DOUBLE_EQ(message.linear_acceleration_covariance[0], -1.0);
}

}  // namespace
