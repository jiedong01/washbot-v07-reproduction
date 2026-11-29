#pragma once

#include "washbot_base_driver/protocol4.hpp"
#include <cstddef>
#include <cstdint>
#include <vector>

namespace washbot::protocol5
{

constexpr std::size_t kDeviceInfoPayloadSize = 15U;
constexpr std::size_t kSystemStatePayloadSize = 14U;
constexpr std::size_t kUltrasonicStatePayloadSize = 25U;
constexpr std::size_t kImuStatePayloadSize = 44U;
constexpr std::size_t kModeCommandPayloadSize = 3U;
constexpr std::size_t kCameraCommandPayloadSize = 3U;
constexpr std::size_t kSetParamPayloadSize = 10U;
constexpr std::size_t kGetParamPayloadSize = 4U;
constexpr std::size_t kClearFaultPayloadSize = 6U;
constexpr std::size_t kParamReportPayloadSize = 10U;
constexpr std::size_t kTransactionResponsePayloadSize = 8U;

enum class RobotMode : uint8_t
{
  Idle = 0x00,
  ManualMapping = 0x01,
  ManualNavigation = 0x02,
  AutoMapping = 0x03,
  AutoNavigation = 0x04,
  AutoWork = 0x05,
};

enum class TaskState : uint8_t
{
  Idle = 0x00,
  Starting = 0x01,
  Running = 0x02,
  Paused = 0x03,
  Error = 0x04,
  NotImplemented = 0x05,
};

enum class CameraTarget : uint8_t
{
  Unknown = 0x00,
  Level = 0x01,
  Down = 0x02,
};

enum class CameraState : uint8_t
{
  Unknown = 0x00,
  Moving = 0x01,
  Ready = 0x02,
  Fault = 0x03,
  AcceptedUnverified = 0x04,
};

enum class ImuCalibrationState : uint8_t
{
  Unknown = 0x00,
  Uncalibrated = 0x01,
  Calibrating = 0x02,
  Calibrated = 0x03,
};

enum class ResultCode : uint8_t
{
  Accepted = 0x00, InvalidLength = 0x01, InvalidValue = 0x02,
  SessionRequired = 0x03, SessionMismatch = 0x04, StaleSequence = 0x05,
  InvalidState = 0x06, UnsupportedCapability = 0x07, Busy = 0x08,
  ParamRange = 0x09, PersistFailed = 0x0A, FaultActive = 0x0B,
  UnsupportedType = 0x0C, InternalError = 0x0D, SeqConflict = 0x0E,
  UnsupportedVersion = 0x0F,
};
struct TransactionResponse
{
  uint8_t request_type{0U};
  ResultCode result_code{ResultCode::Accepted};
  uint16_t request_seq{0U};
  uint16_t context_id{0U};
  uint16_t detail{0U};
};
struct ParamReport
{
  uint16_t transaction_id{0U};
  uint16_t param_id{0U};
  uint8_t value_type{0U};
  uint8_t flags{0U};
  uint32_t value_bits{0U};
};
struct SetParam
{
  uint16_t transaction_id{0U};
  uint16_t param_id{0U};
  uint8_t value_type{1U};
  uint8_t persist{0U};
  uint32_t value_bits{0U};
};
struct GetParam
{
  uint16_t transaction_id{0U};
  uint16_t param_id{0U};
};
struct ClearFault
{
  uint32_t fault_mask{0U};
  uint16_t confirm_code{0U};
};
constexpr uint32_t kCapabilityUltrasonic = uint32_t{1} << 0U;
constexpr uint32_t kCapabilityCameraServo = uint32_t{1} << 1U;
constexpr uint32_t kCapabilityCameraFeedback = uint32_t{1} << 2U;
constexpr uint32_t kCapabilityImuOnMcu = uint32_t{1} << 3U;
constexpr uint32_t kCapabilitySprayActuator = uint32_t{1} << 4U;
constexpr uint32_t kCapabilityAbsoluteHeading = uint32_t{1} << 5U;
constexpr uint32_t kRequiredCapabilityMask = kCapabilityUltrasonic | kCapabilityCameraServo | kCapabilityImuOnMcu;

constexpr uint8_t kImuStatusAccelValid = uint8_t{1} << 0U;
constexpr uint8_t kImuStatusGyroValid = uint8_t{1} << 1U;
constexpr uint8_t kImuStatusTiltValid = uint8_t{1} << 2U;
constexpr uint8_t kImuStatusYawValid = uint8_t{1} << 3U;
constexpr uint8_t kImuStatusSaturated = uint8_t{1} << 4U;
constexpr uint8_t kImuStatusSensorFault = uint8_t{1} << 5U;

// Protocol 5 CMD_VEL uses an absolute IMU-referenced heading, not angular rate.
struct HeadingCommand
{
  uint16_t session_id{0U};
  int16_t vx_mm_s{0};
  int16_t heading_mrad{0};
  uint16_t valid_ms{100U};
  protocol4::ControlMode mode{protocol4::ControlMode::Stop};
  uint8_t flags{protocol4::kFlagCommandValid};
};

struct DeviceInfo
{
  uint8_t protocol_profile_major{5U};
  uint8_t protocol_profile_minor{0U};
  uint8_t firmware_major{0U};
  uint8_t firmware_minor{0U};
  uint8_t firmware_patch{0U};
  uint16_t hardware_revision{0U};
  uint32_t capability_bits{0U};
  uint32_t build_id{0U};
};

inline bool has_absolute_heading_capability(const DeviceInfo &info) noexcept
{
  return (info.capability_bits & kCapabilityAbsoluteHeading) != 0U;
}

struct SystemState
{
  uint16_t boot_id{0U};
  uint16_t session_id_echo{0U};
  uint32_t stamp_ms{0U};
  RobotMode mode{RobotMode::Idle};
  TaskState state{TaskState::Idle};
  CameraTarget camera_target{CameraTarget::Unknown};
  CameraState camera_state{CameraState::Unknown};
  uint16_t fault_code{0U};
};

struct ImuState
{
  uint32_t stamp_ms{0U};
  int32_t roll{0};
  int32_t pitch{0};
  int32_t yaw{0};
  int32_t gyro_x{0};
  int32_t gyro_y{0};
  int32_t gyro_z{0};
  int32_t accel_x{0};
  int32_t accel_y{0};
  int32_t accel_z{0};
  uint8_t status{0U};
  ImuCalibrationState calib_state{ImuCalibrationState::Unknown};
  int16_t temperature_cdeg{0};
};

struct ModeCommand
{
  uint16_t session_id{0U};
  RobotMode mode{RobotMode::Idle};
};

struct CameraCommand
{
  uint16_t session_id{0U};
  CameraTarget target{CameraTarget::Unknown};
};

enum class PayloadDecodeError
{
  None,
  WrongMessageType,
  InvalidLength,
  SemanticInvalid,
};

bool is_supported_message_type(protocol4::MessageType type) noexcept;
const char *payload_decode_error_name(PayloadDecodeError error) noexcept;

protocol4::DecodeError decode_datagram(
  const uint8_t *data, std::size_t size, protocol4::Frame &frame);
protocol4::DecodeError decode_datagram(
  const std::vector<uint8_t> &data, protocol4::Frame &frame);

// Encodes Protocol 5's heading contract without changing the Protocol 4 API.
std::vector<uint8_t> encode_heading_command(uint16_t seq, const HeadingCommand &command);
std::vector<uint8_t> encode_device_info(uint16_t seq, const DeviceInfo &info);
std::vector<uint8_t> encode_system_state(uint16_t seq, const SystemState &state);
std::vector<uint8_t> encode_imu_state(uint16_t seq, const ImuState &state);
std::vector<uint8_t> encode_mode_command(uint16_t seq, const ModeCommand &command);
std::vector<uint8_t> encode_camera_command(uint16_t seq, const CameraCommand &command);
std::vector<uint8_t> encode_set_param(
  uint16_t seq, uint16_t session_id, const SetParam &request);
std::vector<uint8_t> encode_get_param(
  uint16_t seq, uint16_t session_id, const GetParam &request);
std::vector<uint8_t> encode_clear_fault(
  uint16_t seq, uint16_t session_id, const ClearFault &request);
std::vector<uint8_t> encode_transaction_response(
  uint16_t seq, protocol4::MessageType response_type,
  const TransactionResponse &response);
std::vector<uint8_t> encode_param_report(uint16_t seq, const ParamReport &report);

PayloadDecodeError decode_device_info(
  const protocol4::Frame &frame, DeviceInfo &info);
PayloadDecodeError decode_system_state(
  const protocol4::Frame &frame, SystemState &state);
PayloadDecodeError decode_ultrasonic_state(
  const protocol4::Frame &frame, protocol4::UltrasonicState &state);
PayloadDecodeError decode_imu_state(
  const protocol4::Frame &frame, ImuState &state);
PayloadDecodeError decode_mode_command(
  const protocol4::Frame &frame, ModeCommand &command);
PayloadDecodeError decode_camera_command(
  const protocol4::Frame &frame, CameraCommand &command);
PayloadDecodeError decode_set_param(
  const protocol4::Frame &frame, SetParam &request);
PayloadDecodeError decode_get_param(
  const protocol4::Frame &frame, GetParam &request);
PayloadDecodeError decode_clear_fault(
  const protocol4::Frame &frame, ClearFault &request);
PayloadDecodeError decode_transaction_response(
  const protocol4::Frame &frame, TransactionResponse &response);
PayloadDecodeError decode_param_report(
  const protocol4::Frame &frame, ParamReport &report);

}  // namespace washbot::protocol5
