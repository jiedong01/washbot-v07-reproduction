#include "washbot_base_driver/protocol5.hpp"

#include <stdexcept>

namespace washbot::protocol5
{
namespace
{

using protocol4::MessageType;
using protocol4::wire::push_i16;
using protocol4::wire::push_i32;
using protocol4::wire::push_u16;
using protocol4::wire::push_u32;
using protocol4::wire::read_i16;
using protocol4::wire::read_i32;
using protocol4::wire::read_u16;
using protocol4::wire::read_u32;

bool valid_robot_mode(RobotMode mode) noexcept
{
  return static_cast<uint8_t>(mode) <= static_cast<uint8_t>(RobotMode::AutoWork);
}

bool valid_task_state(TaskState state) noexcept
{
  return static_cast<uint8_t>(state) <=
         static_cast<uint8_t>(TaskState::NotImplemented);
}

bool valid_camera_target(CameraTarget target, bool allow_unknown) noexcept
{
  const uint8_t value = static_cast<uint8_t>(target);
  return value <= static_cast<uint8_t>(CameraTarget::Down) &&
         (allow_unknown || target != CameraTarget::Unknown);
}

bool valid_camera_state(CameraState state) noexcept
{
  return static_cast<uint8_t>(state) <=
         static_cast<uint8_t>(CameraState::AcceptedUnverified);
}

bool valid_imu_calibration_state(ImuCalibrationState state) noexcept
{
  return static_cast<uint8_t>(state) <=
         static_cast<uint8_t>(ImuCalibrationState::Calibrated);
}

PayloadDecodeError validate_frame(
  const protocol4::Frame &frame, MessageType expected_type,
  std::size_t expected_payload_size) noexcept
{
  if (frame.type != expected_type) {
    return PayloadDecodeError::WrongMessageType;
  }
  if (frame.payload.size() != expected_payload_size) {
    return PayloadDecodeError::InvalidLength;
  }
  return PayloadDecodeError::None;
}

void require(bool condition, const char *message)
{
  if (!condition) {
    throw std::invalid_argument(message);
  }
}

}  // namespace

bool is_supported_message_type(protocol4::MessageType type) noexcept
{
  if (static_cast<uint8_t>(type) == 0x15U) return true;
  switch (type) {
    case MessageType::CmdVel:
    case MessageType::BaseState:
    case MessageType::UltrasonicState:
    case MessageType::DeviceInfo:
    case MessageType::SystemState:
    case MessageType::ImuState:
    case MessageType::SetParam:
    case MessageType::ParamReport:
    case MessageType::ClearFault:
    case MessageType::GetParam:
    case MessageType::ModeCommand:
    case MessageType::CameraCommand:
    case MessageType::Ack:
    case MessageType::Nack:
      return true;
  }
  return false;
}

const char *payload_decode_error_name(PayloadDecodeError error) noexcept
{
  switch (error) {
    case PayloadDecodeError::None:
      return "none";
    case PayloadDecodeError::WrongMessageType:
      return "wrong_message_type";
    case PayloadDecodeError::InvalidLength:
      return "invalid_length";
    case PayloadDecodeError::SemanticInvalid:
      return "semantic_invalid";
  }
  return "unknown";
}

protocol4::DecodeError decode_datagram(
  const uint8_t *data, std::size_t size, protocol4::Frame &frame)
{
  const protocol4::DecodeError error =
    protocol4::decode_envelope(data, size, frame);
  if (error != protocol4::DecodeError::None) {
    return error;
  }
  return is_supported_message_type(frame.type) ?
         protocol4::DecodeError::None :
         protocol4::DecodeError::UnsupportedType;
}

protocol4::DecodeError decode_datagram(
  const std::vector<uint8_t> &data, protocol4::Frame &frame)
{
  return protocol5::decode_datagram(data.data(), data.size(), frame);
}

std::vector<uint8_t> encode_heading_command(
  uint16_t seq, const HeadingCommand &command)
{
  require(command.session_id != 0U, "Protocol 5 session must be non-zero");
  require(command.valid_ms >= 50U && command.valid_ms <= 300U,
    "Protocol 5 command validity must be in [50, 300] ms");
  require(static_cast<uint8_t>(command.mode) <=
    static_cast<uint8_t>(protocol4::ControlMode::Disable),
    "Protocol 5 command mode is invalid");
  require((command.flags & protocol4::kFlagCommandValid) != 0U &&
    (command.flags & static_cast<uint8_t>(~protocol4::kAllowedControlFlags)) == 0U,
    "Protocol 5 command flags are invalid");

  if (command.mode == protocol4::ControlMode::Velocity) {
    require(command.heading_mrad >= -3142 && command.heading_mrad <= 3142,
      "Protocol 5 absolute heading is outside [-3142, 3142] mrad");
    require((command.flags & protocol4::kFlagActiveBrakeRequest) == 0U,
      "Active heading control cannot request active braking");
  } else {
    require(command.vx_mm_s == 0 && command.heading_mrad == 0,
      "Protocol 5 stopped modes require zero motion fields");
  }

  std::vector<uint8_t> payload;
  payload.reserve(10U);
  push_u16(payload, command.session_id);
  push_i16(payload, command.vx_mm_s);
  push_i16(payload, command.heading_mrad);
  push_u16(payload, command.valid_ms);
  payload.push_back(static_cast<uint8_t>(command.mode));
  payload.push_back(command.flags);
  return protocol4::encode_envelope(MessageType::CmdVel, seq, payload);
}

std::vector<uint8_t> encode_device_info(uint16_t seq, const DeviceInfo &info)
{
  require(
    info.protocol_profile_major == 5U && info.protocol_profile_minor == 0U,
    "protocol5 DEVICE_INFO profile must be 5.0");
  std::vector<uint8_t> payload;
  payload.reserve(kDeviceInfoPayloadSize);
  payload.push_back(info.protocol_profile_major);
  payload.push_back(info.protocol_profile_minor);
  payload.push_back(info.firmware_major);
  payload.push_back(info.firmware_minor);
  payload.push_back(info.firmware_patch);
  push_u16(payload, info.hardware_revision);
  push_u32(payload, info.capability_bits);
  push_u32(payload, info.build_id);
  return protocol4::encode_envelope(MessageType::DeviceInfo, seq, payload);
}

std::vector<uint8_t> encode_system_state(uint16_t seq, const SystemState &state)
{
  require(state.boot_id != 0U, "protocol5 SYSTEM_STATE boot_id must be non-zero");
  require(valid_robot_mode(state.mode), "protocol5 SYSTEM_STATE mode is invalid");
  require(valid_task_state(state.state), "protocol5 SYSTEM_STATE state is invalid");
  require(
    valid_camera_target(state.camera_target, true),
    "protocol5 SYSTEM_STATE camera_target is invalid");
  require(
    valid_camera_state(state.camera_state),
    "protocol5 SYSTEM_STATE camera_state is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kSystemStatePayloadSize);
  push_u16(payload, state.boot_id);
  push_u16(payload, state.session_id_echo);
  push_u32(payload, state.stamp_ms);
  payload.push_back(static_cast<uint8_t>(state.mode));
  payload.push_back(static_cast<uint8_t>(state.state));
  payload.push_back(static_cast<uint8_t>(state.camera_target));
  payload.push_back(static_cast<uint8_t>(state.camera_state));
  push_u16(payload, state.fault_code);
  return protocol4::encode_envelope(MessageType::SystemState, seq, payload);
}

std::vector<uint8_t> encode_imu_state(uint16_t seq, const ImuState &state)
{
  require(
    valid_imu_calibration_state(state.calib_state),
    "protocol5 IMU_STATE calib_state is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kImuStatePayloadSize);
  push_u32(payload, state.stamp_ms);
  push_i32(payload, state.roll);
  push_i32(payload, state.pitch);
  push_i32(payload, state.yaw);
  push_i32(payload, state.gyro_x);
  push_i32(payload, state.gyro_y);
  push_i32(payload, state.gyro_z);
  push_i32(payload, state.accel_x);
  push_i32(payload, state.accel_y);
  push_i32(payload, state.accel_z);
  payload.push_back(state.status);
  payload.push_back(static_cast<uint8_t>(state.calib_state));
  push_i16(payload, state.temperature_cdeg);
  return protocol4::encode_envelope(MessageType::ImuState, seq, payload);
}

std::vector<uint8_t> encode_mode_command(uint16_t seq, const ModeCommand &command)
{
  require(command.session_id != 0U, "protocol5 MODE_COMMAND session_id must be non-zero");
  require(valid_robot_mode(command.mode), "protocol5 MODE_COMMAND mode is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kModeCommandPayloadSize);
  push_u16(payload, command.session_id);
  payload.push_back(static_cast<uint8_t>(command.mode));
  return protocol4::encode_envelope(MessageType::ModeCommand, seq, payload);
}

std::vector<uint8_t> encode_camera_command(
  uint16_t seq, const CameraCommand &command)
{
  require(
    command.session_id != 0U,
    "protocol5 CAMERA_COMMAND session_id must be non-zero");
  require(
    valid_camera_target(command.target, false),
    "protocol5 CAMERA_COMMAND target is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kCameraCommandPayloadSize);
  push_u16(payload, command.session_id);
  payload.push_back(static_cast<uint8_t>(command.target));
  return protocol4::encode_envelope(MessageType::CameraCommand, seq, payload);
}

PayloadDecodeError decode_device_info(
  const protocol4::Frame &frame, DeviceInfo &info)
{
  const PayloadDecodeError error = validate_frame(
    frame, MessageType::DeviceInfo, kDeviceInfoPayloadSize);
  if (error != PayloadDecodeError::None) {
    return error;
  }
  const uint8_t *data = frame.payload.data();
  DeviceInfo decoded;
  decoded.protocol_profile_major = data[0];
  decoded.protocol_profile_minor = data[1];
  decoded.firmware_major = data[2];
  decoded.firmware_minor = data[3];
  decoded.firmware_patch = data[4];
  decoded.hardware_revision = read_u16(data + 5U);
  decoded.capability_bits = read_u32(data + 7U);
  decoded.build_id = read_u32(data + 11U);
  if (decoded.protocol_profile_major != 5U ||
    decoded.protocol_profile_minor != 0U)
  {
    return PayloadDecodeError::SemanticInvalid;
  }
  info = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_system_state(
  const protocol4::Frame &frame, SystemState &state)
{
  const PayloadDecodeError error = validate_frame(
    frame, MessageType::SystemState, kSystemStatePayloadSize);
  if (error != PayloadDecodeError::None) {
    return error;
  }
  const uint8_t *data = frame.payload.data();
  SystemState decoded;
  decoded.boot_id = read_u16(data);
  decoded.session_id_echo = read_u16(data + 2U);
  decoded.stamp_ms = read_u32(data + 4U);
  decoded.mode = static_cast<RobotMode>(data[8]);
  decoded.state = static_cast<TaskState>(data[9]);
  decoded.camera_target = static_cast<CameraTarget>(data[10]);
  decoded.camera_state = static_cast<CameraState>(data[11]);
  decoded.fault_code = read_u16(data + 12U);
  if (decoded.boot_id == 0U)
  {
    return PayloadDecodeError::SemanticInvalid;
  }
  state = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_ultrasonic_state(
  const protocol4::Frame &frame, protocol4::UltrasonicState &state)
{
  const PayloadDecodeError error = validate_frame(
    frame, MessageType::UltrasonicState, kUltrasonicStatePayloadSize);
  if (error != PayloadDecodeError::None) {
    return error;
  }
  const uint8_t *data = frame.payload.data();
  constexpr uint8_t kSensorMask = 0x0FU;
  constexpr uint16_t kInvalidDistance = 0xFFFFU;
  protocol4::UltrasonicState decoded;
  decoded.frame_seq = frame.seq;
  decoded.stamp_ms = read_u32(data);
  for (std::size_t index = 0; index < 4U; ++index) {
    decoded.distance_mm[index] = read_u16(data + 4U + (2U * index));
  }
  decoded.valid_mask = data[12];
  decoded.active_mask = data[13];
  decoded.warning_mask = data[14];
  decoded.stop_mask = data[15];
  decoded.hard_stop_mask = data[16];
  decoded.fault_mask = data[17];
  decoded.safety_state = data[18];
  decoded.forward_limit_mm_s = read_u16(data + 19U);
  decoded.reverse_limit_mm_s = read_u16(data + 21U);
  decoded.rotation_limit_mrad_s = read_u16(data + 23U);

  decoded.valid_mask &= kSensorMask;
  decoded.active_mask &= kSensorMask;
  decoded.warning_mask &= kSensorMask;
  decoded.stop_mask &= kSensorMask;
  decoded.hard_stop_mask &= kSensorMask;
  decoded.fault_mask &= kSensorMask;
  for (std::size_t index = 0; index < 4U; ++index) {
    const bool valid = (decoded.valid_mask & (1U << index)) != 0U;
    if (valid == (decoded.distance_mm[index] == kInvalidDistance)) {
      return PayloadDecodeError::SemanticInvalid;
    }
  }
  state = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_imu_state(
  const protocol4::Frame &frame, ImuState &state)
{
  const PayloadDecodeError error = validate_frame(
    frame, MessageType::ImuState, kImuStatePayloadSize);
  if (error != PayloadDecodeError::None) {
    return error;
  }
  const uint8_t *data = frame.payload.data();
  ImuState decoded;
  decoded.stamp_ms = read_u32(data);
  decoded.roll = read_i32(data + 4U);
  decoded.pitch = read_i32(data + 8U);
  decoded.yaw = read_i32(data + 12U);
  decoded.gyro_x = read_i32(data + 16U);
  decoded.gyro_y = read_i32(data + 20U);
  decoded.gyro_z = read_i32(data + 24U);
  decoded.accel_x = read_i32(data + 28U);
  decoded.accel_y = read_i32(data + 32U);
  decoded.accel_z = read_i32(data + 36U);
  decoded.status = data[40];
  decoded.calib_state = static_cast<ImuCalibrationState>(data[41]);
  decoded.temperature_cdeg = read_i16(data + 42U);
  state = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_mode_command(
  const protocol4::Frame &frame, ModeCommand &command)
{
  const PayloadDecodeError error = validate_frame(
    frame, MessageType::ModeCommand, kModeCommandPayloadSize);
  if (error != PayloadDecodeError::None) {
    return error;
  }
  const uint8_t *data = frame.payload.data();
  ModeCommand decoded;
  decoded.session_id = read_u16(data);
  decoded.mode = static_cast<RobotMode>(data[2]);
  if (decoded.session_id == 0U || !valid_robot_mode(decoded.mode)) {
    return PayloadDecodeError::SemanticInvalid;
  }
  command = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_camera_command(
  const protocol4::Frame &frame, CameraCommand &command)
{
  const PayloadDecodeError error = validate_frame(
    frame, MessageType::CameraCommand, kCameraCommandPayloadSize);
  if (error != PayloadDecodeError::None) {
    return error;
  }
  const uint8_t *data = frame.payload.data();
  CameraCommand decoded;
  decoded.session_id = read_u16(data);
  decoded.target = static_cast<CameraTarget>(data[2]);
  if (decoded.session_id == 0U ||
    !valid_camera_target(decoded.target, false))
  {
    return PayloadDecodeError::SemanticInvalid;
  }
  command = decoded;
  return PayloadDecodeError::None;
}


std::vector<uint8_t> encode_set_param(
  uint16_t seq, uint16_t session_id, const SetParam &request)
{
  require(seq != 0U && session_id != 0U, "P5 SET_PARAM requires non-zero seq/session");
  require(request.transaction_id != 0U &&
    request.transaction_id == static_cast<uint16_t>(session_id ^ seq),
    "P5 SET_PARAM transaction binding mismatch");
  require(request.param_id != 0U && request.value_type <= 2U && request.persist <= 1U,
    "P5 SET_PARAM value is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kSetParamPayloadSize);
  push_u16(payload, request.transaction_id);
  push_u16(payload, request.param_id);
  payload.push_back(request.value_type);
  payload.push_back(request.persist);
  push_u32(payload, request.value_bits);
  return protocol4::encode_envelope(MessageType::SetParam, seq, payload);
}

std::vector<uint8_t> encode_get_param(
  uint16_t seq, uint16_t session_id, const GetParam &request)
{
  require(seq != 0U && session_id != 0U, "P5 GET_PARAM requires non-zero seq/session");
  require(request.transaction_id != 0U &&
    request.transaction_id == static_cast<uint16_t>(session_id ^ seq) &&
    request.param_id != 0U, "P5 GET_PARAM value is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kGetParamPayloadSize);
  push_u16(payload, request.transaction_id);
  push_u16(payload, request.param_id);
  return protocol4::encode_envelope(MessageType::GetParam, seq, payload);
}

std::vector<uint8_t> encode_clear_fault(
  uint16_t seq, uint16_t session_id, const ClearFault &request)
{
  require(seq != 0U && session_id != 0U, "P5 CLEAR_FAULT requires non-zero seq/session");
  require(request.fault_mask == 0xFFFFFFFFU ||
    (request.fault_mask != 0U && (request.fault_mask & 0xFFFFF800U) == 0U),
    "P5 CLEAR_FAULT mask is invalid");
  const uint16_t expected = static_cast<uint16_t>(
    0xA55AU ^ session_id ^ seq);
  require(request.confirm_code == expected && expected != 0xA55AU,
    "P5 CLEAR_FAULT confirm binding mismatch");
  std::vector<uint8_t> payload;
  payload.reserve(kClearFaultPayloadSize);
  push_u32(payload, request.fault_mask);
  push_u16(payload, request.confirm_code);
  return protocol4::encode_envelope(MessageType::ClearFault, seq, payload);
}

std::vector<uint8_t> encode_transaction_response(
  uint16_t seq, protocol4::MessageType response_type,
  const TransactionResponse &response)
{
  require((response_type == MessageType::Ack || response_type == MessageType::Nack) &&
    (response.request_seq != 0U || response.request_type == 0x15U),
    "P5 response type is invalid or request_seq is zero");
  const uint8_t result = static_cast<uint8_t>(response.result_code);
  require(result <= static_cast<uint8_t>(ResultCode::UnsupportedVersion),
    "P5 response code is invalid");
  require((response_type == MessageType::Ack && response.result_code == ResultCode::Accepted) ||
    (response_type == MessageType::Nack && response.result_code != ResultCode::Accepted),
    "P5 ACK/NACK result mismatch");
  std::vector<uint8_t> payload;
  payload.reserve(kTransactionResponsePayloadSize);
  payload.push_back(response.request_type);
  payload.push_back(result);
  push_u16(payload, response.request_seq);
  push_u16(payload, response.context_id);
  push_u16(payload, response.detail);
  return protocol4::encode_envelope(response_type, seq, payload);
}

std::vector<uint8_t> encode_param_report(uint16_t seq, const ParamReport &report)
{
  require(report.param_id != 0U && report.value_type <= 2U &&
    (report.flags & 0xFEU) == 0U, "P5 PARAM_REPORT value is invalid");
  std::vector<uint8_t> payload;
  payload.reserve(kParamReportPayloadSize);
  push_u16(payload, report.transaction_id);
  push_u16(payload, report.param_id);
  payload.push_back(report.value_type);
  payload.push_back(report.flags);
  push_u32(payload, report.value_bits);
  return protocol4::encode_envelope(MessageType::ParamReport, seq, payload);
}

PayloadDecodeError decode_set_param(
  const protocol4::Frame &frame, SetParam &request)
{
  const auto error = validate_frame(frame, MessageType::SetParam, kSetParamPayloadSize);
  if (error != PayloadDecodeError::None || frame.seq == 0U) return error == PayloadDecodeError::None ?
    PayloadDecodeError::SemanticInvalid : error;
  const auto *data = frame.payload.data();
  SetParam decoded;
  decoded.transaction_id = read_u16(data);
  decoded.param_id = read_u16(data + 2U);
  decoded.value_type = data[4];
  decoded.persist = data[5];
  decoded.value_bits = read_u32(data + 6U);
  if (decoded.transaction_id == 0U || decoded.param_id == 0U ||
      decoded.value_type > 2U || decoded.persist > 1U)
    return PayloadDecodeError::SemanticInvalid;
  request = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_get_param(
  const protocol4::Frame &frame, GetParam &request)
{
  const auto error = validate_frame(frame, MessageType::GetParam, kGetParamPayloadSize);
  if (error != PayloadDecodeError::None || frame.seq == 0U) return error == PayloadDecodeError::None ?
    PayloadDecodeError::SemanticInvalid : error;
  const auto *data = frame.payload.data();
  GetParam decoded{read_u16(data), read_u16(data + 2U)};
  if (decoded.transaction_id == 0U || decoded.param_id == 0U)
    return PayloadDecodeError::SemanticInvalid;
  request = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_clear_fault(
  const protocol4::Frame &frame, ClearFault &request)
{
  const auto error = validate_frame(frame, MessageType::ClearFault, kClearFaultPayloadSize);
  if (error != PayloadDecodeError::None || frame.seq == 0U) return error == PayloadDecodeError::None ?
    PayloadDecodeError::SemanticInvalid : error;
  const auto *data = frame.payload.data();
  ClearFault decoded{read_u32(data), read_u16(data + 4U)};
  if ((decoded.fault_mask != 0xFFFFFFFFU &&
      (decoded.fault_mask == 0U || (decoded.fault_mask & 0xFFFFF800U) != 0U)) ||
      decoded.confirm_code == 0xA55AU)
    return PayloadDecodeError::SemanticInvalid;
  request = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_transaction_response(
  const protocol4::Frame &frame, TransactionResponse &response)
{
  const auto error = validate_frame(frame,
    frame.type == MessageType::Ack || frame.type == MessageType::Nack ?
    frame.type : MessageType::Ack, kTransactionResponsePayloadSize);
  if (error != PayloadDecodeError::None) return error;
  if (frame.type != MessageType::Ack && frame.type != MessageType::Nack)
    return PayloadDecodeError::WrongMessageType;
  const auto *data = frame.payload.data();
  TransactionResponse decoded;
  decoded.request_type = data[0];
  decoded.result_code = static_cast<ResultCode>(data[1]);
  decoded.request_seq = read_u16(data + 2U);
  decoded.context_id = read_u16(data + 4U);
  decoded.detail = read_u16(data + 6U);
  if ((decoded.request_seq == 0U && decoded.request_type != 0x15U) ||
      (decoded.request_type != static_cast<uint8_t>(MessageType::SetParam) &&
      decoded.request_type != static_cast<uint8_t>(MessageType::GetParam) &&
      decoded.request_type != static_cast<uint8_t>(MessageType::ClearFault) &&
      decoded.request_type != static_cast<uint8_t>(MessageType::ModeCommand) &&
      decoded.request_type != static_cast<uint8_t>(MessageType::CameraCommand) &&
      decoded.request_type != 0x15U))
    return PayloadDecodeError::SemanticInvalid;
  if ((frame.type == MessageType::Ack &&
      decoded.result_code != ResultCode::Accepted) ||
      (frame.type == MessageType::Nack &&
      decoded.result_code == ResultCode::Accepted))
    return PayloadDecodeError::SemanticInvalid;
  response = decoded;
  return PayloadDecodeError::None;
}

PayloadDecodeError decode_param_report(
  const protocol4::Frame &frame, ParamReport &report)
{
  const auto error = validate_frame(frame, MessageType::ParamReport, kParamReportPayloadSize);
  if (error != PayloadDecodeError::None) return error;
  const auto *data = frame.payload.data();
  ParamReport decoded;
  decoded.transaction_id = read_u16(data);
  decoded.param_id = read_u16(data + 2U);
  decoded.value_type = data[4];
  decoded.flags = data[5];
  decoded.value_bits = read_u32(data + 6U);
  if (decoded.param_id == 0U || decoded.value_type > 2U ||
      (decoded.flags & 0xFEU) != 0U)
    return PayloadDecodeError::SemanticInvalid;
  report = decoded;
  return PayloadDecodeError::None;
}

}  // namespace washbot::protocol5
