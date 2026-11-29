#include "washbot_base_driver/protocol4.hpp"

#include <algorithm>
#include <stdexcept>

namespace washbot::protocol4
{
using wire::push_i16;
using wire::push_u16;
using wire::push_u32;
using wire::read_i16;
using wire::read_i32;
using wire::read_i64;
using wire::read_u16;
using wire::read_u32;

namespace
{

bool is_supported_message_type(uint8_t type)
{
  switch (static_cast<MessageType>(type)) {
    case MessageType::CmdVel:
    case MessageType::BaseState:
    case MessageType::UltrasonicState:
    case MessageType::SetParam:
    case MessageType::ParamReport:
    case MessageType::ClearFault:
    case MessageType::GetParam:
    case MessageType::Ack:
    case MessageType::Nack:
      return true;
    case MessageType::DeviceInfo:
    case MessageType::SystemState:
    case MessageType::ImuState:
    case MessageType::ModeCommand:
    case MessageType::CameraCommand:
      return false;
  }
  return false;
}

DecodeError decode_frame_bytes(
  const uint8_t *data, std::size_t size, Frame &frame, bool exact_size,
  bool require_protocol4_type)
{
  if (size < kFrameOverhead) {
    return DecodeError::TooShort;
  }
  if (data[0] != kHead1 || data[1] != kHead2) {
    return DecodeError::BadHeader;
  }
  if (data[2] != kVersion) {
    return DecodeError::UnsupportedVersion;
  }
  if (require_protocol4_type && !is_supported_message_type(data[3])) {
    return DecodeError::UnsupportedType;
  }

  const uint16_t payload_size = read_u16(data + 6);
  if (payload_size > kMaxPayloadSize) {
    return DecodeError::PayloadTooLarge;
  }
  const std::size_t total_size = kFrameOverhead + payload_size;
  if ((exact_size && size != total_size) || size < total_size) {
    return DecodeError::LengthMismatch;
  }

  const uint16_t received_crc = read_u16(data + total_size - kCrcSize);
  const uint16_t calculated_crc = crc16_modbus(data, total_size - kCrcSize);
  if (received_crc != calculated_crc) {
    return DecodeError::CrcMismatch;
  }

  frame.version = data[2];
  frame.type = static_cast<MessageType>(data[3]);
  frame.seq = read_u16(data + 4);
  frame.payload.assign(data + kHeaderSize, data + kHeaderSize + payload_size);
  return DecodeError::None;
}

}  // namespace

uint16_t crc16_modbus(const uint8_t *data, std::size_t size)
{
  uint16_t crc = 0xFFFFU;
  for (std::size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x0001U) != 0U) {
        crc = static_cast<uint16_t>((crc >> 1U) ^ 0xA001U);
      } else {
        crc = static_cast<uint16_t>(crc >> 1U);
      }
    }
  }
  return crc;
}

std::vector<uint8_t> encode_frame(
  MessageType type, uint16_t seq, const std::vector<uint8_t> &payload)
{
  if (!is_supported_message_type(static_cast<uint8_t>(type))) {
    throw std::invalid_argument("protocol4 message type is unsupported");
  }
  return encode_envelope(type, seq, payload);
}

std::vector<uint8_t> encode_envelope(
  MessageType type, uint16_t seq, const std::vector<uint8_t> &payload)
{
  if (payload.size() > kMaxPayloadSize) {
    throw std::invalid_argument("wire payload exceeds 64 bytes");
  }

  std::vector<uint8_t> frame;
  frame.reserve(kFrameOverhead + payload.size());
  frame.push_back(kHead1);
  frame.push_back(kHead2);
  frame.push_back(kVersion);
  frame.push_back(static_cast<uint8_t>(type));
  push_u16(frame, seq);
  push_u16(frame, static_cast<uint16_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());
  push_u16(frame, crc16_modbus(frame.data(), frame.size()));
  return frame;
}

std::vector<uint8_t> encode_cmd_vel(
  uint16_t seq, const CmdVel &command,
  uint16_t valid_ms_min, uint16_t valid_ms_max)
{
  if (command.session_id == 0U) {
    throw std::invalid_argument("protocol4 session_id must be non-zero");
  }
  if (valid_ms_min == 0U || valid_ms_min > valid_ms_max ||
      command.valid_ms < valid_ms_min || command.valid_ms > valid_ms_max)
  {
    throw std::invalid_argument(
            "protocol4 valid_ms is outside the selected behavior profile");
  }
  if (static_cast<uint8_t>(command.mode) >
      static_cast<uint8_t>(ControlMode::Disable))
  {
    throw std::invalid_argument("protocol4 control mode is invalid");
  }
  if ((command.flags & static_cast<uint8_t>(~kAllowedControlFlags)) != 0U) {
    throw std::invalid_argument("protocol4 reserved control flags must be zero");
  }

  std::vector<uint8_t> payload;
  payload.reserve(10);
  push_u16(payload, command.session_id);
  push_i16(payload, command.vx_mm_s);
  push_i16(payload, command.wz_mrad_s);
  push_u16(payload, command.valid_ms);
  payload.push_back(static_cast<uint8_t>(command.mode));
  payload.push_back(command.flags);
  return encode_frame(MessageType::CmdVel, seq, payload);
}

std::vector<uint8_t> encode_set_param(
  uint16_t seq, uint16_t transaction_id, uint16_t param_id,
  uint8_t value_type, bool persist, uint32_t value_bits)
{
  if (seq == 0U || transaction_id != seq || param_id == 0U) {
    throw std::invalid_argument(
            "protocol4 SET_PARAM requires non-zero seq=transaction_id and param_id");
  }
  if (value_type > static_cast<uint8_t>(ParameterValueType::Float32)) {
    throw std::invalid_argument("protocol4 SET_PARAM value_type is invalid");
  }
  std::vector<uint8_t> payload;
  payload.reserve(10);
  push_u16(payload, transaction_id);
  push_u16(payload, param_id);
  payload.push_back(value_type);
  payload.push_back(persist ? 1U : 0U);
  push_u32(payload, value_bits);
  return encode_frame(MessageType::SetParam, seq, payload);
}

std::vector<uint8_t> encode_get_param(
  uint16_t seq, uint16_t transaction_id, uint16_t param_id)
{
  if (seq == 0U || transaction_id != seq || param_id == 0U) {
    throw std::invalid_argument(
            "protocol4 GET_PARAM requires non-zero seq=transaction_id and param_id");
  }
  std::vector<uint8_t> payload;
  payload.reserve(4);
  push_u16(payload, transaction_id);
  push_u16(payload, param_id);
  return encode_frame(MessageType::GetParam, seq, payload);
}

std::vector<uint8_t> encode_clear_fault(uint16_t seq, uint32_t fault_mask)
{
  if (seq == 0U || fault_mask == 0U) {
    throw std::invalid_argument(
            "protocol4 CLEAR_FAULT requires non-zero seq and fault_mask");
  }
  std::vector<uint8_t> payload;
  payload.reserve(6);
  push_u32(payload, fault_mask);
  push_u16(payload, 0xA55AU);
  return encode_frame(MessageType::ClearFault, seq, payload);
}

DecodeError decode_datagram(
  const uint8_t *data, std::size_t size, Frame &frame)
{
  return decode_frame_bytes(data, size, frame, true, true);
}

DecodeError decode_datagram(const std::vector<uint8_t> &data, Frame &frame)
{
  return decode_datagram(data.data(), data.size(), frame);
}

DecodeError decode_envelope(
  const uint8_t *data, std::size_t size, Frame &frame)
{
  return decode_frame_bytes(data, size, frame, true, false);
}

DecodeError decode_envelope(const std::vector<uint8_t> &data, Frame &frame)
{
  return decode_envelope(data.data(), data.size(), frame);
}

bool decode_cmd_vel(
  const Frame &frame, CmdVel &command,
  uint16_t valid_ms_min, uint16_t valid_ms_max)
{
  if (frame.version != kVersion || frame.type != MessageType::CmdVel ||
      frame.payload.size() != 10U)
  {
    return false;
  }

  const uint8_t *data = frame.payload.data();
  const uint16_t session_id = read_u16(data + 0);
  const uint16_t valid_ms = read_u16(data + 6);
  const uint8_t mode = data[8];
  if (session_id == 0U || valid_ms_min == 0U ||
      valid_ms_min > valid_ms_max || valid_ms < valid_ms_min ||
      valid_ms > valid_ms_max ||
      mode > static_cast<uint8_t>(ControlMode::Disable) ||
      (data[9] & static_cast<uint8_t>(~kAllowedControlFlags)) != 0U)
  {
    return false;
  }

  command.session_id = session_id;
  command.vx_mm_s = read_i16(data + 2);
  command.wz_mrad_s = read_i16(data + 4);
  command.valid_ms = valid_ms;
  command.mode = static_cast<ControlMode>(mode);
  command.flags = data[9];
  return true;
}

bool decode_base_state(const Frame &frame, BaseState &state)
{
  if (frame.version != kVersion || frame.type != MessageType::BaseState ||
      frame.payload.size() != 64U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  state.frame_seq = frame.seq;
  state.boot_id = read_u16(data + 0);
  state.session_id_echo = read_u16(data + 2);
  state.cmd_seq_echo = read_u16(data + 4);
  state.stamp_ms = read_u32(data + 6);
  state.cmd_age_ms = read_u16(data + 10);
  state.x_mm = read_i32(data + 12);
  state.y_mm = read_i32(data + 16);
  state.yaw_mrad = read_i32(data + 20);
  state.vx_command_mm_s = read_i16(data + 24);
  state.wz_command_mrad_s = read_i16(data + 26);
  state.vx_applied_mm_s = read_i16(data + 28);
  state.wz_applied_mrad_s = read_i16(data + 30);
  state.vx_actual_mm_s = read_i16(data + 32);
  state.wz_actual_mrad_s = read_i16(data + 34);
  state.left_velocity_mm_s = read_i16(data + 36);
  state.right_velocity_mm_s = read_i16(data + 38);
  state.left_ticks = read_i64(data + 40);
  state.right_ticks = read_i64(data + 48);
  state.control_mode = data[56];
  state.safety_state = data[57];
  state.status_flags = read_u32(data + 58);
  state.battery_mv = read_u16(data + 62);
  return true;
}

bool decode_ultrasonic_state(const Frame &frame, UltrasonicState &state)
{
  if (frame.version != kVersion ||
      frame.type != MessageType::UltrasonicState ||
      frame.payload.size() != 25U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  state.frame_seq = frame.seq;
  state.stamp_ms = read_u32(data + 0);
  for (std::size_t i = 0; i < 4; ++i) {
    state.distance_mm[i] = read_u16(data + 4 + (2 * i));
  }
  state.valid_mask = data[12];
  state.active_mask = data[13];
  state.warning_mask = data[14];
  state.stop_mask = data[15];
  state.hard_stop_mask = data[16];
  state.fault_mask = data[17];
  state.safety_state = data[18];
  state.forward_limit_mm_s = read_u16(data + 19);
  state.reverse_limit_mm_s = read_u16(data + 21);
  state.rotation_limit_mrad_s = read_u16(data + 23);
  return true;
}

bool decode_set_param(const Frame &frame, SetParam &request)
{
  if (frame.version != kVersion || frame.type != MessageType::SetParam ||
      frame.payload.size() != 10U || frame.seq == 0U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  if (read_u16(data) != frame.seq || read_u16(data + 2) == 0U ||
      data[4] > static_cast<uint8_t>(ParameterValueType::Float32) ||
      data[5] > 1U)
  {
    return false;
  }
  request.transaction_id = read_u16(data);
  request.param_id = read_u16(data + 2);
  request.value_type = static_cast<ParameterValueType>(data[4]);
  request.persist = data[5] != 0U;
  request.value_bits = read_u32(data + 6);
  return true;
}

bool decode_get_param(const Frame &frame, GetParam &request)
{
  if (frame.version != kVersion || frame.type != MessageType::GetParam ||
      frame.payload.size() != 4U || frame.seq == 0U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  if (read_u16(data) != frame.seq || read_u16(data + 2) == 0U) {
    return false;
  }
  request.transaction_id = read_u16(data);
  request.param_id = read_u16(data + 2);
  return true;
}

bool decode_param_report(const Frame &frame, ParamReport &report)
{
  if (frame.version != kVersion || frame.type != MessageType::ParamReport ||
      frame.payload.size() != 16U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  if (read_u16(data) == 0U || read_u16(data + 2) == 0U ||
      data[4] > static_cast<uint8_t>(ParameterValueType::Float32) ||
      data[5] > static_cast<uint8_t>(ParameterSource::FactoryCalibration) ||
      data[6] > 1U || data[7] != 0U || read_u32(data + 12) == 0U)
  {
    return false;
  }
  report.transaction_id = read_u16(data);
  report.param_id = read_u16(data + 2);
  report.value_type = static_cast<ParameterValueType>(data[4]);
  report.source = static_cast<ParameterSource>(data[5]);
  report.persisted = data[6] != 0U;
  report.value_bits = read_u32(data + 8);
  report.parameter_version = read_u32(data + 12);
  return true;
}

bool decode_clear_fault(const Frame &frame, ClearFault &request)
{
  if (frame.version != kVersion || frame.type != MessageType::ClearFault ||
      frame.payload.size() != 6U || frame.seq == 0U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  if (read_u32(data) == 0U || read_u16(data + 4) != 0xA55AU) {
    return false;
  }
  request.fault_mask = read_u32(data);
  return true;
}

bool decode_maintenance_response(
  const Frame &frame, MaintenanceResponse &response)
{
  if (frame.version != kVersion ||
      (frame.type != MessageType::Ack && frame.type != MessageType::Nack) ||
      frame.payload.size() != 10U)
  {
    return false;
  }
  const uint8_t *data = frame.payload.data();
  const auto request_type = static_cast<MessageType>(data[2]);
  const auto result_code = static_cast<MaintenanceResultCode>(data[3]);
  const uint16_t transaction_id = read_u16(data);
  const uint16_t error_code = read_u16(data + 4);
  const uint32_t parameter_version = read_u32(data + 6);
  const bool request_type_valid =
    request_type == MessageType::SetParam ||
    request_type == MessageType::GetParam ||
    request_type == MessageType::ClearFault;
  const bool result_code_valid =
    data[3] <= static_cast<uint8_t>(MaintenanceResultCode::FailedNoChange);
  const bool ack_valid = frame.type == MessageType::Ack &&
    result_code == MaintenanceResultCode::Success && error_code == 0U;
  const bool nack_valid = frame.type == MessageType::Nack &&
    result_code != MaintenanceResultCode::Success && error_code != 0U;
  if (transaction_id == 0U || !request_type_valid || !result_code_valid ||
      parameter_version == 0U || (!ack_valid && !nack_valid))
  {
    return false;
  }
  response.transaction_id = transaction_id;
  response.request_type = request_type;
  response.result_code = result_code;
  response.error_code = error_code;
  response.parameter_version = parameter_version;
  return true;
}

Protocol43UltrasonicError validate_protocol43_ultrasonic_state(
  const UltrasonicState &state)
{
  constexpr uint8_t kSensorMask = 0x0FU;
  constexpr uint16_t kInvalidDistance = 0xFFFFU;
  constexpr uint8_t kSafetyNormal = 0x00U;
  constexpr uint8_t kSafetyObstacleStop = 0x02U;

  if (((state.valid_mask | state.active_mask | state.warning_mask |
      state.stop_mask | state.hard_stop_mask | state.fault_mask) &
      static_cast<uint8_t>(~kSensorMask)) != 0U)
  {
    return Protocol43UltrasonicError::ReservedMaskBits;
  }
  if (state.fault_mask !=
      static_cast<uint8_t>((~state.valid_mask) & kSensorMask))
  {
    return Protocol43UltrasonicError::FaultMaskMismatch;
  }
  for (std::size_t index = 0; index < 4U; ++index) {
    const bool valid = (state.valid_mask & (1U << index)) != 0U;
    if (valid == (state.distance_mm[index] == kInvalidDistance)) {
      return Protocol43UltrasonicError::DistanceValidityMismatch;
    }
  }
  if (state.warning_mask != 0U || state.hard_stop_mask != 0U) {
    return Protocol43UltrasonicError::UnsupportedWarningOrHardStop;
  }
  if ((state.stop_mask == 0U && state.safety_state == kSafetyObstacleStop) ||
      (state.stop_mask != 0U && state.safety_state != kSafetyObstacleStop))
  {
    return Protocol43UltrasonicError::StopStateMismatch;
  }
  if (state.stop_mask != 0U &&
      (state.forward_limit_mm_s != 0U ||
      state.reverse_limit_mm_s != 0U ||
      state.rotation_limit_mrad_s != 0U))
  {
    return Protocol43UltrasonicError::StopLimitMismatch;
  }
  if (state.stop_mask == 0U && state.safety_state != kSafetyNormal) {
    // Other Protocol 4 safety states are carried by BASE_STATE. Protocol 4.3
    // defines this field as NORMAL or OBSTACLE_STOP only.
    return Protocol43UltrasonicError::StopStateMismatch;
  }
  return Protocol43UltrasonicError::None;
}

bool protocol43_protective_stop_metadata_error(
  const UltrasonicState &state,
  Protocol43UltrasonicError error) noexcept
{
  // Validation checks structural, reserved-bit, channel-validity and
  // unsupported-field errors before reaching these metadata-only errors.
  // Preserve the raw frame and its stop bits so the host interlock remains
  // fail-safe while still reporting the payload as invalid.
  return state.stop_mask != 0U &&
         (error == Protocol43UltrasonicError::StopStateMismatch ||
         error == Protocol43UltrasonicError::StopLimitMismatch);
}

const char *protocol43_ultrasonic_error_name(
  Protocol43UltrasonicError error) noexcept
{
  switch (error) {
    case Protocol43UltrasonicError::None:
      return "none";
    case Protocol43UltrasonicError::ReservedMaskBits:
      return "reserved_mask_bits";
    case Protocol43UltrasonicError::FaultMaskMismatch:
      return "fault_mask_mismatch";
    case Protocol43UltrasonicError::DistanceValidityMismatch:
      return "distance_validity_mismatch";
    case Protocol43UltrasonicError::UnsupportedWarningOrHardStop:
      return "warning_or_hard_stop_not_protocol43";
    case Protocol43UltrasonicError::StopStateMismatch:
      return "stop_mask_safety_state_mismatch";
    case Protocol43UltrasonicError::StopLimitMismatch:
      return "stop_limits_not_zero";
  }
  return "unknown";
}

Protocol44UltrasonicError validate_protocol44_ultrasonic_state(
  const UltrasonicState &state)
{
  constexpr uint8_t kSensorMask = 0x0FU;
  constexpr uint16_t kInvalidDistance = 0xFFFFU;
  constexpr uint8_t kSafetyNormal = 0x00U;
  constexpr uint8_t kSafetySpeedLimited = 0x01U;
  constexpr uint8_t kSafetyObstacleStop = 0x02U;
  constexpr uint8_t kSafetyFaultStop = 0x04U;

  const uint8_t combined_masks = static_cast<uint8_t>(
    state.valid_mask | state.active_mask | state.warning_mask |
    state.stop_mask | state.hard_stop_mask | state.fault_mask);
  if ((combined_masks & static_cast<uint8_t>(~kSensorMask)) != 0U) {
    return Protocol44UltrasonicError::ReservedMaskBits;
  }
  if (state.fault_mask !=
      static_cast<uint8_t>((~state.valid_mask) & kSensorMask))
  {
    return Protocol44UltrasonicError::FaultMaskMismatch;
  }
  for (std::size_t index = 0; index < 4U; ++index) {
    const bool valid = (state.valid_mask & (1U << index)) != 0U;
    if (valid == (state.distance_mm[index] == kInvalidDistance)) {
      return Protocol44UltrasonicError::DistanceValidityMismatch;
    }
  }

  const uint8_t active_and_valid = static_cast<uint8_t>(
    state.active_mask & state.valid_mask);
  if ((state.warning_mask & static_cast<uint8_t>(~active_and_valid)) != 0U) {
    return Protocol44UltrasonicError::WarningMaskNotActiveOrValid;
  }
  if ((state.stop_mask & static_cast<uint8_t>(~active_and_valid)) != 0U) {
    return Protocol44UltrasonicError::StopMaskNotActiveOrValid;
  }
  if ((state.hard_stop_mask &
      static_cast<uint8_t>(~state.valid_mask)) != 0U)
  {
    return Protocol44UltrasonicError::HardStopMaskNotValid;
  }

  const bool obstacle_stop =
    (state.stop_mask | state.hard_stop_mask) != 0U;
  const bool active_fault = (state.active_mask & state.fault_mask) != 0U;
  const bool warning = state.warning_mask != 0U;
  uint8_t expected_safety_state = kSafetyNormal;
  if (obstacle_stop) {
    expected_safety_state = kSafetyObstacleStop;
  } else if (active_fault) {
    expected_safety_state = kSafetyFaultStop;
  } else if (warning) {
    expected_safety_state = kSafetySpeedLimited;
  }
  if (state.safety_state != expected_safety_state) {
    return Protocol44UltrasonicError::SafetyStateMismatch;
  }

  const bool all_limits_zero =
    state.forward_limit_mm_s == 0U &&
    state.reverse_limit_mm_s == 0U &&
    state.rotation_limit_mrad_s == 0U;
  if ((obstacle_stop || active_fault) && !all_limits_zero) {
    return Protocol44UltrasonicError::LimitMismatch;
  }
  if (!obstacle_stop && !active_fault) {
    if (warning && all_limits_zero) {
      return Protocol44UltrasonicError::LimitMismatch;
    }
    if (!warning &&
        (state.forward_limit_mm_s == 0U ||
        state.reverse_limit_mm_s == 0U ||
        state.rotation_limit_mrad_s == 0U))
    {
      return Protocol44UltrasonicError::LimitMismatch;
    }
  }
  return Protocol44UltrasonicError::None;
}

bool protocol44_ultrasonic_requires_motion_lock(
  const UltrasonicState &state) noexcept
{
  return (state.stop_mask | state.hard_stop_mask | state.fault_mask) != 0U;
}

bool protocol44_ultrasonic_session_healthy(
  const UltrasonicState &state,
  Protocol44UltrasonicError error) noexcept
{
  return error == Protocol44UltrasonicError::None &&
         state.valid_mask == 0x0FU && state.fault_mask == 0U &&
         !protocol44_ultrasonic_requires_motion_lock(state) &&
         (state.safety_state == 0U || state.safety_state == 1U);
}

Protocol44UltrasonicCoherenceError
validate_protocol44_base_ultrasonic_coherence(
  const BaseState &base_state, const UltrasonicState &ultrasonic_state)
{
  constexpr uint32_t kStatusUltrasonicLimited = uint32_t{1} << 4U;
  constexpr uint32_t kStatusUltrasonicStop = uint32_t{1} << 5U;
  constexpr uint32_t kStatusUltrasonicFault = uint32_t{1} << 6U;
  constexpr uint32_t kStatusUltrasonicStale = uint32_t{1} << 21U;
  constexpr uint8_t kSafetySpeedLimited = 1U;
  constexpr uint8_t kSafetyObstacleStop = 2U;
  constexpr uint8_t kSafetyCmdTimeoutStop = 3U;
  constexpr uint8_t kSafetyFaultStop = 4U;
  constexpr uint8_t kSafetyEstop = 5U;
  constexpr uint8_t kSafetyDisabled = 6U;

  const bool warning = ultrasonic_state.warning_mask != 0U;
  const bool stop =
    (ultrasonic_state.stop_mask | ultrasonic_state.hard_stop_mask) != 0U;
  const bool fault = ultrasonic_state.fault_mask != 0U;
  const bool active_fault =
    (ultrasonic_state.active_mask & ultrasonic_state.fault_mask) != 0U;
  if (((base_state.status_flags & kStatusUltrasonicLimited) != 0U) != warning) {
    return Protocol44UltrasonicCoherenceError::LimitedStatusMismatch;
  }
  if (((base_state.status_flags & kStatusUltrasonicStop) != 0U) != stop) {
    return Protocol44UltrasonicCoherenceError::StopStatusMismatch;
  }
  if (((base_state.status_flags & kStatusUltrasonicFault) != 0U) != fault) {
    return Protocol44UltrasonicCoherenceError::FaultStatusMismatch;
  }
  if ((base_state.status_flags & kStatusUltrasonicStale) != 0U) {
    return Protocol44UltrasonicCoherenceError::StaleStatusMismatch;
  }

  bool safety_state_coherent = true;
  if (stop) {
    safety_state_coherent =
      base_state.safety_state == kSafetyObstacleStop ||
      base_state.safety_state == kSafetyFaultStop ||
      base_state.safety_state == kSafetyEstop ||
      base_state.safety_state == kSafetyDisabled;
  } else if (active_fault) {
    safety_state_coherent =
      base_state.safety_state == kSafetyFaultStop ||
      base_state.safety_state == kSafetyEstop ||
      base_state.safety_state == kSafetyDisabled;
  } else if (warning) {
    safety_state_coherent =
      base_state.safety_state == kSafetySpeedLimited ||
      base_state.safety_state == kSafetyCmdTimeoutStop ||
      base_state.safety_state == kSafetyFaultStop ||
      base_state.safety_state == kSafetyEstop ||
      base_state.safety_state == kSafetyDisabled;
  } else {
    safety_state_coherent =
      base_state.safety_state != kSafetySpeedLimited &&
      base_state.safety_state != kSafetyObstacleStop;
  }
  if (!safety_state_coherent || base_state.safety_state > kSafetyDisabled) {
    return Protocol44UltrasonicCoherenceError::SafetyStateMismatch;
  }
  return Protocol44UltrasonicCoherenceError::None;
}

Protocol44UltrasonicDiagnosticLevel protocol44_ultrasonic_diagnostic_level(
  bool state_fresh, bool semantic_valid,
  const UltrasonicState &state,
  const Protocol44UltrasonicCoherenceSnapshot &coherence) noexcept
{
  if (!state_fresh || !semantic_valid || coherence.confirmed ||
      protocol44_ultrasonic_requires_motion_lock(state))
  {
    return Protocol44UltrasonicDiagnosticLevel::Error;
  }
  if (coherence.error != Protocol44UltrasonicCoherenceError::None ||
      state.warning_mask != 0U)
  {
    return Protocol44UltrasonicDiagnosticLevel::Warning;
  }
  return Protocol44UltrasonicDiagnosticLevel::Ok;
}

const char *protocol44_ultrasonic_error_name(
  Protocol44UltrasonicError error) noexcept
{
  switch (error) {
    case Protocol44UltrasonicError::None:
      return "none";
    case Protocol44UltrasonicError::ReservedMaskBits:
      return "reserved_mask_bits";
    case Protocol44UltrasonicError::FaultMaskMismatch:
      return "fault_mask_mismatch";
    case Protocol44UltrasonicError::DistanceValidityMismatch:
      return "distance_validity_mismatch";
    case Protocol44UltrasonicError::WarningMaskNotActiveOrValid:
      return "warning_mask_not_active_or_valid";
    case Protocol44UltrasonicError::StopMaskNotActiveOrValid:
      return "stop_mask_not_active_or_valid";
    case Protocol44UltrasonicError::HardStopMaskNotValid:
      return "hard_stop_mask_not_valid";
    case Protocol44UltrasonicError::SafetyStateMismatch:
      return "ultrasonic_safety_state_mismatch";
    case Protocol44UltrasonicError::LimitMismatch:
      return "ultrasonic_limit_mismatch";
  }
  return "unknown";
}

const char *protocol44_ultrasonic_coherence_error_name(
  Protocol44UltrasonicCoherenceError error) noexcept
{
  switch (error) {
    case Protocol44UltrasonicCoherenceError::None:
      return "none";
    case Protocol44UltrasonicCoherenceError::LimitedStatusMismatch:
      return "limited_status_mismatch";
    case Protocol44UltrasonicCoherenceError::StopStatusMismatch:
      return "stop_status_mismatch";
    case Protocol44UltrasonicCoherenceError::FaultStatusMismatch:
      return "fault_status_mismatch";
    case Protocol44UltrasonicCoherenceError::StaleStatusMismatch:
      return "stale_status_mismatch";
    case Protocol44UltrasonicCoherenceError::SafetyStateMismatch:
      return "base_ultrasonic_safety_state_mismatch";
  }
  return "unknown";
}

const char *protocol44_ultrasonic_diagnostic_level_name(
  Protocol44UltrasonicDiagnosticLevel level) noexcept
{
  switch (level) {
    case Protocol44UltrasonicDiagnosticLevel::Ok:
      return "OK";
    case Protocol44UltrasonicDiagnosticLevel::Warning:
      return "WARN";
    case Protocol44UltrasonicDiagnosticLevel::Error:
      return "ERROR";
  }
  return "UNKNOWN";
}

Protocol44UltrasonicCoherenceMonitor::Protocol44UltrasonicCoherenceMonitor(
  int required_observations)
: required_observations_(required_observations)
{
  if (required_observations_ <= 0) {
    throw std::invalid_argument(
            "Protocol 4.4 coherence observations must be positive");
  }
}

Protocol44UltrasonicCoherenceSnapshot
Protocol44UltrasonicCoherenceMonitor::observe(
  Protocol44UltrasonicCoherenceError error) noexcept
{
  if (error == Protocol44UltrasonicCoherenceError::None) {
    reset();
    return snapshot_;
  }
  if (snapshot_.error != error) {
    snapshot_.error = error;
    snapshot_.consecutive_observations = 1;
  } else {
    snapshot_.consecutive_observations = std::min(
      snapshot_.consecutive_observations + 1, 1000000);
  }
  snapshot_.confirmed =
    snapshot_.consecutive_observations >= required_observations_;
  return snapshot_;
}

void Protocol44UltrasonicCoherenceMonitor::reset() noexcept
{
  snapshot_ = {};
}

Protocol44UltrasonicCoherenceSnapshot
Protocol44UltrasonicCoherenceMonitor::snapshot() const noexcept
{
  return snapshot_;
}

void StreamParser::append(const uint8_t *data, std::size_t size)
{
  constexpr std::size_t kMaximumBufferedBytes = 4096;
  if (size == 0U) {
    return;
  }
  if (size >= kMaximumBufferedBytes) {
    stats_.discarded_bytes += buffer_.size() + size - kMaximumBufferedBytes;
    buffer_.assign(data + size - kMaximumBufferedBytes, data + size);
    return;
  }
  if (buffer_.size() + size > kMaximumBufferedBytes) {
    const std::size_t discard = buffer_.size() + size - kMaximumBufferedBytes;
    buffer_.erase(buffer_.begin(), buffer_.begin() + discard);
    stats_.discarded_bytes += discard;
  }
  buffer_.insert(buffer_.end(), data, data + size);
}

void StreamParser::append(const std::vector<uint8_t> &data)
{
  append(data.data(), data.size());
}

bool StreamParser::next(Frame &frame)
{
  while (buffer_.size() >= 2U) {
    std::size_t head_index = 0;
    bool found = false;
    for (; head_index + 1U < buffer_.size(); ++head_index) {
      if (buffer_[head_index] == kHead1 && buffer_[head_index + 1U] == kHead2) {
        found = true;
        break;
      }
    }
    if (!found) {
      const bool keep_last = buffer_.back() == kHead1;
      const std::size_t discard = buffer_.size() - (keep_last ? 1U : 0U);
      stats_.discarded_bytes += discard;
      buffer_.erase(buffer_.begin(), buffer_.begin() + discard);
      return false;
    }
    if (head_index > 0U) {
      stats_.discarded_bytes += head_index;
      buffer_.erase(buffer_.begin(), buffer_.begin() + head_index);
    }
    if (buffer_.size() < kHeaderSize) {
      return false;
    }
    if (buffer_[2] != kVersion) {
      ++stats_.version_errors;
      ++stats_.discarded_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }
    if (!is_supported_message_type(buffer_[3])) {
      ++stats_.discarded_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }

    const uint16_t payload_size = read_u16(buffer_.data() + 6);
    if (payload_size > kMaxPayloadSize) {
      ++stats_.length_errors;
      ++stats_.discarded_bytes;
      buffer_.erase(buffer_.begin());
      continue;
    }
    const std::size_t total_size = kFrameOverhead + payload_size;
    if (buffer_.size() < total_size) {
      return false;
    }

    const DecodeError result =
      decode_frame_bytes(buffer_.data(), total_size, frame, true, true);
    if (result == DecodeError::None) {
      buffer_.erase(buffer_.begin(), buffer_.begin() + total_size);
      ++stats_.valid_frames;
      return true;
    }
    if (result == DecodeError::CrcMismatch) {
      ++stats_.crc_errors;
    } else {
      ++stats_.length_errors;
    }
    ++stats_.discarded_bytes;
    buffer_.erase(buffer_.begin());
  }
  return false;
}

void StreamParser::clear()
{
  buffer_.clear();
}

const ParserStats &StreamParser::stats() const noexcept
{
  return stats_;
}

}  // namespace washbot::protocol4
