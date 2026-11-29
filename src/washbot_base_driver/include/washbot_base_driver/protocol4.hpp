#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace washbot::protocol4
{

constexpr uint8_t kHead1 = 0xAA;
constexpr uint8_t kHead2 = 0x55;
constexpr uint8_t kVersion = 0x01;
constexpr std::size_t kHeaderSize = 8;
constexpr std::size_t kCrcSize = 2;
constexpr std::size_t kFrameOverhead = kHeaderSize + kCrcSize;
constexpr std::size_t kMaxPayloadSize = 64;
constexpr std::array<const char *, 4> kUltrasonicTopicNames{{
  "/ultrasonic/us0", "/ultrasonic/us1", "/ultrasonic/us2",
  "/ultrasonic/us3",
}};
constexpr std::array<const char *, 4> kUltrasonicFrameNames{{
  "ultrasonic_us0", "ultrasonic_us1", "ultrasonic_us2",
  "ultrasonic_us3",
}};

namespace wire
{

inline uint16_t read_u16(const uint8_t *data) noexcept
{
  return static_cast<uint16_t>(data[0]) |
         static_cast<uint16_t>(static_cast<uint16_t>(data[1]) << 8U);
}

inline int16_t read_i16(const uint8_t *data) noexcept
{
  return static_cast<int16_t>(read_u16(data));
}

inline uint32_t read_u32(const uint8_t *data) noexcept
{
  return static_cast<uint32_t>(data[0]) |
         (static_cast<uint32_t>(data[1]) << 8U) |
         (static_cast<uint32_t>(data[2]) << 16U) |
         (static_cast<uint32_t>(data[3]) << 24U);
}

inline int32_t read_i32(const uint8_t *data) noexcept
{
  return static_cast<int32_t>(read_u32(data));
}

inline uint64_t read_u64(const uint8_t *data) noexcept
{
  uint64_t value = 0U;
  for (std::size_t index = 0; index < 8U; ++index) {
    value |= static_cast<uint64_t>(data[index]) << (8U * index);
  }
  return value;
}

inline int64_t read_i64(const uint8_t *data) noexcept
{
  return static_cast<int64_t>(read_u64(data));
}

inline void push_u16(std::vector<uint8_t> &buffer, uint16_t value)
{
  buffer.push_back(static_cast<uint8_t>(value & 0xFFU));
  buffer.push_back(static_cast<uint8_t>((value >> 8U) & 0xFFU));
}

inline void push_i16(std::vector<uint8_t> &buffer, int16_t value)
{
  push_u16(buffer, static_cast<uint16_t>(value));
}

inline void push_u32(std::vector<uint8_t> &buffer, uint32_t value)
{
  buffer.push_back(static_cast<uint8_t>(value & 0xFFU));
  buffer.push_back(static_cast<uint8_t>((value >> 8U) & 0xFFU));
  buffer.push_back(static_cast<uint8_t>((value >> 16U) & 0xFFU));
  buffer.push_back(static_cast<uint8_t>((value >> 24U) & 0xFFU));
}

inline void push_i32(std::vector<uint8_t> &buffer, int32_t value)
{
  push_u32(buffer, static_cast<uint32_t>(value));
}

}  // namespace wire

enum class MessageType : uint8_t
{
  CmdVel = 0x01,
  BaseState = 0x02,
  UltrasonicState = 0x03,
  DeviceInfo = 0x05,
  SystemState = 0x06,
  ImuState = 0x07,
  SetParam = 0x10,
  ParamReport = 0x11,
  ClearFault = 0x12,
  GetParam = 0x13,
  ModeCommand = 0x14,
  CameraCommand = 0x16,
  Ack = 0x7E,
  Nack = 0x7F,
};

enum class ControlMode : uint8_t
{
  Stop = 0x00,
  Velocity = 0x01,
  QuickStop = 0x02,
  Disable = 0x03,
};

constexpr uint8_t kFlagCommandValid = 1U << 0;
constexpr uint8_t kFlagAutonomousMode = 1U << 1;
constexpr uint8_t kFlagActiveBrakeRequest = 1U << 2;
constexpr uint8_t kAllowedControlFlags =
  kFlagCommandValid | kFlagAutonomousMode | kFlagActiveBrakeRequest;

struct Frame
{
  uint8_t version{kVersion};
  MessageType type{MessageType::CmdVel};
  uint16_t seq{0};
  std::vector<uint8_t> payload;
};

struct CmdVel
{
  uint16_t session_id{0};
  int16_t vx_mm_s{0};
  int16_t wz_mrad_s{0};
  uint16_t valid_ms{100};
  ControlMode mode{ControlMode::Stop};
  uint8_t flags{kFlagCommandValid};
};

struct BaseState
{
  uint16_t frame_seq{0};
  uint16_t boot_id{0};
  uint16_t session_id_echo{0};
  uint16_t cmd_seq_echo{0};
  uint32_t stamp_ms{0};
  uint16_t cmd_age_ms{0};
  int32_t x_mm{0};
  int32_t y_mm{0};
  int32_t yaw_mrad{0};
  int16_t vx_command_mm_s{0};
  int16_t wz_command_mrad_s{0};
  int16_t vx_applied_mm_s{0};
  int16_t wz_applied_mrad_s{0};
  int16_t vx_actual_mm_s{0};
  int16_t wz_actual_mrad_s{0};
  int16_t left_velocity_mm_s{0};
  int16_t right_velocity_mm_s{0};
  int64_t left_ticks{0};
  int64_t right_ticks{0};
  uint8_t control_mode{0};
  uint8_t safety_state{0};
  uint32_t status_flags{0};
  uint16_t battery_mv{0};
};

struct UltrasonicState
{
  uint16_t frame_seq{0};
  uint32_t stamp_ms{0};
  uint16_t distance_mm[4]{};
  uint8_t valid_mask{0};
  uint8_t active_mask{0};
  uint8_t warning_mask{0};
  uint8_t stop_mask{0};
  uint8_t hard_stop_mask{0};
  uint8_t fault_mask{0};
  uint8_t safety_state{0};
  uint16_t forward_limit_mm_s{0};
  uint16_t reverse_limit_mm_s{0};
  uint16_t rotation_limit_mrad_s{0};
};

enum class ParameterValueType : uint8_t
{
  Int32 = 0,
  UInt32 = 1,
  Float32 = 2,
};

enum class ParameterSource : uint8_t
{
  Default = 0,
  Flash = 1,
  Runtime = 2,
  FactoryCalibration = 3,
};

enum class MaintenanceResultCode : uint8_t
{
  Success = 0,
  Rejected = 1,
  BusyRetryable = 2,
  FailedNoChange = 3,
};

enum class MaintenanceErrorCode : uint16_t
{
  None = 0x0000,
  UnsupportedRequestType = 0x0001,
  MalformedLengthOrReserved = 0x0002,
  ParamNotFound = 0x0003,
  ValueTypeMismatch = 0x0004,
  ValueOutOfRange = 0x0005,
  InvalidPersistFlag = 0x0006,
  RobotNotStoppedOrModeInvalid = 0x0007,
  FaultConditionActive = 0x0008,
  ConfirmCodeMismatch = 0x0009,
  Busy = 0x000A,
  FlashWriteFailed = 0x000B,
  SessionNotReady = 0x000C,
  DuplicateTransactionConflict = 0x000D,
  InternalError = 0x000E,
};

struct SetParam
{
  uint16_t transaction_id{0};
  uint16_t param_id{0};
  ParameterValueType value_type{ParameterValueType::UInt32};
  bool persist{false};
  uint32_t value_bits{0};
};

struct GetParam
{
  uint16_t transaction_id{0};
  uint16_t param_id{0};
};

struct ParamReport
{
  uint16_t transaction_id{0};
  uint16_t param_id{0};
  ParameterValueType value_type{ParameterValueType::UInt32};
  ParameterSource source{ParameterSource::Default};
  bool persisted{false};
  uint32_t value_bits{0};
  uint32_t parameter_version{0};
};

struct ClearFault
{
  uint32_t fault_mask{0};
};

struct MaintenanceResponse
{
  uint16_t transaction_id{0};
  MessageType request_type{MessageType::SetParam};
  MaintenanceResultCode result_code{MaintenanceResultCode::Rejected};
  uint16_t error_code{0};
  uint32_t parameter_version{0};
};

enum class DecodeError
{
  None,
  TooShort,
  BadHeader,
  UnsupportedVersion,
  UnsupportedType,
  PayloadTooLarge,
  LengthMismatch,
  CrcMismatch,
};

struct ParserStats
{
  uint64_t valid_frames{0};
  uint64_t discarded_bytes{0};
  uint64_t version_errors{0};
  uint64_t length_errors{0};
  uint64_t crc_errors{0};
};

uint16_t crc16_modbus(const uint8_t *data, std::size_t size);

std::vector<uint8_t> encode_envelope(
  MessageType type, uint16_t seq, const std::vector<uint8_t> &payload);
std::vector<uint8_t> encode_frame(
  MessageType type, uint16_t seq, const std::vector<uint8_t> &payload);
std::vector<uint8_t> encode_cmd_vel(
  uint16_t seq, const CmdVel &command,
  uint16_t valid_ms_min = 50U, uint16_t valid_ms_max = 300U);
std::vector<uint8_t> encode_set_param(
  uint16_t seq, uint16_t transaction_id, uint16_t param_id,
  uint8_t value_type, bool persist, uint32_t value_bits);
std::vector<uint8_t> encode_get_param(
  uint16_t seq, uint16_t transaction_id, uint16_t param_id);
std::vector<uint8_t> encode_clear_fault(
  uint16_t seq, uint32_t fault_mask);

DecodeError decode_datagram(
  const uint8_t *data, std::size_t size, Frame &frame);
DecodeError decode_datagram(
  const std::vector<uint8_t> &data, Frame &frame);
DecodeError decode_envelope(
  const uint8_t *data, std::size_t size, Frame &frame);
DecodeError decode_envelope(
  const std::vector<uint8_t> &data, Frame &frame);
bool decode_cmd_vel(
  const Frame &frame, CmdVel &command,
  uint16_t valid_ms_min = 50U, uint16_t valid_ms_max = 300U);
bool decode_base_state(const Frame &frame, BaseState &state);
bool decode_ultrasonic_state(const Frame &frame, UltrasonicState &state);
bool decode_set_param(const Frame &frame, SetParam &request);
bool decode_get_param(const Frame &frame, GetParam &request);
bool decode_param_report(const Frame &frame, ParamReport &report);
bool decode_clear_fault(const Frame &frame, ClearFault &request);
bool decode_maintenance_response(
  const Frame &frame, MaintenanceResponse &response);

enum class Protocol43UltrasonicError
{
  None,
  ReservedMaskBits,
  FaultMaskMismatch,
  DistanceValidityMismatch,
  UnsupportedWarningOrHardStop,
  StopStateMismatch,
  StopLimitMismatch,
};

Protocol43UltrasonicError validate_protocol43_ultrasonic_state(
  const UltrasonicState &state);
bool protocol43_protective_stop_metadata_error(
  const UltrasonicState &state,
  Protocol43UltrasonicError error) noexcept;
const char *protocol43_ultrasonic_error_name(
  Protocol43UltrasonicError error) noexcept;

enum class Protocol44UltrasonicError
{
  None,
  ReservedMaskBits,
  FaultMaskMismatch,
  DistanceValidityMismatch,
  WarningMaskNotActiveOrValid,
  StopMaskNotActiveOrValid,
  HardStopMaskNotValid,
  SafetyStateMismatch,
  LimitMismatch,
};

enum class Protocol44UltrasonicCoherenceError
{
  None,
  LimitedStatusMismatch,
  StopStatusMismatch,
  FaultStatusMismatch,
  StaleStatusMismatch,
  SafetyStateMismatch,
};

enum class Protocol44UltrasonicDiagnosticLevel
{
  Ok,
  Warning,
  Error,
};

struct Protocol44UltrasonicCoherenceSnapshot
{
  Protocol44UltrasonicCoherenceError error{
    Protocol44UltrasonicCoherenceError::None};
  int consecutive_observations{0};
  bool confirmed{false};
};

Protocol44UltrasonicError validate_protocol44_ultrasonic_state(
  const UltrasonicState &state);
bool protocol44_ultrasonic_requires_motion_lock(
  const UltrasonicState &state) noexcept;
bool protocol44_ultrasonic_session_healthy(
  const UltrasonicState &state,
  Protocol44UltrasonicError error) noexcept;
Protocol44UltrasonicCoherenceError
validate_protocol44_base_ultrasonic_coherence(
  const BaseState &base_state, const UltrasonicState &ultrasonic_state);
Protocol44UltrasonicDiagnosticLevel protocol44_ultrasonic_diagnostic_level(
  bool state_fresh, bool semantic_valid,
  const UltrasonicState &state,
  const Protocol44UltrasonicCoherenceSnapshot &coherence) noexcept;
const char *protocol44_ultrasonic_error_name(
  Protocol44UltrasonicError error) noexcept;
const char *protocol44_ultrasonic_coherence_error_name(
  Protocol44UltrasonicCoherenceError error) noexcept;
const char *protocol44_ultrasonic_diagnostic_level_name(
  Protocol44UltrasonicDiagnosticLevel level) noexcept;

class Protocol44UltrasonicCoherenceMonitor
{
public:
  explicit Protocol44UltrasonicCoherenceMonitor(
    int required_observations = 4);

  Protocol44UltrasonicCoherenceSnapshot observe(
    Protocol44UltrasonicCoherenceError error) noexcept;
  void reset() noexcept;
  Protocol44UltrasonicCoherenceSnapshot snapshot() const noexcept;

private:
  int required_observations_{4};
  Protocol44UltrasonicCoherenceSnapshot snapshot_;
};

class StreamParser
{
public:
  void append(const uint8_t *data, std::size_t size);
  void append(const std::vector<uint8_t> &data);
  bool next(Frame &frame);
  void clear();
  const ParserStats &stats() const noexcept;

private:
  std::vector<uint8_t> buffer_;
  ParserStats stats_;
};

}  // namespace washbot::protocol4
