#include <cstdint>
#include <atomic>
#include <chrono>
#include <future>
#include <limits>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "washbot_base_driver/maintenance_transaction.hpp"
#include "washbot_base_driver/protocol4.hpp"
#include "washbot_base_driver/protocol42_odometry.hpp"
#include "washbot_base_driver/protocol_profile.hpp"

namespace
{

using washbot::protocol4::CmdVel;
using washbot::protocol4::ControlMode;
using washbot::protocol4::DecodeError;
using washbot::protocol4::Frame;
using washbot::protocol4::MessageType;
using washbot::protocol4::Protocol43UltrasonicError;
using washbot::protocol4::Protocol44UltrasonicCoherenceError;
using washbot::protocol4::Protocol44UltrasonicDiagnosticLevel;
using washbot::protocol4::Protocol44UltrasonicError;
using washbot::protocol4::StreamParser;

const std::vector<uint8_t> kGoldenCmdVel = {
  0xAA, 0x55, 0x01, 0x01, 0x09, 0x00, 0x0A, 0x00,
  0x34, 0x12, 0x2C, 0x01, 0xC8, 0x00, 0x64, 0x00,
  0x01, 0x03, 0x87, 0x33};

const std::vector<uint8_t> kGoldenBaseState = {
  0xAA, 0x55, 0x01, 0x02, 0x33, 0x22, 0x40, 0x00,
  0x01, 0x00, 0x34, 0x12, 0x02, 0x01, 0x04, 0x03,
  0x02, 0x01, 0x19, 0x00, 0xE8, 0x03, 0x00, 0x00,
  0x30, 0xF8, 0xFF, 0xFF, 0x46, 0x0C, 0x00, 0x00,
  0x64, 0x00, 0xC8, 0x00, 0x5A, 0x00, 0xB4, 0x00,
  0x50, 0x00, 0xA0, 0x00, 0x46, 0x00, 0x96, 0x00,
  0x15, 0xCD, 0x5B, 0x07, 0x00, 0x00, 0x00, 0x00,
  0x4F, 0x97, 0x21, 0xC5, 0xFF, 0xFF, 0xFF, 0xFF,
  0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0xC0, 0x5D,
  0xE6, 0xF5};

// Hand-authored from the Protocol 5 four-sensor table:
// seq=0x1234, stamp=0x01020304, distances=100..400 mm,
// valid=0x0f, forward active=US0|US1, normal limits=1000/1000/600.
const std::vector<uint8_t> kGoldenProtocol43UltrasonicState = {
  0xAA, 0x55, 0x01, 0x03, 0x34, 0x12, 0x19, 0x00,
  0x04, 0x03, 0x02, 0x01, 0x64, 0x00, 0xC8, 0x00,
  0x2C, 0x01, 0x90, 0x01, 0x0F, 0x03, 0x00, 0x00,
  0x00, 0x00, 0x00, 0xE8, 0x03, 0xE8, 0x03, 0x58,
  0x02, 0xBE, 0x86};

const std::vector<uint8_t> kGoldenSetParam = {
  0xAA, 0x55, 0x01, 0x10, 0x34, 0x12, 0x0A, 0x00,
  0x34, 0x12, 0x11, 0x00, 0x01, 0x01, 0x96, 0x00,
  0x00, 0x00, 0xDE, 0x2D};

const std::vector<uint8_t> kGoldenGetParam = {
  0xAA, 0x55, 0x01, 0x13, 0x35, 0x12, 0x04, 0x00,
  0x35, 0x12, 0x11, 0x00, 0x34, 0xD4};

const std::vector<uint8_t> kGoldenParamReport = {
  0xAA, 0x55, 0x01, 0x11, 0x00, 0x01, 0x10, 0x00,
  0x35, 0x12, 0x11, 0x00, 0x01, 0x02, 0x01, 0x00,
  0x96, 0x00, 0x00, 0x00, 0x2A, 0x00, 0x00, 0x00,
  0x45, 0xAC};

const std::vector<uint8_t> kGoldenAck = {
  0xAA, 0x55, 0x01, 0x7E, 0x00, 0x02, 0x0A, 0x00,
  0x34, 0x12, 0x10, 0x00, 0x00, 0x00, 0x2A, 0x00,
  0x00, 0x00, 0xE3, 0x28};

const std::vector<uint8_t> kGoldenClearFault = {
  0xAA, 0x55, 0x01, 0x12, 0x36, 0x12, 0x06, 0x00,
  0x04, 0x00, 0x00, 0x00, 0x5A, 0xA5, 0x20, 0x70};

const std::vector<uint8_t> kGoldenNack = {
  0xAA, 0x55, 0x01, 0x7F, 0x01, 0x02, 0x0A, 0x00,
  0x36, 0x12, 0x12, 0x01, 0x08, 0x00, 0x2A, 0x00,
  0x00, 0x00, 0x13, 0x72};

washbot::protocol4::UltrasonicState protocol44_normal_ultrasonic()
{
  washbot::protocol4::UltrasonicState state;
  state.valid_mask = 0x0FU;
  state.active_mask = 0x03U;
  for (auto &distance : state.distance_mm) {
    distance = 1000U;
  }
  state.forward_limit_mm_s = 1000U;
  state.reverse_limit_mm_s = 1000U;
  state.rotation_limit_mrad_s = 600U;
  return state;
}

std::vector<uint8_t> maintenance_response_frame(
  MessageType response_type, uint16_t frame_sequence,
  uint16_t transaction_id, MessageType request_type,
  washbot::protocol4::MaintenanceResultCode result_code,
  uint16_t error_code, uint32_t parameter_version)
{
  std::vector<uint8_t> payload{
    static_cast<uint8_t>(transaction_id & 0xFFU),
    static_cast<uint8_t>((transaction_id >> 8U) & 0xFFU),
    static_cast<uint8_t>(request_type),
    static_cast<uint8_t>(result_code),
    static_cast<uint8_t>(error_code & 0xFFU),
    static_cast<uint8_t>((error_code >> 8U) & 0xFFU),
    static_cast<uint8_t>(parameter_version & 0xFFU),
    static_cast<uint8_t>((parameter_version >> 8U) & 0xFFU),
    static_cast<uint8_t>((parameter_version >> 16U) & 0xFFU),
    static_cast<uint8_t>((parameter_version >> 24U) & 0xFFU)};
  return washbot::protocol4::encode_frame(
    response_type, frame_sequence, payload);
}

std::vector<uint8_t> param_report_frame(
  uint16_t frame_sequence, uint16_t transaction_id, uint16_t param_id,
  washbot::protocol4::ParameterValueType value_type,
  washbot::protocol4::ParameterSource source, bool persisted,
  uint32_t value_bits, uint32_t parameter_version)
{
  std::vector<uint8_t> payload{
    static_cast<uint8_t>(transaction_id & 0xFFU),
    static_cast<uint8_t>((transaction_id >> 8U) & 0xFFU),
    static_cast<uint8_t>(param_id & 0xFFU),
    static_cast<uint8_t>((param_id >> 8U) & 0xFFU),
    static_cast<uint8_t>(value_type),
    static_cast<uint8_t>(source),
    persisted ? uint8_t{1U} : uint8_t{0U},
    0U,
    static_cast<uint8_t>(value_bits & 0xFFU),
    static_cast<uint8_t>((value_bits >> 8U) & 0xFFU),
    static_cast<uint8_t>((value_bits >> 16U) & 0xFFU),
    static_cast<uint8_t>((value_bits >> 24U) & 0xFFU),
    static_cast<uint8_t>(parameter_version & 0xFFU),
    static_cast<uint8_t>((parameter_version >> 8U) & 0xFFU),
    static_cast<uint8_t>((parameter_version >> 16U) & 0xFFU),
    static_cast<uint8_t>((parameter_version >> 24U) & 0xFFU)};
  return washbot::protocol4::encode_frame(
    MessageType::ParamReport, frame_sequence, payload);
}

Frame decoded_frame(const std::vector<uint8_t> &bytes)
{
  Frame frame;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(bytes, frame), DecodeError::None);
  return frame;
}

std::vector<uint8_t> valid_frame(uint16_t sequence = 1U)
{
  return washbot::protocol4::encode_frame(
    MessageType::BaseState, sequence, std::vector<uint8_t>{0x01, 0x02});
}

void rewrite_frame_crc(std::vector<uint8_t> &bytes)
{
  const uint16_t crc = washbot::protocol4::crc16_modbus(
    bytes.data(), bytes.size() - washbot::protocol4::kCrcSize);
  bytes[bytes.size() - 2U] = static_cast<uint8_t>(crc & 0xFFU);
  bytes[bytes.size() - 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
}

std::vector<uint8_t> golden_base_state_with_status(
  uint32_t status_flags, uint8_t safety_state, uint16_t golden_crc)
{
  std::vector<uint8_t> bytes = kGoldenBaseState;
  bytes[65] = safety_state;
  bytes[66] = static_cast<uint8_t>(status_flags & 0xFFU);
  bytes[67] = static_cast<uint8_t>((status_flags >> 8U) & 0xFFU);
  bytes[68] = static_cast<uint8_t>((status_flags >> 16U) & 0xFFU);
  bytes[69] = static_cast<uint8_t>((status_flags >> 24U) & 0xFFU);
  bytes[72] = static_cast<uint8_t>(golden_crc & 0xFFU);
  bytes[73] = static_cast<uint8_t>((golden_crc >> 8U) & 0xFFU);
  return bytes;
}

washbot::protocol4::BaseState odometry_sample(
  uint32_t stamp_ms, int64_t left_ticks = 0, int64_t right_ticks = 0)
{
  washbot::protocol4::BaseState sample;
  sample.boot_id = 1U;
  sample.stamp_ms = stamp_ms;
  sample.left_ticks = left_ticks;
  sample.right_ticks = right_ticks;
  sample.status_flags = 1U;
  return sample;
}

TEST(Protocol4Codec, GoldenCmdVelEncodingAndDecoding)
{
  CmdVel command;
  command.session_id = 0x1234U;
  command.vx_mm_s = 300;
  command.wz_mrad_s = 200;
  command.valid_ms = 100U;
  command.mode = ControlMode::Velocity;
  command.flags = washbot::protocol4::kFlagCommandValid |
    washbot::protocol4::kFlagAutonomousMode;

  const auto encoded = washbot::protocol4::encode_cmd_vel(9U, command);
  EXPECT_EQ(encoded, kGoldenCmdVel);
  EXPECT_EQ(washbot::protocol4::crc16_modbus(encoded.data(), 18U), 0x3387U);
  EXPECT_EQ(encoded[18], 0x87U);
  EXPECT_EQ(encoded[19], 0x33U);

  Frame frame;
  ASSERT_EQ(washbot::protocol4::decode_datagram(encoded, frame), DecodeError::None);
  EXPECT_EQ(frame.seq, 9U);
  CmdVel decoded;
  ASSERT_TRUE(washbot::protocol4::decode_cmd_vel(frame, decoded));
  EXPECT_EQ(decoded.session_id, 0x1234U);
  EXPECT_EQ(decoded.vx_mm_s, 300);
  EXPECT_EQ(decoded.wz_mrad_s, 200);
  EXPECT_EQ(decoded.valid_ms, 100U);
  EXPECT_EQ(decoded.mode, ControlMode::Velocity);
  EXPECT_EQ(decoded.flags, 0x03U);
}

TEST(Protocol44Codec, MatchesAllSignedGoldenFrames)
{
  EXPECT_EQ(
    washbot::protocol4::encode_set_param(
      0x1234U, 0x1234U, 0x0011U, 1U, true, 150U),
    kGoldenSetParam);
  EXPECT_EQ(
    washbot::protocol4::encode_get_param(
      0x1235U, 0x1235U, 0x0011U),
    kGoldenGetParam);
  EXPECT_EQ(
    washbot::protocol4::encode_clear_fault(0x1236U, 0x00000004U),
    kGoldenClearFault);

  auto set_frame = decoded_frame(kGoldenSetParam);
  washbot::protocol4::SetParam set_request;
  ASSERT_TRUE(washbot::protocol4::decode_set_param(set_frame, set_request));
  EXPECT_EQ(set_request.transaction_id, 0x1234U);
  EXPECT_EQ(set_request.param_id, 0x0011U);
  EXPECT_EQ(set_request.value_type, washbot::protocol4::ParameterValueType::UInt32);
  EXPECT_TRUE(set_request.persist);
  EXPECT_EQ(set_request.value_bits, 150U);

  auto get_frame = decoded_frame(kGoldenGetParam);
  washbot::protocol4::GetParam get_request;
  ASSERT_TRUE(washbot::protocol4::decode_get_param(get_frame, get_request));
  EXPECT_EQ(get_request.transaction_id, 0x1235U);
  EXPECT_EQ(get_request.param_id, 0x0011U);

  auto report_frame = decoded_frame(kGoldenParamReport);
  washbot::protocol4::ParamReport report;
  ASSERT_TRUE(washbot::protocol4::decode_param_report(report_frame, report));
  EXPECT_EQ(report.transaction_id, 0x1235U);
  EXPECT_EQ(report.param_id, 0x0011U);
  EXPECT_EQ(report.value_type, washbot::protocol4::ParameterValueType::UInt32);
  EXPECT_EQ(report.source, washbot::protocol4::ParameterSource::Runtime);
  EXPECT_TRUE(report.persisted);
  EXPECT_EQ(report.value_bits, 150U);
  EXPECT_EQ(report.parameter_version, 42U);

  washbot::protocol4::MaintenanceResponse response;
  ASSERT_TRUE(washbot::protocol4::decode_maintenance_response(
      decoded_frame(kGoldenAck), response));
  EXPECT_EQ(response.transaction_id, 0x1234U);
  EXPECT_EQ(response.request_type, MessageType::SetParam);
  EXPECT_EQ(
    response.result_code,
    washbot::protocol4::MaintenanceResultCode::Success);
  EXPECT_EQ(response.error_code, 0U);
  EXPECT_EQ(response.parameter_version, 42U);

  ASSERT_TRUE(washbot::protocol4::decode_maintenance_response(
      decoded_frame(kGoldenNack), response));
  EXPECT_EQ(response.transaction_id, 0x1236U);
  EXPECT_EQ(response.request_type, MessageType::ClearFault);
  EXPECT_EQ(
    response.result_code,
    washbot::protocol4::MaintenanceResultCode::Rejected);
  EXPECT_EQ(response.error_code, 0x0008U);

  washbot::protocol4::ClearFault clear_request;
  ASSERT_TRUE(washbot::protocol4::decode_clear_fault(
      decoded_frame(kGoldenClearFault), clear_request));
  EXPECT_EQ(clear_request.fault_mask, 0x00000004U);
}

TEST(Protocol44Codec, RejectsMalformedMaintenancePayloads)
{
  EXPECT_THROW(
    washbot::protocol4::encode_set_param(1U, 2U, 0x11U, 1U, false, 150U),
    std::invalid_argument);
  EXPECT_THROW(
    washbot::protocol4::encode_get_param(0U, 0U, 0x11U),
    std::invalid_argument);
  EXPECT_THROW(
    washbot::protocol4::encode_clear_fault(1U, 0U),
    std::invalid_argument);

  Frame report = decoded_frame(kGoldenParamReport);
  report.payload[7] = 1U;
  washbot::protocol4::ParamReport decoded_report;
  EXPECT_FALSE(washbot::protocol4::decode_param_report(report, decoded_report));
  report = decoded_frame(kGoldenParamReport);
  report.payload[4] = 3U;
  EXPECT_FALSE(washbot::protocol4::decode_param_report(report, decoded_report));

  Frame ack = decoded_frame(kGoldenAck);
  ack.payload[4] = 1U;
  washbot::protocol4::MaintenanceResponse response;
  EXPECT_FALSE(washbot::protocol4::decode_maintenance_response(ack, response));
  Frame nack = decoded_frame(kGoldenNack);
  nack.payload[3] = 0U;
  EXPECT_FALSE(washbot::protocol4::decode_maintenance_response(nack, response));
}

TEST(Protocol44Codec, PreservesUnknownNackErrorCode)
{
  auto bytes = maintenance_response_frame(
    MessageType::Nack, 10U, 9U, MessageType::GetParam,
    washbot::protocol4::MaintenanceResultCode::Rejected, 0xBEEFU, 1U);
  washbot::protocol4::MaintenanceResponse response;
  ASSERT_TRUE(washbot::protocol4::decode_maintenance_response(
      decoded_frame(bytes), response));
  EXPECT_EQ(response.error_code, 0xBEEFU);
}

TEST(Protocol44Maintenance, ValidatesPublishedParameterWhitelistAndRanges)
{
  std::string reason;
  EXPECT_TRUE(washbot::validate_parameter_value(
      0x0011U, washbot::protocol4::ParameterValueType::UInt32, 150U, reason));
  EXPECT_FALSE(washbot::validate_parameter_value(
      0x0011U, washbot::protocol4::ParameterValueType::Float32, 150U, reason));
  EXPECT_FALSE(washbot::validate_parameter_value(
      0x0011U, washbot::protocol4::ParameterValueType::UInt32, 10U, reason));
  EXPECT_FALSE(washbot::validate_parameter_value(
      0x7777U, washbot::protocol4::ParameterValueType::UInt32, 150U, reason));
  EXPECT_EQ(washbot::clearable_fault_mask() & (uint32_t{1} << 3U), 0U);
  EXPECT_NE(washbot::clearable_fault_mask() & (uint32_t{1} << 9U), 0U);
}

TEST(Protocol44Maintenance, ValidatesReportSchemaAndPersistentFlashReadback)
{
  washbot::protocol4::ParamReport report;
  report.param_id = 0x0011U;
  report.value_type = washbot::protocol4::ParameterValueType::UInt32;
  report.source = washbot::protocol4::ParameterSource::Runtime;
  report.persisted = true;
  report.value_bits = 190U;
  report.parameter_version = 8U;
  std::string reason;

  EXPECT_TRUE(washbot::validate_parameter_report_schema(report, reason));
  EXPECT_TRUE(washbot::validate_set_readback(
      report, 0x0011U, washbot::protocol4::ParameterValueType::UInt32,
      190U, 8U, true, false, reason));
  EXPECT_FALSE(washbot::validate_set_readback(
      report, 0x0011U, washbot::protocol4::ParameterValueType::UInt32,
      190U, 8U, true, true, reason));
  EXPECT_EQ(reason, "post-reboot PARAM_REPORT source is not FLASH");

  report.source = washbot::protocol4::ParameterSource::Flash;
  EXPECT_TRUE(washbot::validate_set_readback(
      report, 0x0011U, washbot::protocol4::ParameterValueType::UInt32,
      190U, 8U, true, true, reason));
  report.value_type = washbot::protocol4::ParameterValueType::Float32;
  EXPECT_FALSE(washbot::validate_parameter_report_schema(report, reason));
}

TEST(Protocol44Maintenance, ClearFaultNeedsPostAckBaseStateGeneration)
{
  constexpr uint32_t fault_mask = uint32_t{1U} << 9U;
  washbot::protocol4::BaseState state;
  state.boot_id = 7U;
  state.status_flags = 0U;

  EXPECT_EQ(
    washbot::evaluate_clear_fault_state(state, 10U, 10U, 7U, fault_mask),
    washbot::ClearFaultVerification::WaitingForFreshState);
  EXPECT_EQ(
    washbot::evaluate_clear_fault_state(state, 11U, 10U, 7U, fault_mask),
    washbot::ClearFaultVerification::Verified);
  state.status_flags = fault_mask;
  EXPECT_EQ(
    washbot::evaluate_clear_fault_state(state, 12U, 10U, 7U, fault_mask),
    washbot::ClearFaultVerification::FaultStillActive);
  state.boot_id = 8U;
  EXPECT_EQ(
    washbot::evaluate_clear_fault_state(state, 13U, 10U, 7U, fault_mask),
    washbot::ClearFaultVerification::BootChanged);
}

TEST(Protocol44Maintenance, GetRequiresMatchingAckAndReport)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::GetParam;
  request.param_id = 0x0011U;

  const auto outcome = manager.execute(
    request,
    [&manager](const std::vector<uint8_t> &request_bytes) {
      const Frame request_frame = decoded_frame(request_bytes);
      const uint16_t transaction_id = request_frame.seq;
      manager.handle_response(decoded_frame(maintenance_response_frame(
        MessageType::Ack, 100U, transaction_id, MessageType::GetParam,
        washbot::protocol4::MaintenanceResultCode::Success, 0U, 42U)));
      std::vector<uint8_t> report_payload{
        static_cast<uint8_t>(transaction_id & 0xFFU),
        static_cast<uint8_t>((transaction_id >> 8U) & 0xFFU),
        0x11U, 0x00U, 0x01U, 0x02U, 0x01U, 0x00U,
        0x96U, 0x00U, 0x00U, 0x00U,
        0x2AU, 0x00U, 0x00U, 0x00U};
      manager.handle_response(decoded_frame(washbot::protocol4::encode_frame(
        MessageType::ParamReport, 101U, report_payload)));
      return true;
    });
  EXPECT_TRUE(outcome.success);
  EXPECT_TRUE(outcome.has_report);
  EXPECT_EQ(outcome.report.value_bits, 150U);
  EXPECT_EQ(outcome.parameter_version, 42U);
}

TEST(Protocol44Maintenance, RejectsWhitelistedParameterWithWrongReportType)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::GetParam;
  request.param_id = 0x0011U;

  const auto outcome = manager.execute(
    request,
    [&manager](const std::vector<uint8_t> &request_bytes) {
      const Frame request_frame = decoded_frame(request_bytes);
      manager.handle_response(decoded_frame(maintenance_response_frame(
        MessageType::Ack, 100U, request_frame.seq, MessageType::GetParam,
        washbot::protocol4::MaintenanceResultCode::Success, 0U, 42U)));
      EXPECT_FALSE(manager.handle_response(decoded_frame(param_report_frame(
        101U, request_frame.seq, 0x0011U,
        washbot::protocol4::ParameterValueType::Float32,
        washbot::protocol4::ParameterSource::Runtime, false, 150U, 42U))));
      return true;
    });
  EXPECT_FALSE(outcome.success);
  EXPECT_NE(outcome.message.find("value_type mismatch"), std::string::npos);
}

TEST(Protocol44Maintenance, RejectsZeroTransactionParamReport)
{
  auto frame = param_report_frame(
    101U, 0U, 0x0011U,
    washbot::protocol4::ParameterValueType::UInt32,
    washbot::protocol4::ParameterSource::Runtime, false, 150U, 42U);
  washbot::protocol4::ParamReport report;
  EXPECT_FALSE(washbot::protocol4::decode_param_report(
    decoded_frame(frame), report));
}

TEST(Protocol44Maintenance, RejectsParamReportBeforeSuccessfulAck)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.max_attempts = 1U;
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::GetParam;
  request.param_id = 0x0011U;

  bool report_accepted = true;
  const auto outcome = manager.execute(
    request,
    [&manager, &report_accepted](const std::vector<uint8_t> &request_bytes) {
      const Frame request_frame = decoded_frame(request_bytes);
      report_accepted = manager.handle_response(decoded_frame(param_report_frame(
        101U, request_frame.seq, 0x0011U,
        washbot::protocol4::ParameterValueType::UInt32,
        washbot::protocol4::ParameterSource::Runtime, false, 150U, 42U)));
      manager.handle_response(decoded_frame(maintenance_response_frame(
        MessageType::Ack, 100U, request_frame.seq, MessageType::GetParam,
        washbot::protocol4::MaintenanceResultCode::Success, 0U, 42U)));
      return true;
    });
  EXPECT_FALSE(report_accepted);
  EXPECT_FALSE(outcome.success);
  EXPECT_EQ(outcome.message, "PARAM_REPORT timeout");
}

TEST(Protocol44Maintenance, TimeoutRetryReusesExactRequestBytes)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(5);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.max_attempts = 3U;
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::SetParam;
  request.param_id = 0x0011U;
  request.value_bits = 150U;
  std::vector<std::vector<uint8_t>> requests;
  const auto outcome = manager.execute(
    request,
    [&manager, &requests](const std::vector<uint8_t> &bytes) {
      requests.push_back(bytes);
      if (requests.size() == 2U) {
        const Frame request_frame = decoded_frame(bytes);
        manager.handle_response(decoded_frame(maintenance_response_frame(
          MessageType::Ack, 1U, request_frame.seq, MessageType::SetParam,
          washbot::protocol4::MaintenanceResultCode::Success, 0U, 2U)));
      }
      return true;
    });
  ASSERT_EQ(requests.size(), 2U);
  EXPECT_EQ(requests[0], requests[1]);
  EXPECT_TRUE(outcome.success);
  EXPECT_EQ(outcome.attempts, 2U);
}

TEST(Protocol44Maintenance, BusyNackRetriesAndTransactionIdsSkipZero)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.initial_transaction_id = 65535U;
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::ClearFault;
  request.fault_mask = uint32_t{1} << 9U;
  int sends = 0;
  const auto first = manager.execute(
    request,
    [&manager, &sends](const std::vector<uint8_t> &bytes) {
      ++sends;
      const Frame frame = decoded_frame(bytes);
      const bool busy = sends == 1;
      manager.handle_response(decoded_frame(maintenance_response_frame(
        busy ? MessageType::Nack : MessageType::Ack,
        static_cast<uint16_t>(sends), frame.seq, MessageType::ClearFault,
        busy ? washbot::protocol4::MaintenanceResultCode::BusyRetryable :
        washbot::protocol4::MaintenanceResultCode::Success,
        busy ? 0x000AU : 0U, 7U)));
      return true;
    });
  EXPECT_TRUE(first.success);
  EXPECT_EQ(first.transaction_id, 65535U);
  EXPECT_EQ(sends, 2);

  sends = 0;
  const auto second = manager.execute(
    request,
    [&manager, &sends](const std::vector<uint8_t> &bytes) {
      ++sends;
      const Frame frame = decoded_frame(bytes);
      manager.handle_response(decoded_frame(maintenance_response_frame(
        MessageType::Ack, 10U, frame.seq, MessageType::ClearFault,
        washbot::protocol4::MaintenanceResultCode::Success, 0U, 7U)));
      return true;
    });
  EXPECT_TRUE(second.success);
  EXPECT_EQ(second.transaction_id, 1U);
}

TEST(Protocol44Maintenance, AllocatesUniqueModularNewerIdsPerRequestType)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(20);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.initial_transaction_id = 65534U;
  washbot::MaintenanceTransactionManager manager(config);
  uint16_t response_sequence = 1U;
  auto execute = [&manager, &response_sequence](
    const washbot::MaintenanceRequest &request) {
      return manager.execute(
        request,
        [&manager, &response_sequence](const std::vector<uint8_t> &bytes) {
          const Frame frame = decoded_frame(bytes);
          manager.handle_response(decoded_frame(maintenance_response_frame(
            MessageType::Ack, response_sequence++, frame.seq, frame.type,
            washbot::protocol4::MaintenanceResultCode::Success, 0U, 7U)));
          if (frame.type == MessageType::GetParam) {
            manager.handle_response(decoded_frame(param_report_frame(
              response_sequence++, frame.seq, 0x0011U,
              washbot::protocol4::ParameterValueType::UInt32,
              washbot::protocol4::ParameterSource::Runtime, false, 150U, 7U)));
          }
          return true;
        });
    };

  washbot::MaintenanceRequest set_request;
  set_request.type = MessageType::SetParam;
  set_request.param_id = 0x0011U;
  set_request.value_bits = 150U;
  washbot::MaintenanceRequest get_request;
  get_request.type = MessageType::GetParam;
  get_request.param_id = 0x0011U;
  washbot::MaintenanceRequest clear_request;
  clear_request.type = MessageType::ClearFault;
  clear_request.fault_mask = uint32_t{1U} << 9U;

  const auto set_first = execute(set_request);
  const auto get_first = execute(get_request);
  const auto clear_first = execute(clear_request);
  const auto set_second = execute(set_request);
  const auto get_second = execute(get_request);
  const auto clear_second = execute(clear_request);
  ASSERT_TRUE(set_first.success);
  ASSERT_TRUE(get_first.success);
  ASSERT_TRUE(clear_first.success);
  ASSERT_TRUE(set_second.success);
  ASSERT_TRUE(get_second.success);
  ASSERT_TRUE(clear_second.success);

  EXPECT_EQ(set_first.transaction_id, 65534U);
  EXPECT_EQ(get_first.transaction_id, 65535U);
  EXPECT_EQ(clear_first.transaction_id, 1U);
  EXPECT_EQ(set_second.transaction_id, 2U);
  EXPECT_EQ(get_second.transaction_id, 3U);
  EXPECT_EQ(clear_second.transaction_id, 4U);
  EXPECT_LT(
    static_cast<uint16_t>(set_second.transaction_id - set_first.transaction_id),
    0x8000U);
  EXPECT_LT(
    static_cast<uint16_t>(get_second.transaction_id - get_first.transaction_id),
    0x8000U);
  EXPECT_LT(
    static_cast<uint16_t>(clear_second.transaction_id - clear_first.transaction_id),
    0x8000U);
}

TEST(Protocol44Maintenance, RejectsConcurrentAndCancelsOnContextChange)
{
  washbot::MaintenanceManagerConfig config;
  config.response_timeout = std::chrono::milliseconds(200);
  config.retry_backoff = std::chrono::milliseconds(0);
  config.max_attempts = 1U;
  washbot::MaintenanceTransactionManager manager(config);
  washbot::MaintenanceRequest request;
  request.type = MessageType::GetParam;
  request.param_id = 0x0011U;
  std::atomic<bool> sent{false};
  auto pending = std::async(std::launch::async, [&manager, &request, &sent]() {
    return manager.execute(
      request,
      [&sent](const std::vector<uint8_t> &) {
        sent.store(true);
        return true;
      });
  });
  while (!sent.load()) {
    std::this_thread::yield();
  }
  const auto concurrent = manager.execute(
    request, [](const std::vector<uint8_t> &) {return true;});
  EXPECT_FALSE(concurrent.success);
  EXPECT_EQ(concurrent.message, "another maintenance transaction is active");
  manager.cancel("boot changed");
  const auto cancelled = pending.get();
  EXPECT_FALSE(cancelled.success);
  EXPECT_EQ(cancelled.message, "boot changed");
}

TEST(Protocol4StreamParser, HandlesEmptyAndSplitFrame)
{
  StreamParser parser;
  Frame frame;
  parser.append(std::vector<uint8_t>{});
  EXPECT_FALSE(parser.next(frame));

  parser.append(kGoldenCmdVel.data(), 7U);
  EXPECT_FALSE(parser.next(frame));
  parser.append(kGoldenCmdVel.data() + 7U, kGoldenCmdVel.size() - 7U);
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.type, MessageType::CmdVel);
  EXPECT_EQ(frame.seq, 9U);
  EXPECT_FALSE(parser.next(frame));
}

TEST(Protocol4StreamParser, HandlesMultipleFramesAndNoisePrefix)
{
  const auto first = valid_frame(11U);
  const auto second = valid_frame(12U);
  std::vector<uint8_t> input{0x00, 0xFF, 0xAA};
  input.insert(input.end(), first.begin(), first.end());
  input.insert(input.end(), second.begin(), second.end());

  StreamParser parser;
  parser.append(input);
  Frame frame;
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.seq, 11U);
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.seq, 12U);
  EXPECT_FALSE(parser.next(frame));
  EXPECT_GE(parser.stats().discarded_bytes, 3U);
}

TEST(Protocol4StreamParser, KeepsHeaderAcrossInputBoundary)
{
  const auto frame_bytes = valid_frame(22U);
  StreamParser parser;
  parser.append(std::vector<uint8_t>{0x42, 0xAA});
  Frame frame;
  EXPECT_FALSE(parser.next(frame));

  std::vector<uint8_t> remainder(frame_bytes.begin() + 1, frame_bytes.end());
  parser.append(remainder);
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.seq, 22U);
}

TEST(Protocol4StreamParser, ResynchronizesAfterCrcAndLengthErrors)
{
  auto crc_bad = valid_frame(31U);
  crc_bad.back() ^= 0x01U;
  const auto valid = valid_frame(32U);
  const std::vector<uint8_t> oversized_header = {
    0xAA, 0x55, 0x01, 0x02, 0x00, 0x00, 0x41, 0x00};

  StreamParser parser;
  parser.append(oversized_header);
  parser.append(crc_bad);
  parser.append(valid);
  Frame frame;
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.seq, 32U);
  EXPECT_GE(parser.stats().length_errors, 1U);
  EXPECT_GE(parser.stats().crc_errors, 1U);
}

TEST(Protocol4StreamParser, AcceptsMaximumPayloadAndRejectsUnknownType)
{
  const std::vector<uint8_t> payload(64U, 0x5AU);
  const auto bytes = washbot::protocol4::encode_frame(
    MessageType::BaseState, 44U, payload);

  StreamParser parser;
  parser.append(bytes);
  Frame frame;
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.type, MessageType::BaseState);
  EXPECT_EQ(frame.payload, payload);

  EXPECT_THROW(
    washbot::protocol4::encode_frame(
      static_cast<MessageType>(0x66U), 45U, payload),
    std::invalid_argument);

  auto unknown_type = bytes;
  unknown_type[3] = 0x66U;
  rewrite_frame_crc(unknown_type);
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(unknown_type, frame),
    DecodeError::UnsupportedType);

  parser.append(unknown_type);
  parser.append(valid_frame(46U));
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.seq, 46U);
  EXPECT_GT(parser.stats().discarded_bytes, 0U);
}

TEST(Protocol4StreamParser, BoundsBufferedRandomInputAndFindsNextFrame)
{
  std::vector<uint8_t> random_input(5000U, 0x7EU);
  StreamParser parser;
  parser.append(random_input);
  Frame frame;
  EXPECT_FALSE(parser.next(frame));

  const auto valid = valid_frame(55U);
  parser.append(valid);
  ASSERT_TRUE(parser.next(frame));
  EXPECT_EQ(frame.seq, 55U);
  EXPECT_GT(parser.stats().discarded_bytes, 0U);
}

TEST(Protocol4Codec, RejectsShortAndInvalidCommandPayloads)
{
  Frame frame;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(
      kGoldenCmdVel.data(), kGoldenCmdVel.size() - 1U, frame),
    DecodeError::LengthMismatch);

  frame.version = washbot::protocol4::kVersion;
  frame.type = MessageType::CmdVel;
  frame.payload = std::vector<uint8_t>(10U, 0U);
  frame.payload[8] = 0x04U;
  CmdVel command;
  EXPECT_FALSE(washbot::protocol4::decode_cmd_vel(frame, command));
}

TEST(Protocol4Codec, ValidMsUsesSelectedBehaviorProfileBounds)
{
  CmdVel command;
  command.session_id = 1U;
  command.mode = ControlMode::Stop;

  command.valid_ms = 99U;
  EXPECT_THROW(
    washbot::protocol4::encode_cmd_vel(1U, command, 100U, 500U),
    std::invalid_argument);
  command.valid_ms = 100U;
  EXPECT_NO_THROW(washbot::protocol4::encode_cmd_vel(1U, command, 100U, 500U));
  command.valid_ms = 300U;
  EXPECT_NO_THROW(washbot::protocol4::encode_cmd_vel(1U, command, 100U, 500U));
  command.valid_ms = 301U;
  EXPECT_NO_THROW(washbot::protocol4::encode_cmd_vel(1U, command, 100U, 500U));
  EXPECT_THROW(washbot::protocol4::encode_cmd_vel(1U, command), std::invalid_argument);
  command.valid_ms = 500U;
  EXPECT_NO_THROW(washbot::protocol4::encode_cmd_vel(1U, command, 100U, 500U));
  command.valid_ms = 501U;
  EXPECT_THROW(
    washbot::protocol4::encode_cmd_vel(1U, command, 100U, 500U),
    std::invalid_argument);
}

TEST(Protocol4Codec, RejectsInvalidCommandMetadataAndKeepsNegativeVelocity)
{
  CmdVel command;
  command.session_id = 0U;
  EXPECT_THROW(washbot::protocol4::encode_cmd_vel(1U, command), std::invalid_argument);

  command.session_id = 1U;
  command.mode = static_cast<ControlMode>(4U);
  EXPECT_THROW(washbot::protocol4::encode_cmd_vel(1U, command), std::invalid_argument);

  command.mode = ControlMode::Velocity;
  command.flags = 0x80U;
  EXPECT_THROW(washbot::protocol4::encode_cmd_vel(1U, command), std::invalid_argument);

  command.flags = washbot::protocol4::kFlagCommandValid;
  command.vx_mm_s = -1000;
  command.wz_mrad_s = -600;
  const auto encoded = washbot::protocol4::encode_cmd_vel(2U, command);
  Frame frame;
  ASSERT_EQ(washbot::protocol4::decode_datagram(encoded, frame), DecodeError::None);
  CmdVel decoded;
  ASSERT_TRUE(washbot::protocol4::decode_cmd_vel(frame, decoded));
  EXPECT_EQ(decoded.vx_mm_s, -1000);
  EXPECT_EQ(decoded.wz_mrad_s, -600);
}

TEST(Protocol4Codec, RejectsInvalidDecodedCommandMetadataWithoutMutation)
{
  Frame valid = decoded_frame(kGoldenCmdVel);
  CmdVel decoded;
  decoded.session_id = 0xBEEFU;
  decoded.vx_mm_s = 123;
  decoded.valid_ms = 222U;

  Frame invalid = valid;
  invalid.payload[0] = 0U;
  invalid.payload[1] = 0U;
  EXPECT_FALSE(washbot::protocol4::decode_cmd_vel(invalid, decoded));
  EXPECT_EQ(decoded.session_id, 0xBEEFU);
  EXPECT_EQ(decoded.vx_mm_s, 123);
  EXPECT_EQ(decoded.valid_ms, 222U);

  invalid = valid;
  invalid.payload[6] = 49U;
  invalid.payload[7] = 0U;
  EXPECT_FALSE(washbot::protocol4::decode_cmd_vel(invalid, decoded));

  invalid.payload[6] = 0x2DU;
  invalid.payload[7] = 0x01U;
  EXPECT_FALSE(washbot::protocol4::decode_cmd_vel(invalid, decoded));
  EXPECT_TRUE(washbot::protocol4::decode_cmd_vel(invalid, decoded, 100U, 500U));
  EXPECT_EQ(decoded.valid_ms, 301U);

  EXPECT_FALSE(washbot::protocol4::decode_cmd_vel(valid, decoded, 0U, 300U));
  EXPECT_FALSE(washbot::protocol4::decode_cmd_vel(valid, decoded, 301U, 300U));
}

TEST(Protocol4Codec, DecodesIndependentBaseStateGoldenFrames)
{
  Frame frame;
  ASSERT_EQ(
    washbot::protocol4::decode_datagram(kGoldenBaseState, frame),
    DecodeError::None);
  washbot::protocol4::BaseState state;
  ASSERT_TRUE(washbot::protocol4::decode_base_state(frame, state));
  EXPECT_EQ(state.frame_seq, 0x2233U);
  EXPECT_EQ(state.boot_id, 1U);
  EXPECT_EQ(state.x_mm, 1000);
  EXPECT_EQ(state.y_mm, -2000);
  EXPECT_EQ(state.yaw_mrad, 3142);
  EXPECT_EQ(state.left_ticks, 123456789);
  EXPECT_EQ(state.right_ticks, -987654321);
  EXPECT_EQ(state.status_flags, 1U);

  const struct {
    uint32_t status;
    uint8_t safety;
    uint16_t crc;
  } cases[] = {
    {washbot::kProtocolStatusOdomInvalid | 1U, 0U, 0x09E7U},
    {washbot::kProtocolStatusLeftEncoderFault | 1U, 0U, 0x35F9U},
    {washbot::kProtocolStatusLeftDriverFault | 1U, 4U, 0xF5DAU},
    {washbot::kProtocolStatusEstop | 1U, 5U, 0xBDB2U},
  };
  for (const auto &test_case : cases) {
    const auto bytes = golden_base_state_with_status(
      test_case.status, test_case.safety, test_case.crc);
    ASSERT_EQ(washbot::protocol4::decode_datagram(bytes, frame), DecodeError::None);
    ASSERT_TRUE(washbot::protocol4::decode_base_state(frame, state));
    EXPECT_EQ(state.status_flags, test_case.status);
    EXPECT_EQ(state.safety_state, test_case.safety);
  }
}

TEST(Protocol4Codec, RejectsGoldenBaseStateCrcAndLengthErrors)
{
  Frame frame;
  auto crc_bad = kGoldenBaseState;
  crc_bad.back() ^= 0x01U;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(crc_bad, frame),
    DecodeError::CrcMismatch);

  auto length_bad = kGoldenBaseState;
  length_bad[6] = 63U;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(length_bad, frame),
    DecodeError::LengthMismatch);
}

TEST(Protocol43Codec, DecodesFormalGoldenUltrasonicFrame)
{
  Frame frame;
  ASSERT_EQ(
    washbot::protocol4::decode_datagram(
      kGoldenProtocol43UltrasonicState, frame),
    DecodeError::None);
  washbot::protocol4::UltrasonicState state;
  ASSERT_TRUE(washbot::protocol4::decode_ultrasonic_state(frame, state));
  EXPECT_EQ(state.frame_seq, 0x1234U);
  EXPECT_EQ(state.stamp_ms, 0x01020304U);
  for (std::size_t index = 0; index < 4U; ++index) {
    EXPECT_EQ(state.distance_mm[index], (index + 1U) * 100U);
  }
  EXPECT_EQ(state.valid_mask, 0x0FU);
  EXPECT_EQ(state.active_mask, 0x03U);
  EXPECT_EQ(state.warning_mask, 0U);
  EXPECT_EQ(state.stop_mask, 0U);
  EXPECT_EQ(state.hard_stop_mask, 0U);
  EXPECT_EQ(state.fault_mask, 0U);
  EXPECT_EQ(state.safety_state, 0U);
  EXPECT_EQ(state.forward_limit_mm_s, 1000U);
  EXPECT_EQ(state.reverse_limit_mm_s, 1000U);
  EXPECT_EQ(state.rotation_limit_mrad_s, 600U);
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::None);
}

TEST(Protocol43Codec, RejectsCrcLengthAndSemanticErrors)
{
  Frame frame;
  auto crc_bad = kGoldenProtocol43UltrasonicState;
  crc_bad.back() ^= 0x01U;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(crc_bad, frame),
    DecodeError::CrcMismatch);
  auto length_bad = kGoldenProtocol43UltrasonicState;
  length_bad[6] = 24U;
  EXPECT_EQ(
    washbot::protocol4::decode_datagram(length_bad, frame),
    DecodeError::LengthMismatch);

  ASSERT_EQ(
    washbot::protocol4::decode_datagram(
      kGoldenProtocol43UltrasonicState, frame),
    DecodeError::None);
  washbot::protocol4::UltrasonicState state;
  ASSERT_TRUE(washbot::protocol4::decode_ultrasonic_state(frame, state));

  state.valid_mask &= static_cast<uint8_t>(~0x04U);
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::FaultMaskMismatch);
  state.fault_mask = 0x04U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::DistanceValidityMismatch);
  state.distance_mm[2] = 0xFFFFU;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::None);
  state.warning_mask = 0x01U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::UnsupportedWarningOrHardStop);
}

TEST(Protocol43Codec, ValidatesObstacleStateAndZeroLimits)
{
  Frame frame;
  ASSERT_EQ(
    washbot::protocol4::decode_datagram(
      kGoldenProtocol43UltrasonicState, frame),
    DecodeError::None);
  washbot::protocol4::UltrasonicState state;
  ASSERT_TRUE(washbot::protocol4::decode_ultrasonic_state(frame, state));
  state.stop_mask = 0x01U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::StopStateMismatch);
  state.safety_state = 0x02U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::StopLimitMismatch);
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol43_ultrasonic_state(state),
    Protocol43UltrasonicError::None);
}

TEST(Protocol43Codec, PreservesOnlyNonzeroStopMetadataErrorsForHostProtection)
{
  Frame frame;
  ASSERT_EQ(
    washbot::protocol4::decode_datagram(
      kGoldenProtocol43UltrasonicState, frame),
    DecodeError::None);
  washbot::protocol4::UltrasonicState state;
  ASSERT_TRUE(washbot::protocol4::decode_ultrasonic_state(frame, state));

  state.stop_mask = 0x08U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  for (const uint8_t safety_state : {0U, 1U, 3U, 4U, 5U, 6U}) {
    state.safety_state = safety_state;
    const auto error =
      washbot::protocol4::validate_protocol43_ultrasonic_state(state);
    EXPECT_EQ(error, Protocol43UltrasonicError::StopStateMismatch);
    EXPECT_TRUE(washbot::protocol4::protocol43_protective_stop_metadata_error(
        state, error));
  }

  state.safety_state = 0x02U;
  state.forward_limit_mm_s = 1U;
  auto error = washbot::protocol4::validate_protocol43_ultrasonic_state(state);
  EXPECT_EQ(error, Protocol43UltrasonicError::StopLimitMismatch);
  EXPECT_TRUE(washbot::protocol4::protocol43_protective_stop_metadata_error(
      state, error));

  state.valid_mask = 0x0EU;
  error = washbot::protocol4::validate_protocol43_ultrasonic_state(state);
  EXPECT_EQ(error, Protocol43UltrasonicError::FaultMaskMismatch);
  EXPECT_FALSE(washbot::protocol4::protocol43_protective_stop_metadata_error(
      state, error));

  state.stop_mask = 0U;
  EXPECT_FALSE(washbot::protocol4::protocol43_protective_stop_metadata_error(
      state, Protocol43UltrasonicError::StopStateMismatch));
}

TEST(Protocol44Ultrasonic, AcceptsNormalAndContinuousWarningLimits)
{
  auto state = protocol44_normal_ultrasonic();
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::None);
  EXPECT_TRUE(washbot::protocol4::protocol44_ultrasonic_session_healthy(
      state, Protocol44UltrasonicError::None));

  state.warning_mask = 0x01U;
  state.safety_state = 1U;
  for (const uint16_t limit : {900U, 700U, 400U, 1U}) {
    state.forward_limit_mm_s = limit;
    state.reverse_limit_mm_s = limit;
    state.rotation_limit_mrad_s = limit;
    EXPECT_EQ(
      washbot::protocol4::validate_protocol44_ultrasonic_state(state),
      Protocol44UltrasonicError::None);
    EXPECT_TRUE(washbot::protocol4::protocol44_ultrasonic_session_healthy(
        state, Protocol44UltrasonicError::None));
    EXPECT_FALSE(
      washbot::protocol4::protocol44_ultrasonic_requires_motion_lock(state));
  }
}

TEST(Protocol44Ultrasonic, RejectsInvalidMaskRelationships)
{
  auto state = protocol44_normal_ultrasonic();
  state.active_mask |= 0x80U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::ReservedMaskBits);

  state = protocol44_normal_ultrasonic();
  state.warning_mask = 0x04U;
  state.safety_state = 1U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::WarningMaskNotActiveOrValid);

  state = protocol44_normal_ultrasonic();
  state.stop_mask = 0x04U;
  state.safety_state = 2U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::StopMaskNotActiveOrValid);

  state = protocol44_normal_ultrasonic();
  state.valid_mask &= static_cast<uint8_t>(~0x04U);
  state.fault_mask = 0x04U;
  state.distance_mm[2] = 0xFFFFU;
  state.hard_stop_mask = 0x04U;
  state.safety_state = 2U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::HardStopMaskNotValid);
}

TEST(Protocol44Ultrasonic, ValidatesStopHardStopAndFaultSemantics)
{
  auto state = protocol44_normal_ultrasonic();
  state.stop_mask = 0x01U;
  state.safety_state = 2U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::None);
  EXPECT_TRUE(
    washbot::protocol4::protocol44_ultrasonic_requires_motion_lock(state));

  state = protocol44_normal_ultrasonic();
  state.hard_stop_mask = 0x04U;
  state.safety_state = 2U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::None);
  EXPECT_TRUE(
    washbot::protocol4::protocol44_ultrasonic_requires_motion_lock(state));

  state = protocol44_normal_ultrasonic();
  state.valid_mask &= static_cast<uint8_t>(~0x04U);
  state.fault_mask = 0x04U;
  state.distance_mm[2] = 0xFFFFU;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::None);
  EXPECT_TRUE(
    washbot::protocol4::protocol44_ultrasonic_requires_motion_lock(state));
  EXPECT_FALSE(washbot::protocol4::protocol44_ultrasonic_session_healthy(
      state, Protocol44UltrasonicError::None));

  state.active_mask |= 0x04U;
  state.safety_state = 4U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::None);
}

TEST(Protocol44Ultrasonic, RejectsSafetyAndLimitContradictions)
{
  auto state = protocol44_normal_ultrasonic();
  state.warning_mask = 0x01U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::SafetyStateMismatch);

  state.safety_state = 1U;
  state.forward_limit_mm_s = 0U;
  state.reverse_limit_mm_s = 0U;
  state.rotation_limit_mrad_s = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::LimitMismatch);

  state = protocol44_normal_ultrasonic();
  state.stop_mask = 0x01U;
  state.safety_state = 2U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_ultrasonic_state(state),
    Protocol44UltrasonicError::LimitMismatch);
}

TEST(Protocol44Ultrasonic, ValidatesBaseStateCrossFrameCoherence)
{
  washbot::protocol4::BaseState base;
  auto state = protocol44_normal_ultrasonic();
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
      base, state),
    Protocol44UltrasonicCoherenceError::None);

  state.warning_mask = 0x01U;
  state.safety_state = 1U;
  state.forward_limit_mm_s = 800U;
  base.status_flags = uint32_t{1} << 4U;
  base.safety_state = 1U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
      base, state),
    Protocol44UltrasonicCoherenceError::None);

  base.status_flags = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
      base, state),
    Protocol44UltrasonicCoherenceError::LimitedStatusMismatch);

  base.status_flags = uint32_t{1} << 4U;
  base.safety_state = 0U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
      base, state),
    Protocol44UltrasonicCoherenceError::SafetyStateMismatch);

  state = protocol44_normal_ultrasonic();
  base = {};
  base.status_flags = uint32_t{1} << 21U;
  EXPECT_EQ(
    washbot::protocol4::validate_protocol44_base_ultrasonic_coherence(
      base, state),
    Protocol44UltrasonicCoherenceError::StaleStatusMismatch);
}

TEST(Protocol44Ultrasonic, ConfirmsPersistentCrossFrameContradictions)
{
  washbot::protocol4::Protocol44UltrasonicCoherenceMonitor monitor(4);
  for (int observation = 1; observation <= 3; ++observation) {
    const auto snapshot = monitor.observe(
      Protocol44UltrasonicCoherenceError::LimitedStatusMismatch);
    EXPECT_EQ(snapshot.consecutive_observations, observation);
    EXPECT_FALSE(snapshot.confirmed);
  }
  auto snapshot = monitor.observe(
    Protocol44UltrasonicCoherenceError::LimitedStatusMismatch);
  EXPECT_TRUE(snapshot.confirmed);
  snapshot = monitor.observe(Protocol44UltrasonicCoherenceError::None);
  EXPECT_EQ(snapshot.error, Protocol44UltrasonicCoherenceError::None);
  EXPECT_EQ(snapshot.consecutive_observations, 0);
  EXPECT_FALSE(snapshot.confirmed);
  EXPECT_THROW(
    washbot::protocol4::Protocol44UltrasonicCoherenceMonitor(0),
    std::invalid_argument);
}

TEST(Protocol44Ultrasonic, MapsDiagnosticSeverityFailClosed)
{
  auto state = protocol44_normal_ultrasonic();
  washbot::protocol4::Protocol44UltrasonicCoherenceSnapshot coherence;
  EXPECT_EQ(
    washbot::protocol4::protocol44_ultrasonic_diagnostic_level(
      true, true, state, coherence),
    Protocol44UltrasonicDiagnosticLevel::Ok);

  state.warning_mask = 0x01U;
  state.safety_state = 1U;
  EXPECT_EQ(
    washbot::protocol4::protocol44_ultrasonic_diagnostic_level(
      true, true, state, coherence),
    Protocol44UltrasonicDiagnosticLevel::Warning);

  state = protocol44_normal_ultrasonic();
  coherence.error =
    Protocol44UltrasonicCoherenceError::LimitedStatusMismatch;
  coherence.consecutive_observations = 1;
  EXPECT_EQ(
    washbot::protocol4::protocol44_ultrasonic_diagnostic_level(
      true, true, state, coherence),
    Protocol44UltrasonicDiagnosticLevel::Warning);
  coherence.confirmed = true;
  EXPECT_EQ(
    washbot::protocol4::protocol44_ultrasonic_diagnostic_level(
      true, true, state, coherence),
    Protocol44UltrasonicDiagnosticLevel::Error);
  EXPECT_EQ(
    washbot::protocol4::protocol44_ultrasonic_diagnostic_level(
      false, true, state, {}),
    Protocol44UltrasonicDiagnosticLevel::Error);
}

TEST(Protocol44Ultrasonic, FreezesFourRangeTopicAndFrameContracts)
{
  ASSERT_EQ(washbot::protocol4::kUltrasonicTopicNames.size(), 4U);
  ASSERT_EQ(washbot::protocol4::kUltrasonicFrameNames.size(), 4U);
  for (std::size_t index = 0; index < 4U; ++index) {
    EXPECT_EQ(
      std::string(washbot::protocol4::kUltrasonicTopicNames[index]),
      "/ultrasonic/us" + std::to_string(index));
    EXPECT_EQ(
      std::string(washbot::protocol4::kUltrasonicFrameNames[index]),
      "ultrasonic_us" + std::to_string(index));
  }
}

TEST(ProtocolProfile, SelectsWireCompatibleBehaviorProfiles)
{
  const auto full = washbot::protocol_profile_from_version("4.0");
  EXPECT_FALSE(full.requires_udp);
  EXPECT_TRUE(full.requires_ultrasonic_readiness);
  EXPECT_TRUE(full.enforce_state_sequence);
  EXPECT_EQ(full.valid_ms_min, 50);
  EXPECT_EQ(full.valid_ms_max, 300);
  EXPECT_EQ(full.default_valid_ms, 100);
  EXPECT_DOUBLE_EQ(full.default_command_send_rate_hz, 50.0);
  EXPECT_EQ(full.default_command_timeout_ms, 100);

  const auto basic = washbot::protocol_profile_from_version("4.1");
  EXPECT_TRUE(basic.requires_udp);
  EXPECT_FALSE(basic.requires_ultrasonic_readiness);
  EXPECT_FALSE(basic.enforce_state_sequence);
  EXPECT_TRUE(basic.requires_protocol41_invalid_odometry);
  EXPECT_FALSE(basic.enables_protocol42_odometry);
  EXPECT_EQ(basic.valid_ms_min, 100);
  EXPECT_EQ(basic.valid_ms_max, 500);
  EXPECT_EQ(basic.default_valid_ms, 100);
  EXPECT_DOUBLE_EQ(basic.default_command_send_rate_hz, 20.0);
  EXPECT_EQ(basic.default_command_timeout_ms, 300);

  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  EXPECT_EQ(protocol42.kind, washbot::ProtocolProfileKind::BasicProtocol42);
  EXPECT_TRUE(protocol42.requires_udp);
  EXPECT_FALSE(protocol42.requires_ultrasonic_readiness);
  EXPECT_FALSE(protocol42.enforce_state_sequence);
  EXPECT_FALSE(protocol42.requires_protocol41_invalid_odometry);
  EXPECT_TRUE(protocol42.enables_protocol42_odometry);
  EXPECT_EQ(protocol42.valid_ms_min, 100);
  EXPECT_EQ(protocol42.valid_ms_max, 500);
  EXPECT_EQ(protocol42.default_valid_ms, 100);
  EXPECT_DOUBLE_EQ(protocol42.default_command_send_rate_hz, 20.0);
  EXPECT_EQ(protocol42.default_command_timeout_ms, 300);

  const auto protocol43 = washbot::protocol_profile_from_version("4.3");
  EXPECT_EQ(protocol43.kind, washbot::ProtocolProfileKind::BasicProtocol43);
  EXPECT_TRUE(protocol43.requires_udp);
  EXPECT_TRUE(protocol43.requires_ultrasonic_readiness);
  EXPECT_FALSE(protocol43.enforce_state_sequence);
  EXPECT_FALSE(protocol43.requires_protocol41_invalid_odometry);
  EXPECT_TRUE(protocol43.enables_protocol42_odometry);
  EXPECT_EQ(protocol43.valid_ms_min, 100);
  EXPECT_EQ(protocol43.valid_ms_max, 500);
  EXPECT_EQ(protocol43.default_valid_ms, 100);
  EXPECT_DOUBLE_EQ(protocol43.default_command_send_rate_hz, 20.0);
  EXPECT_EQ(protocol43.default_command_timeout_ms, 300);

  const auto protocol44 = washbot::protocol_profile_from_version("4.4");
  EXPECT_EQ(protocol44.kind, washbot::ProtocolProfileKind::AdvancedProtocol44);
  EXPECT_TRUE(protocol44.requires_udp);
  EXPECT_TRUE(protocol44.requires_ultrasonic_readiness);
  EXPECT_TRUE(protocol44.enforce_state_sequence);
  EXPECT_FALSE(protocol44.requires_protocol41_invalid_odometry);
  EXPECT_TRUE(protocol44.enables_protocol42_odometry);
  EXPECT_EQ(protocol44.valid_ms_min, 50);
  EXPECT_EQ(protocol44.valid_ms_max, 300);
  EXPECT_EQ(protocol44.default_valid_ms, 100);
  EXPECT_DOUBLE_EQ(protocol44.default_command_send_rate_hz, 50.0);
  EXPECT_EQ(protocol44.default_command_timeout_ms, 100);

  EXPECT_EQ(washbot::protocol4::kVersion, 0x01U);
  EXPECT_THROW(washbot::protocol_profile_from_version("4.5"), std::invalid_argument);
}

TEST(ProtocolProfile, Protocol44RejectsLegacyAndUpstreamCommandTopics)
{
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol44 = washbot::protocol_profile_from_version("4.4");

  EXPECT_TRUE(washbot::protocol44_command_topic_acceptable(protocol42, "/cmd_vel"));
  EXPECT_TRUE(
    washbot::protocol44_command_topic_acceptable(protocol44, "/cmd_vel_final"));
  EXPECT_TRUE(
    washbot::protocol44_command_topic_acceptable(
      protocol44, "/protocol44/bench/base_cmd"));
  EXPECT_FALSE(washbot::protocol44_command_topic_acceptable(protocol44, "cmd_vel_final"));
  EXPECT_FALSE(washbot::protocol44_command_topic_acceptable(protocol44, "/cmd_vel"));
  EXPECT_FALSE(
    washbot::protocol44_command_topic_acceptable(protocol44, "/cmd_vel_selected"));
  EXPECT_FALSE(
    washbot::protocol44_command_topic_acceptable(protocol44, "/cmd_vel_collision_safe"));
  EXPECT_FALSE(
    washbot::protocol44_command_topic_acceptable(protocol44, "/base/cmd_motion"));
}

TEST(ProtocolProfile, ClassifiesModularSequenceBoundaries)
{
  using washbot::SequenceRelation;
  EXPECT_EQ(
    washbot::compare_modular_sequence(0U, 0U),
    SequenceRelation::Duplicate);
  EXPECT_EQ(
    washbot::compare_modular_sequence(1U, 0U),
    SequenceRelation::Newer);
  EXPECT_EQ(
    washbot::compare_modular_sequence(32767U, 0U),
    SequenceRelation::Newer);
  EXPECT_EQ(
    washbot::compare_modular_sequence(32768U, 0U),
    SequenceRelation::Older);
  EXPECT_EQ(
    washbot::compare_modular_sequence(65535U, 0U),
    SequenceRelation::Older);
  EXPECT_EQ(
    washbot::compare_modular_sequence(0U, 65535U),
    SequenceRelation::Newer);
}

TEST(ProtocolProfile, SequenceTrackerRejectsDuplicateAndOldFrames)
{
  washbot::SequenceTracker tracker;
  EXPECT_EQ(tracker.accept(65535U), washbot::SequenceTracker::Result::Accepted);
  EXPECT_EQ(tracker.accept(65535U), washbot::SequenceTracker::Result::Duplicate);
  EXPECT_EQ(tracker.accept(0U), washbot::SequenceTracker::Result::Accepted);
  EXPECT_EQ(tracker.accept(65535U), washbot::SequenceTracker::Result::Old);
  EXPECT_TRUE(tracker.initialized());
  EXPECT_EQ(tracker.last(), 0U);

  tracker.reset();
  EXPECT_FALSE(tracker.initialized());
  EXPECT_EQ(tracker.accept(32768U), washbot::SequenceTracker::Result::Accepted);
}

TEST(ProtocolProfile, TxSequencesAreIndependentPerMessageType)
{
  constexpr uint8_t cmd_vel = 0x01U;
  constexpr uint8_t set_param = 0x10U;
  washbot::TxSequenceRegistry sequences(65535U);

  EXPECT_EQ(sequences.next(cmd_vel), 65535U);
  EXPECT_EQ(sequences.next(cmd_vel), 0U);
  EXPECT_EQ(sequences.next(set_param), 65535U);
  EXPECT_EQ(sequences.peek_next(cmd_vel), 1U);
  EXPECT_EQ(sequences.peek_next(set_param), 0U);

  sequences.reset(set_param, 42U);
  EXPECT_EQ(sequences.next(set_param), 42U);
  EXPECT_EQ(sequences.next(cmd_vel), 1U);
}

TEST(ProtocolProfile, RxSequencesAreIndependentPerMessageType)
{
  constexpr uint8_t base_state = 0x02U;
  constexpr uint8_t ultrasonic_state = 0x03U;
  washbot::RxSequenceRegistry sequences;

  EXPECT_EQ(
    sequences.accept(base_state, 100U),
    washbot::SequenceTracker::Result::Accepted);
  EXPECT_EQ(
    sequences.accept(base_state, 100U),
    washbot::SequenceTracker::Result::Duplicate);
  EXPECT_EQ(
    sequences.accept(ultrasonic_state, 100U),
    washbot::SequenceTracker::Result::Accepted);
  EXPECT_EQ(
    sequences.accept(base_state, 99U),
    washbot::SequenceTracker::Result::Old);

  sequences.reset(base_state);
  EXPECT_EQ(
    sequences.accept(base_state, 99U),
    washbot::SequenceTracker::Result::Accepted);
  EXPECT_EQ(
    sequences.accept(ultrasonic_state, 100U),
    washbot::SequenceTracker::Result::Duplicate);
}

TEST(ProtocolProfile, PreUltrasonicProfilesIgnoreOnlyUltrasonicStartupFlags)
{
  constexpr uint32_t common_mask = 0xFFFFFFFFU;
  constexpr uint32_t estop = uint32_t{1} << 3U;
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");

  const uint32_t protocol42_mask =
    washbot::startup_blocking_mask_for_profile(protocol42, common_mask);
  EXPECT_EQ(protocol42_mask & washbot::kProtocolUltrasonicStatusMask, 0U);
  EXPECT_NE(protocol42_mask & estop, 0U);
  EXPECT_EQ(
    washbot::startup_blocking_mask_for_profile(protocol43, common_mask),
    common_mask);
}

TEST(ProtocolProfile, Protocol43AutonomousUltrasonicBlockClosesSession)
{
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");

  EXPECT_FALSE(washbot::protocol43_should_close_session(
      protocol42, true, 0x01U, 0x00U));
  EXPECT_FALSE(washbot::protocol43_should_close_session(
      protocol43, true, 0x00U, 0x00U));
  EXPECT_TRUE(washbot::protocol43_should_close_session(
      protocol43, true, 0x01U, 0x00U));
  EXPECT_TRUE(washbot::protocol43_should_close_session(
      protocol43, true, 0x00U, 0x04U));
  EXPECT_FALSE(washbot::protocol43_should_close_session(
      protocol43, false, 0x01U, 0x04U));
}

TEST(ProtocolProfile, Protocol43MaintenanceAllowsOnlyRecentDegradedSession)
{
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");

  EXPECT_TRUE(washbot::ultrasonic_session_acceptable(
      protocol42, true, false, false, true));
  EXPECT_FALSE(washbot::ultrasonic_session_acceptable(
      protocol43, true, true, false, false));
  EXPECT_FALSE(washbot::ultrasonic_session_acceptable(
      protocol43, true, true, true, true));
  EXPECT_TRUE(washbot::ultrasonic_session_acceptable(
      protocol43, false, true, false, true));
  EXPECT_FALSE(washbot::ultrasonic_session_acceptable(
      protocol43, false, false, false, false));
}

TEST(ProtocolProfile, Protocol43MaintenanceEnforcesFixedLowSpeedLimits)
{
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");

  EXPECT_TRUE(washbot::protocol43_maintenance_speed_limits_acceptable(
      protocol43, false, 0.05, 0.10));
  EXPECT_FALSE(washbot::protocol43_maintenance_speed_limits_acceptable(
      protocol43, false, 0.051, 0.10));
  EXPECT_FALSE(washbot::protocol43_maintenance_speed_limits_acceptable(
      protocol43, false, 0.05, 0.101));
  EXPECT_TRUE(washbot::protocol43_maintenance_speed_limits_acceptable(
      protocol43, true, 0.30, 0.60));
  EXPECT_TRUE(washbot::protocol43_maintenance_speed_limits_acceptable(
      protocol42, false, 1.00, 0.60));
}

TEST(ProtocolProfile, Protocol43CommandGateIsDirectionSpecific)
{
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");

  EXPECT_EQ(washbot::protocol43_command_sensor_mask(50, 0), 0x03U);
  EXPECT_EQ(washbot::protocol43_command_sensor_mask(-50, 0), 0x0CU);
  EXPECT_EQ(washbot::protocol43_command_sensor_mask(0, 100), 0x0FU);
  EXPECT_EQ(washbot::protocol43_command_sensor_mask(50, 100), 0x0FU);
  EXPECT_EQ(washbot::protocol43_command_sensor_mask(0, 0), 0x00U);

  EXPECT_TRUE(washbot::protocol43_command_blocked(
      protocol43, 50, 0, 0x00U, 0x01U));
  EXPECT_FALSE(washbot::protocol43_command_blocked(
      protocol43, -50, 0, 0x00U, 0x01U));
  EXPECT_TRUE(washbot::protocol43_command_blocked(
      protocol43, -50, 0, 0x04U, 0x00U));
  EXPECT_FALSE(washbot::protocol43_command_blocked(
      protocol43, 50, 0, 0x04U, 0x00U));
  EXPECT_TRUE(washbot::protocol43_command_blocked(
      protocol43, 0, -100, 0x00U, 0x08U));
  EXPECT_FALSE(washbot::protocol43_command_blocked(
      protocol42, 50, 0, 0x03U, 0x0CU));
}

TEST(ProtocolProfile, Protocol43HostInterlockTracksNewBitsAndDirectionalRelease)
{
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");
  washbot::Protocol43HostInterlock interlock;

  EXPECT_FALSE(interlock.update(0x00U, 0x00U));
  EXPECT_TRUE(interlock.update(0x01U, 0x00U));
  EXPECT_FALSE(interlock.update(0x01U, 0x00U));
  EXPECT_EQ(interlock.stop_mask(), 0x01U);
  EXPECT_TRUE(interlock.command_blocked(protocol43, 50, 0));
  EXPECT_FALSE(interlock.command_blocked(protocol43, -50, 0));

  EXPECT_TRUE(interlock.update(0x05U, 0x00U));
  EXPECT_TRUE(interlock.command_blocked(protocol43, -50, 0));
  EXPECT_TRUE(interlock.command_blocked(protocol43, 0, 100));

  EXPECT_FALSE(interlock.update(0x00U, 0x00U));
  EXPECT_EQ(interlock.blocked_mask(), 0x00U);
  EXPECT_FALSE(interlock.command_blocked(protocol43, 50, 0));
}

TEST(ProtocolProfile, Protocol43HostInterlockIncludesSensorFaults)
{
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");
  washbot::Protocol43HostInterlock interlock;

  EXPECT_TRUE(interlock.update(0x00U, 0x08U));
  EXPECT_EQ(interlock.fault_mask(), 0x08U);
  EXPECT_TRUE(interlock.command_blocked(protocol43, 0, -100));
  EXPECT_FALSE(interlock.command_blocked(protocol43, 50, 0));
  EXPECT_TRUE(interlock.command_blocked(protocol43, -50, 0));
}

TEST(ProtocolProfile, Protocol43HostInterlockCombinesStopFaultAndNewEdges)
{
  const auto protocol42 = washbot::protocol_profile_from_version("4.2");
  const auto protocol43 = washbot::protocol_profile_from_version("4.3");
  washbot::Protocol43HostInterlock interlock;

  EXPECT_TRUE(interlock.update(0x01U, 0x04U));
  EXPECT_EQ(interlock.stop_mask(), 0x01U);
  EXPECT_EQ(interlock.fault_mask(), 0x04U);
  EXPECT_EQ(interlock.blocked_mask(), 0x05U);
  EXPECT_TRUE(interlock.command_blocked(protocol43, 50, 0));
  EXPECT_TRUE(interlock.command_blocked(protocol43, -50, 0));
  EXPECT_TRUE(interlock.command_blocked(protocol43, 0, 100));
  EXPECT_FALSE(interlock.command_blocked(protocol42, 50, 0));

  EXPECT_FALSE(interlock.update(0x01U, 0x04U));
  EXPECT_TRUE(interlock.update(0x01U, 0x0CU));
  EXPECT_FALSE(interlock.update(0x00U, 0x0CU));
  EXPECT_TRUE(interlock.update(0x02U, 0x0CU));

  EXPECT_FALSE(interlock.update(0x00U, 0x00U));
  EXPECT_TRUE(interlock.update(0x01U, 0x00U));
  EXPECT_TRUE(interlock.update(0x00U, 0x04U));
  EXPECT_EQ(interlock.stop_mask(), 0x00U);
  EXPECT_EQ(interlock.fault_mask(), 0x04U);
}

TEST(Protocol42Odometry, Protocol41StageSemanticsStayInvalid)
{
  auto state = odometry_sample(100U);
  state.status_flags = washbot::kProtocolStatusOdomInvalid;
  EXPECT_TRUE(washbot::protocol41_invalid_odometry_semantics(state));
  state.status_flags = 0U;
  EXPECT_FALSE(washbot::protocol41_invalid_odometry_semantics(state));
  state.status_flags = washbot::kProtocolStatusOdomInvalid;
  state.x_mm = 1;
  EXPECT_FALSE(washbot::protocol41_invalid_odometry_semantics(state));
}

TEST(Protocol42Odometry, RequiresContinuousValidStatesAndStopsOnInvalid)
{
  washbot::Protocol42OdometryValidator validator;
  EXPECT_FALSE(validator.observe(odometry_sample(100U)).publish_odometry);
  EXPECT_FALSE(validator.observe(odometry_sample(150U)).publish_odometry);
  EXPECT_TRUE(validator.observe(odometry_sample(200U)).publish_odometry);

  auto invalid = odometry_sample(250U);
  invalid.status_flags |= washbot::kProtocolStatusOdomInvalid;
  const auto decision = validator.observe(invalid);
  EXPECT_FALSE(decision.publish_odometry);
  EXPECT_EQ(decision.state, washbot::OdometryValidityState::Lost);
}

TEST(Protocol42Odometry, FaultSuppressesOdometryAndRecoveryRevalidates)
{
  washbot::Protocol42OdometryValidator validator;
  validator.observe(odometry_sample(100U));
  validator.observe(odometry_sample(150U));
  ASSERT_TRUE(validator.observe(odometry_sample(200U)).publish_odometry);

  auto fault = odometry_sample(250U);
  fault.status_flags |= washbot::kProtocolStatusRightDriverFault;
  EXPECT_TRUE(validator.observe(fault).fault_active);
  EXPECT_FALSE(validator.observe(odometry_sample(300U)).publish_odometry);
  EXPECT_FALSE(validator.observe(odometry_sample(350U)).publish_odometry);
  EXPECT_TRUE(validator.observe(odometry_sample(400U)).publish_odometry);
}

TEST(Protocol42Odometry, DetectsFixedBootIdRestartAndTickReset)
{
  washbot::Protocol42OdometryValidator validator;
  validator.observe(odometry_sample(1000U, 2000, 2000));
  validator.observe(odometry_sample(1050U, 2010, 2010));
  ASSERT_TRUE(validator.observe(odometry_sample(1100U, 2020, 2020)).publish_odometry);
  const auto stamp_reset = validator.observe(odometry_sample(20U, 0, 0));
  EXPECT_TRUE(stamp_reset.reset_detected);
  EXPECT_EQ(stamp_reset.state, washbot::OdometryValidityState::ResetDetected);

  washbot::Protocol42OdometryValidator tick_validator;
  auto first = odometry_sample(100U, 2000, 2000);
  first.x_mm = 100;
  auto second = odometry_sample(150U, 2010, 2010);
  second.x_mm = 100;
  auto third = odometry_sample(200U, 2020, 2020);
  third.x_mm = 100;
  tick_validator.observe(first);
  tick_validator.observe(second);
  ASSERT_TRUE(tick_validator.observe(third).publish_odometry);
  const auto tick_reset = tick_validator.observe(odometry_sample(250U, 0, 0));
  EXPECT_TRUE(tick_reset.reset_detected);
  EXPECT_EQ(tick_reset.reason, "ticks_reset");
}

TEST(Protocol42Odometry, AcceptsUint32TimestampWrapAndExtendedTicks)
{
  washbot::Protocol42OdometryValidator validator;
  EXPECT_FALSE(validator.observe(
    odometry_sample(0xFFFFFFF0U, 2147483640LL, 2147483640LL)).publish_odometry);
  EXPECT_FALSE(validator.observe(
    odometry_sample(0x00000010U, 2147483660LL, 2147483660LL)).publish_odometry);
  EXPECT_TRUE(validator.observe(
    odometry_sample(0x00000040U, 2147483690LL, 2147483690LL)).publish_odometry);
}

TEST(Protocol42Odometry, DetectsPoseAndTickJumps)
{
  washbot::Protocol42OdometryValidator pose_validator;
  pose_validator.observe(odometry_sample(100U));
  auto pose_jump = odometry_sample(150U);
  pose_jump.x_mm = 251;
  EXPECT_EQ(
    pose_validator.observe(pose_jump).reason,
    "pose_jump");

  washbot::Protocol42OdometryValidator tick_validator;
  tick_validator.observe(odometry_sample(100U));
  EXPECT_EQ(
    tick_validator.observe(odometry_sample(150U, 1000001, 0)).reason,
    "tick_jump");
}

TEST(Protocol42Odometry, TimeoutClosesValidityAndRecoveryStartsFresh)
{
  washbot::Protocol42OdometryValidator validator;
  validator.observe(odometry_sample(100U));
  validator.observe(odometry_sample(150U));
  ASSERT_TRUE(validator.observe(odometry_sample(200U)).publish_odometry);
  validator.mark_state_timeout();
  EXPECT_EQ(validator.state(), washbot::OdometryValidityState::Lost);
  EXPECT_EQ(validator.last_reason(), "BASE_STATE_timeout");
  EXPECT_FALSE(validator.observe(odometry_sample(1000U)).publish_odometry);
  EXPECT_FALSE(validator.observe(odometry_sample(1050U)).publish_odometry);
  EXPECT_TRUE(validator.observe(odometry_sample(1100U)).publish_odometry);
}

TEST(Protocol42UdpPeer, ValidatesIpAndPortIndependently)
{
  constexpr uint32_t expected_ip = 0x01020304U;
  constexpr uint32_t other_ip = 0x05060708U;
  EXPECT_TRUE(washbot::udp_peer_matches(
    expected_ip, 20001U, expected_ip, 20001U, true, true));
  EXPECT_TRUE(washbot::udp_peer_matches(
    expected_ip, 20001U, expected_ip, 30000U, true, false));
  EXPECT_FALSE(washbot::udp_peer_matches(
    expected_ip, 20001U, other_ip, 20001U, true, false));
  EXPECT_FALSE(washbot::udp_peer_matches(
    expected_ip, 20001U, expected_ip, 30000U, false, true));
}

}  // namespace
