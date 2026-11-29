#include "washbot_base_driver/maintenance_transaction.hpp"

#include <array>
#include <stdexcept>
#include <thread>

namespace washbot
{
namespace
{

using protocol4::MaintenanceResultCode;
using protocol4::MessageType;
using protocol4::ParameterValueType;

constexpr std::array<ParameterRule, 20> kParameterRules{{
  {0x0001U, ParameterValueType::UInt32, 100U, 3000U, "wheel_track_mm"},
  {0x0002U, ParameterValueType::UInt32, 10000U, 1000000U, "left_wheel_radius_um"},
  {0x0003U, ParameterValueType::UInt32, 10000U, 1000000U, "right_wheel_radius_um"},
  {0x0004U, ParameterValueType::UInt32, 1U, 10000000U, "left_encoder_ticks_per_rev"},
  {0x0005U, ParameterValueType::UInt32, 1U, 10000000U, "right_encoder_ticks_per_rev"},
  {0x0006U, ParameterValueType::UInt32, 1U, 3000U, "max_linear_speed_mm_s"},
  {0x0007U, ParameterValueType::UInt32, 1U, 10000U, "max_angular_speed_mrad_s"},
  {0x0008U, ParameterValueType::UInt32, 1U, 30000U, "max_acceleration_mm_s2"},
  {0x0009U, ParameterValueType::UInt32, 1U, 30000U, "normal_deceleration_mm_s2"},
  {0x000AU, ParameterValueType::UInt32, 1U, 30000U, "quick_stop_deceleration_mm_s2"},
  {0x0010U, ParameterValueType::UInt32, 200U, 5000U, "ultrasonic_max_distance_mm"},
  {0x0011U, ParameterValueType::UInt32, 50U, 1000U, "hard_stop_distance_mm"},
  {0x0012U, ParameterValueType::UInt32, 0U, 1000U, "brake_delay_ms"},
  {0x0013U, ParameterValueType::UInt32, 100U, 5000U, "safe_brake_deceleration_mm_s2"},
  {0x0014U, ParameterValueType::UInt32, 0U, 2000U, "fixed_safety_margin_mm"},
  {0x0015U, ParameterValueType::UInt32, 0U, 3000U, "warning_buffer_mm"},
  {0x0016U, ParameterValueType::UInt32, 0U, 2000U, "recovery_hysteresis_mm"},
  {0x0017U, ParameterValueType::UInt32, 50U, 1000U, "ultrasonic_timeout_ms"},
  {0x0018U, ParameterValueType::UInt32, 50U, 3000U, "rotation_warning_distance_mm"},
  {0x0019U, ParameterValueType::UInt32, 50U, 2000U, "rotation_stop_distance_mm"},
}};

constexpr std::array<ParameterRule, 9> kProtocol5AdditionalParameterRules{{
  {0x001BU, ParameterValueType::UInt32, 0U, 50U, "ultrasonic_velocity_epsilon_mm_s"},
  {0x001CU, ParameterValueType::UInt32, 1U, 20U, "ultrasonic_fault_confirm_count"},
  {0x001DU, ParameterValueType::UInt32, 1U, 50U, "ultrasonic_recover_count"},
  {0x001EU, ParameterValueType::UInt32, 1U, 10U, "ultrasonic_stop_confirm_count"},
  {0x001FU, ParameterValueType::UInt32, 0U, 50U, "ultrasonic_angular_epsilon_mrad_s"},
  {0x0020U, ParameterValueType::UInt32, 1U, 65535U, "camera_level_pulse_us"},
  {0x0021U, ParameterValueType::UInt32, 1U, 65535U, "camera_down_pulse_us"},
  {0x0022U, ParameterValueType::UInt32, 100U, 10000U, "camera_settle_ms"},
  {0x0023U, ParameterValueType::UInt32, 20U, 1000U, "imu_component_timeout_ms"},
}};
constexpr ParameterRule kNearObstacleAngularSpeed{
  0x001AU, ParameterValueType::UInt32, 0U, 5000U,
  "near_obstacle_max_angular_speed_mrad_s"};

std::optional<std::size_t> request_sequence_index(MessageType type) noexcept
{
  switch (type) {
    case MessageType::SetParam:
      return 0U;
    case MessageType::GetParam:
      return 1U;
    case MessageType::ClearFault:
      return 2U;
    default:
      return std::nullopt;
  }
}

uint16_t next_nonzero(uint16_t value) noexcept
{
  value = static_cast<uint16_t>(value + 1U);
  return value == 0U ? 1U : value;
}

}  // namespace

MaintenanceTransactionManager::MaintenanceTransactionManager(
  MaintenanceManagerConfig config)
: config_(config), protocol5_(config.protocol5), protocol5_session_id_(config.protocol5_session_id)
{
  if (config_.response_timeout.count() <= 0 ||
      config_.retry_backoff.count() < 0 || config_.max_attempts == 0U)
  {
    throw std::invalid_argument("invalid maintenance transaction timing configuration");
  }
  const uint16_t initial_transaction_id =
    config_.initial_transaction_id == 0U ? 1U : config_.initial_transaction_id;
  next_transaction_ids_.fill(initial_transaction_id);
  const uint16_t initial_request_seq =
    config_.initial_request_seq == 0U ? 1U : config_.initial_request_seq;
  next_request_sequences_.fill(initial_request_seq);
  if (protocol5_ && protocol5_session_id_ == 0U) {
    throw std::invalid_argument("Protocol 5 maintenance session_id must be nonzero");
  }
  snapshot_.max_attempts = config_.max_attempts;
}

std::optional<uint16_t> MaintenanceTransactionManager::allocate_transaction_id(
  MessageType request_type)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const auto index = request_sequence_index(request_type);
  if (!index.has_value()) {
    return std::nullopt;
  }

  if (protocol5_) {
    if (protocol5_session_id_ == 0U) {
      return std::nullopt;
    }
    uint16_t candidate = next_request_sequences_[index.value()];
    const std::size_t search_limit =
      have_last_request_sequences_[index.value()] ? 32767U : 65535U;
    for (std::size_t searched = 0U; searched < search_limit; ++searched) {
      if (candidate != 0U &&
          (!have_last_request_sequences_[index.value()] ||
          compare_modular_sequence(candidate, last_request_sequences_[index.value()]) ==
          SequenceRelation::Newer)) {
        if (request_type == MessageType::ClearFault &&
            static_cast<uint16_t>(0xA55AU ^ protocol5_session_id_ ^ candidate) ==
            0xA55AU) {
          candidate = next_nonzero(candidate);
          continue;
        }
        const uint16_t transaction_id = static_cast<uint16_t>(protocol5_session_id_ ^ candidate);
        if (request_type == MessageType::ClearFault && transaction_id != 0U) {
          last_request_sequences_[index.value()] = candidate;
          have_last_request_sequences_[index.value()] = true;
          next_request_sequences_[index.value()] = next_nonzero(candidate);
          active_request_seq_ = candidate;
          return transaction_id;
        }
        if (transaction_id != 0U && !used_transaction_ids_.test(transaction_id)) {
          used_transaction_ids_.set(transaction_id);
          last_request_sequences_[index.value()] = candidate;
          have_last_request_sequences_[index.value()] = true;
          next_request_sequences_[index.value()] = next_nonzero(candidate);
          active_request_seq_ = candidate;
          return transaction_id;
        }
      }
      candidate = next_nonzero(candidate);
    }
    return std::nullopt;
  }

  uint16_t candidate = next_transaction_ids_[index.value()];
  const std::size_t search_limit =
    have_last_transaction_ids_[index.value()] ? 32767U : 65535U;
  for (std::size_t searched = 0U; searched < search_limit; ++searched) {
    if (!used_transaction_ids_.test(candidate)) {
      if (have_last_transaction_ids_[index.value()]) {
        const uint16_t delta = static_cast<uint16_t>(
          candidate - last_transaction_ids_[index.value()]);
        if (delta == 0U || delta >= 0x8000U) {
          return std::nullopt;
        }
      }
      used_transaction_ids_.set(candidate);
      last_transaction_ids_[index.value()] = candidate;
      have_last_transaction_ids_[index.value()] = true;
      next_transaction_ids_[index.value()] = next_nonzero(candidate);
      return candidate;
    }
    candidate = next_nonzero(candidate);
  }
  return std::nullopt;
}

std::vector<uint8_t> MaintenanceTransactionManager::encode_request(
  const MaintenanceRequest &request, uint16_t transaction_id) const
{
  if (protocol5_) {
    const uint16_t request_seq = active_request_seq_;
    if (request_seq == 0U || protocol5_session_id_ == 0U) {
      throw std::invalid_argument("Protocol 5 maintenance session is not active");
    }
    switch (request.type) {
      case MessageType::SetParam: {
        protocol5::SetParam p5;
        p5.transaction_id = transaction_id;
        p5.param_id = request.param_id;
        p5.value_type = static_cast<uint8_t>(request.value_type);
        p5.persist = request.persist ? 1U : 0U;
        p5.value_bits = request.value_bits;
        return protocol5::encode_set_param(request_seq, protocol5_session_id_, p5);
      }
      case MessageType::GetParam: {
        protocol5::GetParam p5;
        p5.transaction_id = transaction_id;
        p5.param_id = request.param_id;
        return protocol5::encode_get_param(request_seq, protocol5_session_id_, p5);
      }
      case MessageType::ClearFault: {
        protocol5::ClearFault p5;
        p5.fault_mask = request.fault_mask;
        p5.confirm_code = static_cast<uint16_t>(0xA55AU ^ protocol5_session_id_ ^ request_seq);
        return protocol5::encode_clear_fault(request_seq, protocol5_session_id_, p5);
      }
      default:
        throw std::invalid_argument("unsupported maintenance request type");
    }
  }

  switch (request.type) {
    case MessageType::SetParam:
      return protocol4::encode_set_param(
        transaction_id, transaction_id, request.param_id,
        static_cast<uint8_t>(request.value_type), request.persist,
        request.value_bits);
    case MessageType::GetParam:
      return protocol4::encode_get_param(
        transaction_id, transaction_id, request.param_id);
    case MessageType::ClearFault:
      return protocol4::encode_clear_fault(transaction_id, request.fault_mask);
    default:
      throw std::invalid_argument("unsupported maintenance request type");
  }
}

MaintenanceOutcome MaintenanceTransactionManager::finish_locked(
  MaintenanceState state, const std::string &message)
{
  snapshot_.state = state;
  snapshot_.active = false;
  snapshot_.message = message;
  if (state == MaintenanceState::Succeeded) {
    ++snapshot_.completed_transactions;
  } else {
    ++snapshot_.failed_transactions;
  }
  MaintenanceOutcome outcome;
  outcome.success = state == MaintenanceState::Succeeded;
  outcome.transaction_id = snapshot_.transaction_id;
  outcome.request_seq = snapshot_.request_seq;
  outcome.attempts = snapshot_.attempt;
  outcome.result_code = response_.result_code;
  outcome.error_code = response_.error_code;
  outcome.parameter_version = response_.parameter_version;
  outcome.has_report = report_available_;
  outcome.report = report_;
  outcome.message = message;
  return outcome;
}

MaintenanceOutcome MaintenanceTransactionManager::execute(
  const MaintenanceRequest &request, const SendCallback &send)
{
  std::unique_lock<std::mutex> operation_lock(operation_mutex_, std::try_to_lock);
  if (!operation_lock.owns_lock()) {
    MaintenanceOutcome outcome;
    outcome.message = "another maintenance transaction is active";
    return outcome;
  }
  const auto allocated_transaction_id = allocate_transaction_id(request.type);
  if (!allocated_transaction_id.has_value()) {
    MaintenanceOutcome outcome;
    outcome.message =
      "no safe maintenance transaction ID remains; establish a new session";
    return outcome;
  }
  const uint16_t transaction_id = allocated_transaction_id.value();
  const std::vector<uint8_t> frame = encode_request(request, transaction_id);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_.state = MaintenanceState::WaitingAck;
    snapshot_.active = true;
    snapshot_.transaction_id = transaction_id;
    snapshot_.request_seq = protocol5_ ? active_request_seq_ : transaction_id;
    snapshot_.request_type = request.type;
    snapshot_.param_id = request.param_id;
    snapshot_.attempt = 0U;
    snapshot_.result_code = 0U;
    snapshot_.error_code = 0U;
    snapshot_.parameter_version = 0U;
    snapshot_.message = "waiting for ACK/NACK";
    response_available_ = false;
    report_available_ = false;
    report_rejected_ = false;
    cancelled_ = false;
    report_rejection_reason_.clear();
    response_ = {};
    report_ = {};
  }

  for (uint8_t attempt = 1U; attempt <= config_.max_attempts; ++attempt) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      snapshot_.attempt = attempt;
      if (attempt > 1U) {
        ++snapshot_.retries;
      }
    }
    if (!send(frame)) {
      if (attempt < config_.max_attempts) {
        std::this_thread::sleep_for(config_.retry_backoff);
        continue;
      }
      std::lock_guard<std::mutex> lock(mutex_);
      return finish_locked(MaintenanceState::Failed, "transport send failed");
    }

    std::unique_lock<std::mutex> lock(mutex_);
    const bool response_received = condition_.wait_for(
      lock, config_.response_timeout,
      [this]() {return response_available_ || cancelled_;});
    if (cancelled_) {
      return finish_locked(MaintenanceState::Cancelled, snapshot_.message);
    }
    if (!response_received) {
      if (attempt < config_.max_attempts) {
        lock.unlock();
        std::this_thread::sleep_for(config_.retry_backoff);
        continue;
      }
      return finish_locked(MaintenanceState::Failed, "ACK/NACK timeout");
    }

    snapshot_.result_code = static_cast<uint8_t>(response_.result_code);
    snapshot_.error_code = response_.error_code;
    snapshot_.parameter_version = response_.parameter_version;
    if (response_.result_code != MaintenanceResultCode::Success) {
      if (response_.result_code == MaintenanceResultCode::BusyRetryable &&
          attempt < config_.max_attempts)
      {
        response_available_ = false;
        lock.unlock();
        std::this_thread::sleep_for(config_.retry_backoff);
        continue;
      }
      return finish_locked(MaintenanceState::Failed, "lower controller returned NACK");
    }

    const bool requires_report = request.type == MessageType::GetParam ||
      (protocol5_ && request.type == MessageType::SetParam);
    if (!requires_report) {
      return finish_locked(MaintenanceState::Succeeded, "ACK confirmed");
    }
    snapshot_.state = MaintenanceState::WaitingReport;
    snapshot_.message = "waiting for PARAM_REPORT";
    if (report_rejected_) {
      return finish_locked(MaintenanceState::Failed, report_rejection_reason_);
    }
    if (!report_available_) {
      const bool report_received = condition_.wait_for(
        lock, config_.response_timeout,
        [this]() {return report_available_ || report_rejected_ || cancelled_;});
      if (cancelled_) {
        return finish_locked(MaintenanceState::Cancelled, snapshot_.message);
      }
      if (report_rejected_) {
        return finish_locked(MaintenanceState::Failed, report_rejection_reason_);
      }
      if (!report_received) {
        if (attempt < config_.max_attempts) {
          lock.unlock();
          std::this_thread::sleep_for(config_.retry_backoff);
          continue;
        }
        return finish_locked(MaintenanceState::Failed, "PARAM_REPORT timeout");
      }
    }
    if (!protocol5_ && report_.parameter_version != response_.parameter_version) {
      return finish_locked(
        MaintenanceState::Failed, "ACK and PARAM_REPORT version mismatch");
    }
    return finish_locked(MaintenanceState::Succeeded, "ACK and PARAM_REPORT confirmed");
  }

  std::lock_guard<std::mutex> lock(mutex_);
  return finish_locked(MaintenanceState::Failed, "maintenance retry limit reached");
}

bool MaintenanceTransactionManager::handle_response(const protocol4::Frame &frame)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!snapshot_.active) {
    ++snapshot_.late_or_mismatched_responses;
    return false;
  }
  if (protocol5_) {
    if (frame.type == MessageType::ParamReport) {
      protocol5::ParamReport p5_report;
      const auto decode_error = protocol5::decode_param_report(frame, p5_report);
      if (decode_error != protocol5::PayloadDecodeError::None ||
          p5_report.transaction_id != snapshot_.transaction_id ||
          (snapshot_.request_type != MessageType::GetParam &&
           snapshot_.request_type != MessageType::SetParam) ||
          p5_report.param_id != snapshot_.param_id || report_available_) {
        ++snapshot_.late_or_mismatched_responses;
        return false;
      }
      protocol4::ParamReport report;
      report.transaction_id = p5_report.transaction_id;
      report.param_id = p5_report.param_id;
      report.value_type = static_cast<protocol4::ParameterValueType>(p5_report.value_type);
      report.source = (p5_report.flags & 0x01U) != 0U ?
        protocol4::ParameterSource::Flash : protocol4::ParameterSource::Runtime;
      report.persisted = (p5_report.flags & 0x01U) != 0U;
      report.value_bits = p5_report.value_bits;
      report.parameter_version = 0U;
      std::string reason;
      if (!validate_protocol5_parameter_report_schema(report, reason)) {
        report_rejected_ = true;
        report_rejection_reason_ = "invalid PARAM_REPORT schema: " + reason;
        condition_.notify_all();
        return false;
      }
      report_ = report;
      protocol5_report_ = p5_report;
      report_available_ = true;
      condition_.notify_all();
      return true;
    }
    protocol5::TransactionResponse p5_response;
    if (protocol5::decode_transaction_response(frame, p5_response) !=
        protocol5::PayloadDecodeError::None ||
        p5_response.request_seq != snapshot_.request_seq ||
        p5_response.request_type != static_cast<uint8_t>(snapshot_.request_type) ||
        p5_response.context_id != (snapshot_.request_type == MessageType::ClearFault ? protocol5_session_id_ : snapshot_.transaction_id) ||
        (p5_response.result_code == protocol5::ResultCode::Accepted &&
        ((snapshot_.request_type == MessageType::ClearFault && p5_response.detail != 0U) ||
        ((snapshot_.request_type == MessageType::SetParam || snapshot_.request_type == MessageType::GetParam) &&
        p5_response.detail != snapshot_.param_id)))) {
      ++snapshot_.late_or_mismatched_responses;
      return false;
    }
    protocol5_response_ = p5_response;
    response_.transaction_id = snapshot_.transaction_id;
    response_.request_type = snapshot_.request_type;
    response_.result_code = static_cast<MaintenanceResultCode>(
      static_cast<uint8_t>(p5_response.result_code));
    response_.error_code = p5_response.detail;
    response_.parameter_version = 0U;
    response_available_ = true;
    condition_.notify_all();
    return true;
  }
  if (frame.type == MessageType::ParamReport) {
    protocol4::ParamReport report;
    if (!protocol4::decode_param_report(frame, report) ||
        snapshot_.request_type != MessageType::GetParam ||
        !response_available_ || response_.result_code != MaintenanceResultCode::Success ||
        report_available_ || report.transaction_id != snapshot_.transaction_id ||
        report.param_id != snapshot_.param_id) {
      ++snapshot_.late_or_mismatched_responses;
      return false;
    }
    std::string reason;
    if (!validate_parameter_report_schema(report, reason)) {
      report_rejected_ = true;
      report_rejection_reason_ = "invalid PARAM_REPORT schema: " + reason;
      condition_.notify_all();
      return false;
    }
    report_ = report;
    report_available_ = true;
    condition_.notify_all();
    return true;
  }
  protocol4::MaintenanceResponse response;
  if (!protocol4::decode_maintenance_response(frame, response) ||
      response.transaction_id != snapshot_.transaction_id ||
      response.request_type != snapshot_.request_type) {
    ++snapshot_.late_or_mismatched_responses;
    return false;
  }
  response_ = response;
  response_available_ = true;
  condition_.notify_all();
  return true;
}

void MaintenanceTransactionManager::set_protocol5_session(uint16_t session_id)
{
  if (!protocol5_ || session_id == 0U) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (protocol5_session_id_ == session_id) {
    return;
  }
  protocol5_session_id_ = session_id;
  used_transaction_ids_.reset();
  have_last_request_sequences_.fill(false);
  last_request_sequences_.fill(0U);
  active_request_seq_ = 0U;
  if (snapshot_.active) {
    cancelled_ = true;
    snapshot_.message = "Protocol 5 session changed";
    condition_.notify_all();
  }
}

void MaintenanceTransactionManager::cancel(const std::string &reason)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!snapshot_.active) {
    return;
  }
  cancelled_ = true;
  snapshot_.state = MaintenanceState::Cancelled;
  snapshot_.message = reason;
  condition_.notify_all();
}

MaintenanceSnapshot MaintenanceTransactionManager::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return snapshot_;
}

const ParameterRule *find_protocol5_parameter_rule(uint16_t param_id) noexcept
{
  const ParameterRule *base_rule = find_parameter_rule(param_id);
  if (base_rule != nullptr) {
    return base_rule;
  }
  for (const auto &rule : kProtocol5AdditionalParameterRules) {
    if (rule.param_id == param_id) {
      return &rule;
    }
  }
  return nullptr;
}

const ParameterRule *find_parameter_rule(uint16_t param_id) noexcept
{
  for (const auto &rule : kParameterRules) {
    if (rule.param_id == param_id) {
      return &rule;
    }
  }
  if (param_id == kNearObstacleAngularSpeed.param_id) {
    return &kNearObstacleAngularSpeed;
  }
  return nullptr;
}

bool validate_parameter_value(
  uint16_t param_id, ParameterValueType value_type,
  uint32_t value_bits, std::string &reason)
{
  const ParameterRule *rule = find_parameter_rule(param_id);
  if (rule == nullptr) {
    reason = "param_id is not in the signed Protocol 4 parameter whitelist";
    return false;
  }
  if (value_type != rule->value_type) {
    reason = std::string(rule->name) + " requires uint32";
    return false;
  }
  if (value_bits < rule->minimum_bits || value_bits > rule->maximum_bits) {
    reason = std::string(rule->name) + " is outside host guardrail range";
    return false;
  }
  reason = "ok";
  return true;
}

bool validate_protocol5_parameter_value(
  uint16_t param_id, ParameterValueType value_type, uint32_t value_bits,
  std::string &reason)
{
  const ParameterRule *rule = find_protocol5_parameter_rule(param_id);
  if (rule == nullptr) { reason = "unknown Protocol 5 parameter"; return false; }
  if (value_type != rule->value_type) { reason = std::string(rule->name) + " requires uint32"; return false; }
  if (value_bits < rule->minimum_bits || value_bits > rule->maximum_bits) { reason = std::string(rule->name) + " is outside Protocol 5 range"; return false; }
  reason = "ok";
  return true;
}

bool validate_parameter_report_schema(
  const protocol4::ParamReport &report, std::string &reason)
{
  const ParameterRule *rule = find_parameter_rule(report.param_id);
  if (rule == nullptr) {
    reason = "param_id is not in the signed Protocol 4 parameter whitelist";
    return false;
  }
  if (report.value_type != rule->value_type) {
    reason = std::string(rule->name) + " PARAM_REPORT value_type mismatch";
    return false;
  }
  reason = "ok";
  return true;
}

bool validate_protocol5_parameter_report_schema(
  const protocol4::ParamReport &report, std::string &reason)
{
  const ParameterRule *rule = find_protocol5_parameter_rule(report.param_id);
  if (rule == nullptr) {
    reason = "param_id is not in the Protocol 5 parameter whitelist";
    return false;
  }
  if (report.value_type != rule->value_type) {
    reason = std::string(rule->name) + " PARAM_REPORT value_type mismatch";
    return false;
  }
  reason = "ok";
  return true;
}

bool validate_set_readback(
  const protocol4::ParamReport &report, uint16_t expected_param_id,
  ParameterValueType expected_value_type, uint32_t expected_value_bits,
  uint32_t expected_parameter_version, bool require_persisted,
  bool require_flash_source, std::string &reason, bool protocol5)
{
  if (!(protocol5 ? validate_protocol5_parameter_report_schema(report, reason) :
      validate_parameter_report_schema(report, reason))) {
    return false;
  }
  if (report.param_id != expected_param_id) {
    reason = "PARAM_REPORT param_id does not match SET request";
    return false;
  }
  if (report.value_type != expected_value_type ||
      report.value_bits != expected_value_bits ||
      report.parameter_version != expected_parameter_version)
  {
    reason = "PARAM_REPORT value, type, or version does not match SET ACK";
    return false;
  }
  if (require_persisted && !report.persisted) {
    reason = "PARAM_REPORT does not confirm persisted storage";
    return false;
  }
  if (require_flash_source &&
      report.source != protocol4::ParameterSource::Flash)
  {
    reason = "post-reboot PARAM_REPORT source is not FLASH";
    return false;
  }
  reason = "ok";
  return true;
}

ClearFaultVerification evaluate_clear_fault_state(
  const protocol4::BaseState &state, uint64_t state_generation,
  uint64_t generation_after_ack, uint16_t expected_boot_id,
  uint32_t requested_fault_mask) noexcept
{
  if (state.boot_id != expected_boot_id) {
    return ClearFaultVerification::BootChanged;
  }
  if (state_generation <= generation_after_ack) {
    return ClearFaultVerification::WaitingForFreshState;
  }
  if ((state.status_flags & requested_fault_mask) == 0U) {
    return ClearFaultVerification::Verified;
  }
  return ClearFaultVerification::FaultStillActive;
}

uint32_t clearable_fault_mask() noexcept
{
  return (uint32_t{1} << 7U) |
         (uint32_t{1} << 8U) |
         (uint32_t{1} << 9U) |
         (uint32_t{1} << 10U) |
         (uint32_t{1} << 11U) |
         (uint32_t{1} << 12U) |
         (uint32_t{1} << 13U) |
         (uint32_t{1} << 20U);
}

uint32_t protocol5_clearable_fault_mask() noexcept
{
  return (uint32_t{1} << 0U) |
         (uint32_t{1} << 1U) |
         (uint32_t{1} << 2U) |
         (uint32_t{1} << 3U) |
         (uint32_t{1} << 4U) |
         (uint32_t{1} << 5U) |
         (uint32_t{1} << 6U) |
         (uint32_t{1} << 7U) |
         (uint32_t{1} << 8U) |
         (uint32_t{1} << 9U) |
         (uint32_t{1} << 10U);
}

const char *maintenance_state_name(MaintenanceState state) noexcept
{
  switch (state) {
    case MaintenanceState::Idle:
      return "IDLE";
    case MaintenanceState::WaitingAck:
      return "WAITING_ACK";
    case MaintenanceState::WaitingReport:
      return "WAITING_REPORT";
    case MaintenanceState::Succeeded:
      return "SUCCEEDED";
    case MaintenanceState::Failed:
      return "FAILED";
    case MaintenanceState::Cancelled:
      return "CANCELLED";
  }
  return "UNKNOWN";
}

}  // namespace washbot
