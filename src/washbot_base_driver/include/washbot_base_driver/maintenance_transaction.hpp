#pragma once

#include <array>
#include <bitset>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "washbot_base_driver/protocol4.hpp"
#include "washbot_base_driver/protocol5.hpp"
#include "washbot_base_driver/protocol_profile.hpp"

namespace washbot
{

enum class MaintenanceState : uint8_t
{
  Idle = 0,
  WaitingAck = 1,
  WaitingReport = 2,
  Succeeded = 3,
  Failed = 4,
  Cancelled = 5,
};

struct MaintenanceRequest
{
  uint16_t session_id{0};
  uint16_t request_seq{0};
  protocol4::MessageType type{protocol4::MessageType::GetParam};
  uint16_t param_id{0};
  protocol4::ParameterValueType value_type{
    protocol4::ParameterValueType::UInt32};
  bool persist{false};
  uint32_t value_bits{0};
  uint32_t fault_mask{0};
};

struct MaintenanceOutcome
{
  uint16_t request_seq{0};
  bool success{false};
  uint16_t transaction_id{0};
  uint8_t attempts{0};
  protocol4::MaintenanceResultCode result_code{
    protocol4::MaintenanceResultCode::Rejected};
  uint16_t error_code{0};
  uint32_t parameter_version{0};
  bool has_report{false};
  protocol4::ParamReport report;
  std::string message;
};

struct MaintenanceSnapshot
{
  uint16_t request_seq{0};
  MaintenanceState state{MaintenanceState::Idle};
  bool active{false};
  uint16_t transaction_id{0};
  protocol4::MessageType request_type{protocol4::MessageType::GetParam};
  uint16_t param_id{0};
  uint8_t attempt{0};
  uint8_t max_attempts{0};
  uint8_t result_code{0};
  uint16_t error_code{0};
  uint32_t parameter_version{0};
  uint64_t completed_transactions{0};
  uint64_t failed_transactions{0};
  uint64_t retries{0};
  uint64_t late_or_mismatched_responses{0};
  std::string message;
};

struct MaintenanceManagerConfig
{
  std::chrono::milliseconds response_timeout{250};
  std::chrono::milliseconds retry_backoff{50};
  uint8_t max_attempts{3};
  uint16_t initial_transaction_id{1};
  bool protocol5{false};
  uint16_t protocol5_session_id{0};
  uint16_t initial_request_seq{1};
};

struct ParameterRule
{
  uint16_t param_id;
  protocol4::ParameterValueType value_type;
  uint32_t minimum_bits;
  uint32_t maximum_bits;
  const char *name;
};

enum class ClearFaultVerification : uint8_t
{
  WaitingForFreshState = 0,
  FaultStillActive = 1,
  Verified = 2,
  BootChanged = 3,
};

class MaintenanceTransactionManager
{
public:
  using SendCallback = std::function<bool(const std::vector<uint8_t> &)>;

  explicit MaintenanceTransactionManager(
    MaintenanceManagerConfig config = MaintenanceManagerConfig{});

  MaintenanceOutcome execute(
    const MaintenanceRequest &request, const SendCallback &send);
  bool handle_response(const protocol4::Frame &frame);
  void set_protocol5_session(uint16_t session_id);
  void cancel(const std::string &reason);
  MaintenanceSnapshot snapshot() const;

private:
  std::optional<uint16_t> allocate_transaction_id(
    protocol4::MessageType request_type);
  std::vector<uint8_t> encode_request(
    const MaintenanceRequest &request, uint16_t transaction_id) const;
  MaintenanceOutcome finish_locked(
    MaintenanceState state, const std::string &message);

  MaintenanceManagerConfig config_;
  mutable std::mutex operation_mutex_;
  mutable std::mutex mutex_;
  std::condition_variable condition_;
  std::array<uint16_t, 3> next_transaction_ids_{{1U, 1U, 1U}};
  std::array<uint16_t, 3> next_request_sequences_{{1U, 1U, 1U}};
  std::array<uint16_t, 3> last_request_sequences_{};
  std::array<bool, 3> have_last_request_sequences_{};
  bool protocol5_{false};
  uint16_t protocol5_session_id_{0U};
  uint16_t active_request_seq_{0U};
  std::array<uint16_t, 3> last_transaction_ids_{};
  std::array<bool, 3> have_last_transaction_ids_{};
  std::bitset<65536> used_transaction_ids_;
  MaintenanceSnapshot snapshot_;
  bool response_available_{false};
  bool report_available_{false};
  bool report_rejected_{false};
  bool cancelled_{false};
  std::string report_rejection_reason_;
  protocol4::MaintenanceResponse response_;
  protocol4::ParamReport report_;
  protocol5::TransactionResponse protocol5_response_;
  protocol5::ParamReport protocol5_report_;

};

const ParameterRule *find_parameter_rule(uint16_t param_id) noexcept;
const ParameterRule *find_protocol5_parameter_rule(uint16_t param_id) noexcept;
bool validate_parameter_value(
  uint16_t param_id, protocol4::ParameterValueType value_type,
  uint32_t value_bits, std::string &reason);
bool validate_protocol5_parameter_value(
  uint16_t param_id, protocol4::ParameterValueType value_type,
  uint32_t value_bits, std::string &reason);
bool validate_parameter_report_schema(
  const protocol4::ParamReport &report, std::string &reason);
bool validate_protocol5_parameter_report_schema(
  const protocol4::ParamReport &report, std::string &reason);
bool validate_set_readback(
  const protocol4::ParamReport &report, uint16_t expected_param_id,
  protocol4::ParameterValueType expected_value_type,
  uint32_t expected_value_bits, uint32_t expected_parameter_version,
  bool require_persisted, bool require_flash_source, std::string &reason,
  bool protocol5 = false);
ClearFaultVerification evaluate_clear_fault_state(
  const protocol4::BaseState &state, uint64_t state_generation,
  uint64_t generation_after_ack, uint16_t expected_boot_id,
  uint32_t requested_fault_mask) noexcept;
uint32_t clearable_fault_mask() noexcept;
uint32_t protocol5_clearable_fault_mask() noexcept;
const char *maintenance_state_name(MaintenanceState state) noexcept;

}  // namespace washbot
