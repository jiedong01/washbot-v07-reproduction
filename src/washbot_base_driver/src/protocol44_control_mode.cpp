#include "washbot_base_driver/protocol44_control_mode.hpp"

#include <utility>

namespace washbot
{

Protocol44ControlModeRequestResult Protocol44ControlModeController::request(
  uint8_t requested_mode, bool velocity_unlock_allowed)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol44ControlModeRequestResult result;
  result.generation = state_.generation;
  if (requested_mode > static_cast<uint8_t>(protocol4::ControlMode::Disable)) {
    result.reason = "unsupported control mode";
    return result;
  }
  if (state_.pending) {
    result.reason = "another control mode request is pending";
    return result;
  }

  const auto mode = static_cast<protocol4::ControlMode>(requested_mode);
  if (mode == protocol4::ControlMode::Velocity && !velocity_unlock_allowed) {
    result.reason = "VELOCITY unlock rejected by current BASE_STATE";
    return result;
  }

  ++state_.generation;
  state_.requested_mode = mode;
  state_.completed = mode == protocol4::ControlMode::Velocity;
  state_.command_echoed = state_.completed;
  state_.pending = !state_.completed;
  state_.override_active = !state_.completed;
  command_sent_ = false;
  first_command_sequence_ = 0U;
  last_command_sequence_ = 0U;
  if (mode == protocol4::ControlMode::Velocity) {
    state_.reason = "velocity_unlocked_waiting_for_new_twist";
  } else {
    state_.reason = std::string(protocol44_control_mode_name(mode)) +
      "_accepted_waiting_for_physical_confirmation";
  }

  result.accepted = true;
  result.completed = state_.completed;
  result.invalidate_command = true;
  result.generation = state_.generation;
  result.reason = state_.reason;
  return result;
}

void Protocol44ControlModeController::on_session_invalidated()
{
  std::lock_guard<std::mutex> lock(mutex_);
  command_sent_ = false;
  first_command_sequence_ = 0U;
  last_command_sequence_ = 0U;
  if (!state_.override_active) {
    return;
  }

  state_.pending = true;
  state_.completed = false;
  state_.command_echoed = false;
  state_.reason = std::string(protocol44_control_mode_name(state_.requested_mode)) +
    "_waiting_for_current_session_confirmation";
}

void Protocol44ControlModeController::on_cmd_sent(
  protocol4::ControlMode mode, uint16_t sequence)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state_.pending || mode != state_.requested_mode) {
    return;
  }
  if (!command_sent_) {
    command_sent_ = true;
    first_command_sequence_ = sequence;
  }
  last_command_sequence_ = sequence;
}

bool Protocol44ControlModeController::observe(
  protocol4::ControlMode observed_mode, uint16_t command_sequence_echo,
  bool actual_stopped,
  bool matching_session)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!state_.pending || !matching_session) {
    return false;
  }
  if (command_sent_ && !state_.command_echoed) {
    const uint16_t sent_span = static_cast<uint16_t>(
      last_command_sequence_ - first_command_sequence_);
    const uint16_t echo_offset = static_cast<uint16_t>(
      command_sequence_echo - first_command_sequence_);
    state_.command_echoed = sent_span < 0x8000U && echo_offset <= sent_span;
  }
  if (!state_.command_echoed || !actual_stopped ||
      observed_mode != state_.requested_mode)
  {
    return false;
  }

  state_.pending = false;
  state_.completed = true;
  state_.reason = std::string(protocol44_control_mode_name(state_.requested_mode)) +
    "_physically_confirmed";
  return true;
}

std::optional<protocol4::ControlMode>
Protocol44ControlModeController::mode_for_send(
  bool session_ready, bool actual_stopped) const
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!session_ready) {
    return protocol4::ControlMode::Stop;
  }
  if (!state_.override_active) {
    return std::nullopt;
  }
  if (state_.requested_mode == protocol4::ControlMode::Disable &&
      !actual_stopped)
  {
    return protocol4::ControlMode::QuickStop;
  }
  return state_.requested_mode;
}

Protocol44ControlModeSnapshot Protocol44ControlModeController::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

bool Protocol44ControlModeController::velocity_unlocked() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !state_.override_active;
}

bool Protocol44ControlModeController::allows_disabled_state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.override_active &&
         state_.requested_mode == protocol4::ControlMode::Disable;
}

const char *protocol44_control_mode_name(protocol4::ControlMode mode) noexcept
{
  switch (mode) {
    case protocol4::ControlMode::Stop:
      return "STOP";
    case protocol4::ControlMode::Velocity:
      return "VELOCITY";
    case protocol4::ControlMode::QuickStop:
      return "QUICK_STOP";
    case protocol4::ControlMode::Disable:
      return "DISABLE";
  }
  return "UNKNOWN";
}

}  // namespace washbot
