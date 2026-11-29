#include "washbot_base_driver/protocol44_session.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace washbot
{
namespace
{

constexpr uint32_t kStatusCommHardTimeout = uint32_t{1} << 2U;

}  // namespace

Protocol44SessionController::Protocol44SessionController(
  Protocol44SessionConfig config, uint16_t initial_session_id)
: config_(config), session_id_(initial_session_id)
{
  if (config_.healthy_base_frames_required <= 0 ||
      config_.healthy_ultrasonic_frames_required <= 0 ||
      config_.stopped_frames_required <= 0 ||
      config_.stopped_linear_threshold_mm_s < 0 ||
      config_.stopped_angular_threshold_mrad_s < 0)
  {
    throw std::invalid_argument("invalid Protocol 4.4 session configuration");
  }
  if (session_id_ == 0U) {
    throw std::invalid_argument("Protocol 4.4 session_id must be nonzero");
  }
}

Protocol44SessionTransition Protocol44SessionController::on_cmd_sent(
  uint16_t session_id, uint16_t sequence, protocol4::ControlMode mode)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  if (session_id != session_id_ || mode != protocol4::ControlMode::Stop) {
    return finish_transition_locked(std::move(transition));
  }

  if (!stop_sent_) {
    stop_sent_ = true;
    first_stop_sequence_ = sequence;
  }
  last_stop_sequence_ = sequence;
  if (state_ == Protocol44SessionState::EstablishingStop ||
      state_ == Protocol44SessionState::BootChanged)
  {
    state_ = Protocol44SessionState::Verifying;
    reason_ = "waiting_for_stop_echo_and_healthy_states";
  }
  return finish_transition_locked(std::move(transition));
}

Protocol44SessionTransition Protocol44SessionController::on_base_state(
  const protocol4::BaseState &state, bool healthy)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  observe_boot_locked(state.boot_id, transition);
  if (state.boot_id == 0U) {
    return finish_transition_locked(std::move(transition));
  }

  base_observed_ = true;
  hard_timeout_active_ = (state.status_flags & kStatusCommHardTimeout) != 0U;
  if (hard_timeout_active_) {
    base_healthy_ = false;
    healthy_base_frames_ = 0;
    stopped_frames_ = 0;
    enter_locked_state_locked(
      Protocol44SessionState::HardTimeoutLocked,
      "COMM_HARD_TIMEOUT_active", transition);
    return finish_transition_locked(std::move(transition));
  }
  if (!healthy) {
    base_healthy_ = false;
    healthy_base_frames_ = 0;
    stopped_frames_ = 0;
    const bool explicit_safety_state = state.safety_state > 1U;
    if (state_ == Protocol44SessionState::Ready || explicit_safety_state) {
      enter_locked_state_locked(
        Protocol44SessionState::SafetyLocked,
        "BASE_STATE_not_healthy", transition);
    } else {
      reason_ = "waiting_for_base_health";
    }
    return finish_transition_locked(std::move(transition));
  }

  if (state.session_id_echo != session_id_) {
    base_healthy_ = false;
    healthy_base_frames_ = 0;
    stopped_frames_ = 0;
    if (state_ == Protocol44SessionState::Ready || stop_echo_confirmed_) {
      clear_rearm_evidence_locked(true);
      state_ = Protocol44SessionState::EstablishingStop;
      transition.invalidate_command = true;
      transition.cancel_maintenance = true;
    }
    reason_ = "session_echo_mismatch";
    return finish_transition_locked(std::move(transition));
  }

  base_healthy_ = true;
  healthy_base_frames_ = std::min(healthy_base_frames_ + 1, 1000000);
  const bool stopped =
    std::abs(static_cast<int>(state.vx_actual_mm_s)) <=
    config_.stopped_linear_threshold_mm_s &&
    std::abs(static_cast<int>(state.wz_actual_mrad_s)) <=
    config_.stopped_angular_threshold_mrad_s;
  if (stopped) {
    stopped_frames_ = std::min(stopped_frames_ + 1, 1000000);
  } else if (state_ != Protocol44SessionState::Ready) {
    stopped_frames_ = 0;
  }

  update_stop_echo_locked(state.cmd_seq_echo);
  advance_if_verified_locked();
  return finish_transition_locked(std::move(transition));
}

Protocol44SessionTransition Protocol44SessionController::on_ultrasonic_state(
  const protocol4::UltrasonicState &, bool healthy)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  ultrasonic_observed_ = true;
  ultrasonic_healthy_ = healthy;
  if (healthy) {
    healthy_ultrasonic_frames_ =
      std::min(healthy_ultrasonic_frames_ + 1, 1000000);
  } else {
    healthy_ultrasonic_frames_ = 0;
    enter_locked_state_locked(
      Protocol44SessionState::SafetyLocked,
      "ULTRASONIC_STATE_not_healthy", transition);
    return finish_transition_locked(std::move(transition));
  }

  advance_if_verified_locked();
  return finish_transition_locked(std::move(transition));
}

Protocol44SessionTransition Protocol44SessionController::on_timeout(
  Protocol44TimeoutSource source)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  const char *reason = "transport_lost";
  if (source == Protocol44TimeoutSource::BaseState) {
    base_observed_ = false;
    base_healthy_ = false;
    healthy_base_frames_ = 0;
    reason = "BASE_STATE_timeout";
  } else if (source == Protocol44TimeoutSource::UltrasonicState) {
    ultrasonic_observed_ = false;
    ultrasonic_healthy_ = false;
    healthy_ultrasonic_frames_ = 0;
    reason = "ULTRASONIC_STATE_timeout";
  } else {
    base_observed_ = false;
    base_healthy_ = false;
    ultrasonic_observed_ = false;
    ultrasonic_healthy_ = false;
    healthy_base_frames_ = 0;
    healthy_ultrasonic_frames_ = 0;
  }
  enter_locked_state_locked(
    Protocol44SessionState::LinkLost, reason, transition);
  return finish_transition_locked(std::move(transition));
}

Protocol44SessionTransition Protocol44SessionController::on_boot_change(
  uint16_t boot_id)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  observe_boot_locked(boot_id, transition);
  return finish_transition_locked(std::move(transition));
}

Protocol44SessionTransition Protocol44SessionController::on_control_mode_rearm()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  clear_rearm_evidence_locked(true);
  state_ = Protocol44SessionState::EstablishingStop;
  reason_ = "control_mode_velocity_rearm";
  transition.invalidate_command = true;
  transition.cancel_maintenance = true;
  return finish_transition_locked(std::move(transition));
}

Protocol44SessionSnapshot Protocol44SessionController::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol44SessionSnapshot result;
  result.state = state_;
  result.session_id = session_id_;
  result.have_boot_id = have_boot_id_;
  result.boot_id = boot_id_;
  result.stop_sent = stop_sent_;
  result.stop_echo_confirmed = stop_echo_confirmed_;
  result.base_healthy = base_observed_ && base_healthy_;
  result.ultrasonic_healthy = ultrasonic_observed_ && ultrasonic_healthy_;
  result.hard_timeout_active = hard_timeout_active_;
  result.healthy_base_frames = healthy_base_frames_;
  result.healthy_ultrasonic_frames = healthy_ultrasonic_frames_;
  result.stopped_frames = stopped_frames_;
  result.reason = reason_;
  return result;
}

bool Protocol44SessionController::ready() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_ == Protocol44SessionState::Ready;
}

Protocol44SessionTransition
Protocol44SessionController::begin_transition_locked() const
{
  Protocol44SessionTransition transition;
  transition.previous = state_;
  transition.current = state_;
  transition.reason = reason_;
  return transition;
}

Protocol44SessionTransition
Protocol44SessionController::finish_transition_locked(
  Protocol44SessionTransition transition) const
{
  transition.current = state_;
  transition.state_changed = transition.previous != transition.current;
  transition.became_ready =
    transition.previous != Protocol44SessionState::Ready &&
    transition.current == Protocol44SessionState::Ready;
  transition.reason = reason_;
  return transition;
}

void Protocol44SessionController::observe_boot_locked(
  uint16_t boot_id, Protocol44SessionTransition &transition)
{
  if (boot_id == 0U) {
    clear_rearm_evidence_locked(true);
    base_observed_ = false;
    base_healthy_ = false;
    hard_timeout_active_ = false;
    enter_locked_state_locked(
      Protocol44SessionState::SafetyLocked,
      "invalid_zero_boot_id", transition);
    return;
  }
  if (!have_boot_id_) {
    have_boot_id_ = true;
    boot_id_ = boot_id;
    return;
  }
  if (boot_id == boot_id_) {
    return;
  }

  boot_id_ = boot_id;
  session_id_ = next_session_id_locked();
  clear_rearm_evidence_locked(true);
  base_observed_ = false;
  ultrasonic_observed_ = false;
  base_healthy_ = false;
  ultrasonic_healthy_ = false;
  hard_timeout_active_ = false;
  state_ = Protocol44SessionState::BootChanged;
  reason_ = "lower_boot_id_changed";
  transition.invalidate_command = true;
  transition.cancel_maintenance = true;
  transition.boot_changed = true;
  transition.session_changed = true;
}

void Protocol44SessionController::enter_locked_state_locked(
  Protocol44SessionState state, const char *reason,
  Protocol44SessionTransition &transition)
{
  if (state_ != state) {
    clear_rearm_evidence_locked(true);
    transition.invalidate_command = true;
    transition.cancel_maintenance = true;
  }
  state_ = state;
  reason_ = reason;
}

void Protocol44SessionController::clear_rearm_evidence_locked(bool clear_health)
{
  stop_sent_ = false;
  first_stop_sequence_ = 0U;
  last_stop_sequence_ = 0U;
  stop_echo_confirmed_ = false;
  stopped_frames_ = 0;
  if (clear_health) {
    healthy_base_frames_ = 0;
    healthy_ultrasonic_frames_ = 0;
  }
}

void Protocol44SessionController::update_stop_echo_locked(
  uint16_t command_sequence_echo)
{
  if (!stop_sent_ || stop_echo_confirmed_) {
    return;
  }
  const uint16_t sent_span = static_cast<uint16_t>(
    last_stop_sequence_ - first_stop_sequence_);
  const uint16_t echo_offset = static_cast<uint16_t>(
    command_sequence_echo - first_stop_sequence_);
  if (sent_span < 0x8000U && echo_offset <= sent_span) {
    stop_echo_confirmed_ = true;
  }
}

void Protocol44SessionController::advance_if_verified_locked()
{
  if (state_ == Protocol44SessionState::Ready) {
    return;
  }
  if (hard_timeout_active_ || !all_streams_healthy_locked()) {
    return;
  }
  if (!stop_sent_) {
    if (state_ != Protocol44SessionState::BootChanged &&
        state_ != Protocol44SessionState::LinkLost)
    {
      state_ = Protocol44SessionState::EstablishingStop;
    }
    reason_ = "waiting_for_session_stop";
    return;
  }
  if (!rearm_stop_verified_locked()) {
    if (state_ != Protocol44SessionState::HardTimeoutLocked &&
        state_ != Protocol44SessionState::SafetyLocked &&
        state_ != Protocol44SessionState::LinkLost)
    {
      state_ = Protocol44SessionState::Verifying;
    }
    reason_ = "waiting_for_stop_echo_and_actual_zero";
    return;
  }

  if (state_ == Protocol44SessionState::HardTimeoutLocked ||
      state_ == Protocol44SessionState::SafetyLocked ||
      state_ == Protocol44SessionState::LinkLost ||
      state_ == Protocol44SessionState::BootChanged)
  {
    state_ = Protocol44SessionState::Verifying;
  }
  if (healthy_base_frames_ < config_.healthy_base_frames_required ||
      (config_.require_ultrasonic &&
      healthy_ultrasonic_frames_ <
      config_.healthy_ultrasonic_frames_required))
  {
    reason_ = "waiting_for_consecutive_healthy_states";
    return;
  }

  state_ = Protocol44SessionState::Ready;
  reason_ = "ready";
}

bool Protocol44SessionController::all_streams_healthy_locked() const
{
  return base_observed_ && base_healthy_ &&
         (!config_.require_ultrasonic ||
         (ultrasonic_observed_ && ultrasonic_healthy_));
}

bool Protocol44SessionController::rearm_stop_verified_locked() const
{
  return stop_sent_ && stop_echo_confirmed_ &&
         stopped_frames_ >= config_.stopped_frames_required;
}

uint16_t Protocol44SessionController::next_session_id_locked() const
{
  const uint16_t next = static_cast<uint16_t>(session_id_ + 1U);
  return next == 0U ? 1U : next;
}

const char *protocol44_session_state_name(Protocol44SessionState state) noexcept
{
  switch (state) {
    case Protocol44SessionState::EstablishingStop:
      return "ESTABLISHING_STOP";
    case Protocol44SessionState::Verifying:
      return "VERIFYING";
    case Protocol44SessionState::Ready:
      return "READY";
    case Protocol44SessionState::BootChanged:
      return "BOOT_CHANGED";
    case Protocol44SessionState::LinkLost:
      return "LINK_LOST";
    case Protocol44SessionState::HardTimeoutLocked:
      return "HARD_TIMEOUT_LOCKED";
    case Protocol44SessionState::SafetyLocked:
      return "SAFETY_LOCKED";
  }
  return "UNKNOWN";
}

}  // namespace washbot
