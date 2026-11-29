#include "washbot_base_driver/protocol5_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "washbot_base_driver/protocol_profile.hpp"

namespace washbot
{
namespace
{

constexpr uint32_t kStatusCommHardTimeout = uint32_t{1} << 2U;

}  // namespace

Protocol5RuntimeController::Protocol5RuntimeController(
  Protocol5RuntimeConfig config, uint16_t initial_session_id)
: config_(config), session_id_(initial_session_id)
{
  if (config_.healthy_base_frames_required <= 0 ||
      config_.stopped_frames_required <= 0 ||
      config_.stopped_linear_threshold_mm_s < 0 ||
      config_.stopped_angular_threshold_mrad_s < 0)
  {
    throw std::invalid_argument("invalid Protocol 5 runtime configuration");
  }
  if (session_id_ == 0U) {
    throw std::invalid_argument("Protocol 5 session_id must be nonzero");
  }
  if (!config_.ultrasonic_motion_gate) {
    motion_inhibit_reasons_ &= ~protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::UltrasonicUnavailable);
  }
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_cmd_sent(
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
  if (!communication_ready_ &&
      communication_state_ != Protocol5CommunicationState::ModeChangingStop)
  {
    communication_state_ = Protocol5CommunicationState::Verifying;
    reason_ = "waiting_for_stop_echo_and_stopped_base";
  }
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_base_state(
  const protocol4::BaseState &state)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  if (observe_identity_locked(state.boot_id, state.session_id_echo, transition)) {
    return finish_transition_locked(std::move(transition));
  }
  if ((state.status_flags & kStatusCommHardTimeout) != 0U) {
    enter_communication_rebuild_locked(
      Protocol5CommunicationState::HardTimeoutLocked,
      "COMM_HARD_TIMEOUT_active", true, transition);
    return finish_transition_locked(std::move(transition));
  }
  if (communication_ready_ && state.session_id_echo != 0U &&
      state.session_id_echo != session_id_)
  {
    enter_communication_rebuild_locked(
      Protocol5CommunicationState::SessionMismatch,
      "session_echo_mismatch", true, transition);
    return finish_transition_locked(std::move(transition));
  }

  healthy_base_frames_ = std::min(healthy_base_frames_ + 1, 1000000);
  const bool stopped =
    std::abs(static_cast<int>(state.vx_actual_mm_s)) <=
    config_.stopped_linear_threshold_mm_s &&
    std::abs(static_cast<int>(state.wz_actual_mrad_s)) <=
    config_.stopped_angular_threshold_mrad_s;
  if (stopped) {
    stopped_frames_ = std::min(stopped_frames_ + 1, 1000000);
  } else if (!communication_ready_) {
    stopped_frames_ = 0;
  }
  update_stop_echo_locked(state.cmd_seq_echo);
  if (mode_transition_pending_ &&
      communication_state_ == Protocol5CommunicationState::ModeChangingStop &&
      stop_sent_ &&
      stop_echo_confirmed_ &&
      stopped_frames_ >= config_.stopped_frames_required)
  {
    enter_communication_rebuild_locked(
      Protocol5CommunicationState::EstablishingStop,
      "mode_change_new_session", false, transition);
    return finish_transition_locked(std::move(transition));
  }
  advance_communication_locked();
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition
Protocol5RuntimeController::on_reliable_session_state(
  uint16_t boot_id, uint16_t session_id_echo)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  observe_identity_locked(boot_id, session_id_echo, transition);
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_transport_lost()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  enter_communication_rebuild_locked(
    Protocol5CommunicationState::LinkLost,
    "transport_lost", true, transition);
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_base_state_timeout()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  enter_communication_rebuild_locked(
    Protocol5CommunicationState::LinkLost,
    "BASE_STATE_timeout", true, transition);
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_frame_discarded(
  Protocol5DiscardedFrameReason reason)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  ++discarded_frames_;
  switch (reason) {
    case Protocol5DiscardedFrameReason::Crc:
      ++crc_discarded_frames_;
      break;
    case Protocol5DiscardedFrameReason::Length:
      ++length_discarded_frames_;
      break;
    case Protocol5DiscardedFrameReason::SemanticInvalid:
      ++semantic_invalid_frames_;
      break;
    case Protocol5DiscardedFrameReason::UnknownType:
      ++unknown_type_frames_;
      break;
    case Protocol5DiscardedFrameReason::UnknownEnum:
      ++unknown_enum_frames_;
      break;
  }
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_base_motion_safety(
  bool inhibited)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  set_inhibit_locked(
    Protocol5MotionInhibitReason::BaseSafety, inhibited, transition);
  if (!inhibited && reason_ == "base_safety_inhibit") {
    reason_ = fresh_twist_required_ ?
      "fresh_twist_required_after_base_recovery" : "ready";
  } else if (inhibited) {
    reason_ = "base_safety_inhibit";
  }
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_ultrasonic_danger(
  bool active)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  set_inhibit_locked(
    Protocol5MotionInhibitReason::UltrasonicDanger,
    active && config_.ultrasonic_motion_gate, transition);
  if (active && config_.ultrasonic_motion_gate) {
    reason_ = "ultrasonic_danger";
  } else if (reason_ == "ultrasonic_danger") {
    reason_ = fresh_twist_required_ ?
      "fresh_twist_required_after_ultrasonic_recovery" : "ready";
  }
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition
Protocol5RuntimeController::on_ultrasonic_availability(
  Protocol5SensorAvailability availability)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  ultrasonic_availability_ = availability;
  if (!config_.ultrasonic_motion_gate) {
    return finish_transition_locked(std::move(transition));
  }
  set_inhibit_locked(
    Protocol5MotionInhibitReason::UltrasonicStale,
    availability == Protocol5SensorAvailability::Stale, transition);
  set_inhibit_locked(
    Protocol5MotionInhibitReason::UltrasonicFault,
    availability == Protocol5SensorAvailability::Fault, transition);
  set_inhibit_locked(
    Protocol5MotionInhibitReason::UltrasonicUnavailable,
    availability == Protocol5SensorAvailability::Unavailable, transition);
  if (availability == Protocol5SensorAvailability::Available) {
    reason_ = fresh_twist_required_ ?
      "fresh_twist_required_after_ultrasonic_recovery" : "ready";
  } else if (availability == Protocol5SensorAvailability::Stale) {
    reason_ = "ultrasonic_stale";
  } else if (availability == Protocol5SensorAvailability::Fault) {
    reason_ = "ultrasonic_fault";
  } else {
    reason_ = "ultrasonic_unavailable";
  }
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_odom_availability(
  Protocol5SensorAvailability availability)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  odom_availability_ = availability;
  const bool available = availability == Protocol5SensorAvailability::Available;
  set_inhibit_locked(
    Protocol5MotionInhibitReason::OdomUnavailable, !available, transition);
  if (available) {
    reason_ = fresh_twist_required_ ?
      "fresh_twist_required_after_odom_recovery" : "ready";
  } else if (availability == Protocol5SensorAvailability::Stale) {
    reason_ = "odom_stale";
  } else if (availability == Protocol5SensorAvailability::Fault) {
    reason_ = "odom_fault";
  } else {
    reason_ = "odom_unavailable";
  }
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_imu_availability(
  Protocol5SensorAvailability availability)
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  imu_availability_ = availability;
  return finish_transition_locked(std::move(transition));
}

Protocol5RuntimeTransition Protocol5RuntimeController::on_mode_change()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto transition = begin_transition_locked();
  if (mode_transition_pending_) {
    return finish_transition_locked(std::move(transition));
  }
  mode_transition_pending_ = true;
  invalidate_command_locked(transition);
  communication_ready_ = false;
  motion_inhibit_reasons_ |= protocol5_inhibit_bit(
    Protocol5MotionInhibitReason::CommunicationNotReady);
  motion_inhibit_reasons_ |= protocol5_inhibit_bit(
    Protocol5MotionInhibitReason::ModeTransition);
  stop_sent_ = false;
  first_stop_sequence_ = 0U;
  last_stop_sequence_ = 0U;
  stop_echo_confirmed_ = false;
  stopped_frames_ = 0;
  communication_state_ = Protocol5CommunicationState::ModeChangingStop;
  reason_ = "mode_change_stopping_old_session";
  return finish_transition_locked(std::move(transition));
}

bool Protocol5RuntimeController::on_mode_transition_complete(bool allow_motion)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!mode_transition_pending_ || !communication_ready_) {
    return false;
  }
  mode_transition_pending_ = false;
  if (allow_motion) {
    motion_inhibit_reasons_ &= ~protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::ModeTransition);
    reason_ = "fresh_twist_required_after_mode_change";
  } else {
    reason_ = "mode_not_motion_authorized";
  }
  return true;
}

bool Protocol5RuntimeController::on_communication_rearm(
  uint64_t command_generation)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!communication_ready_ || !communication_rearm_required_ ||
      command_generation != command_generation_)
  {
    return false;
  }
  communication_rearm_required_ = false;
  motion_inhibit_reasons_ &= ~protocol5_inhibit_bit(
    Protocol5MotionInhibitReason::CommunicationRearmRequired);
  reason_ = "communication_rearmed_waiting_for_fresh_twist";
  return true;
}

bool Protocol5RuntimeController::on_fresh_twist()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!communication_ready_ || communication_rearm_required_ ||
      motion_inhibit_reasons_ != 0U)
  {
    return false;
  }
  fresh_twist_required_ = false;
  reason_ = "ready";
  return true;
}

bool Protocol5RuntimeController::on_fresh_heading_stop(
  uint16_t boot_id, uint16_t session_id, uint64_t generation)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_boot_id_ || boot_id != boot_id_ || session_id != session_id_ ||
      generation != command_generation_ || !communication_ready_ ||
      communication_rearm_required_ || motion_inhibit_reasons_ != 0U)
  {
    return false;
  }
  fresh_twist_required_ = false;
  reason_ = "ready";
  return true;
}

Protocol5RuntimeSnapshot Protocol5RuntimeController::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol5RuntimeSnapshot snapshot;
  snapshot.communication_state = communication_state_;
  snapshot.communication_ready = communication_ready_;
  snapshot.session_id = session_id_;
  snapshot.have_boot_id = have_boot_id_;
  snapshot.boot_id = boot_id_;
  snapshot.stop_sent = stop_sent_;
  snapshot.stop_echo_confirmed = stop_echo_confirmed_;
  snapshot.healthy_base_frames = healthy_base_frames_;
  snapshot.stopped_frames = stopped_frames_;
  snapshot.motion_inhibit_reasons = motion_inhibit_reasons_;
  snapshot.motion_inhibited = motion_inhibit_reasons_ != 0U;
  snapshot.command_generation = command_generation_;
  snapshot.fresh_twist_required = fresh_twist_required_;
  snapshot.communication_rearm_required = communication_rearm_required_;
  snapshot.mode_transition_pending = mode_transition_pending_;
  snapshot.odom_availability = odom_availability_;
  snapshot.ultrasonic_availability = ultrasonic_availability_;
  snapshot.imu_availability = imu_availability_;
  snapshot.discarded_frames = discarded_frames_;
  snapshot.crc_discarded_frames = crc_discarded_frames_;
  snapshot.length_discarded_frames = length_discarded_frames_;
  snapshot.semantic_invalid_frames = semantic_invalid_frames_;
  snapshot.unknown_type_frames = unknown_type_frames_;
  snapshot.unknown_enum_frames = unknown_enum_frames_;
  snapshot.reason = reason_;
  return snapshot;
}

Protocol5RuntimeTransition
Protocol5RuntimeController::begin_transition_locked() const
{
  Protocol5RuntimeTransition transition;
  transition.previous = communication_state_;
  transition.current = communication_state_;
  transition.reason = reason_;
  return transition;
}

Protocol5RuntimeTransition
Protocol5RuntimeController::finish_transition_locked(
  Protocol5RuntimeTransition transition) const
{
  transition.current = communication_state_;
  transition.state_changed =
    transition.previous != transition.current;
  transition.became_ready =
    transition.previous != Protocol5CommunicationState::Ready &&
    transition.current == Protocol5CommunicationState::Ready;
  transition.reason = reason_;
  return transition;
}

bool Protocol5RuntimeController::observe_identity_locked(
  uint16_t boot_id, uint16_t session_id_echo,
  Protocol5RuntimeTransition &transition)
{
  if (boot_id == 0U) {
    return false;
  }
  if (!have_boot_id_) {
    have_boot_id_ = true;
    boot_id_ = boot_id;
    return false;
  }
  if (boot_id != boot_id_) {
    boot_id_ = boot_id;
    transition.boot_changed = true;
    enter_communication_rebuild_locked(
      Protocol5CommunicationState::BootChanged,
      "boot_id_changed", true, transition);
    return true;
  }
  if (communication_ready_ && session_id_echo != 0U &&
      session_id_echo != session_id_)
  {
    enter_communication_rebuild_locked(
      Protocol5CommunicationState::SessionMismatch,
      "session_echo_mismatch", true, transition);
    return true;
  }
  return false;
}

void Protocol5RuntimeController::enter_communication_rebuild_locked(
  Protocol5CommunicationState state, const char *reason,
  bool require_rearm, Protocol5RuntimeTransition &transition)
{
  if (!communication_event_latched_) {
    session_id_ = next_session_id_locked();
    transition.session_changed = true;
    communication_event_latched_ = true;
    invalidate_command_locked(transition);
  }
  communication_ready_ = false;
  stop_sent_ = false;
  first_stop_sequence_ = 0U;
  last_stop_sequence_ = 0U;
  stop_echo_confirmed_ = false;
  healthy_base_frames_ = 0;
  stopped_frames_ = 0;
  motion_inhibit_reasons_ |= protocol5_inhibit_bit(
    Protocol5MotionInhibitReason::CommunicationNotReady);
  if (require_rearm) {
    communication_rearm_required_ = true;
    motion_inhibit_reasons_ |= protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::CommunicationRearmRequired);
  }
  communication_state_ = state;
  reason_ = reason;
  transition.cancel_maintenance = true;
}

void Protocol5RuntimeController::advance_communication_locked()
{
  if (communication_ready_ || !stop_sent_ || !stop_echo_confirmed_ ||
      healthy_base_frames_ < config_.healthy_base_frames_required ||
      stopped_frames_ < config_.stopped_frames_required)
  {
    return;
  }
  communication_ready_ = true;
  communication_event_latched_ = false;
  communication_state_ = Protocol5CommunicationState::Ready;
  motion_inhibit_reasons_ &= ~protocol5_inhibit_bit(
    Protocol5MotionInhibitReason::CommunicationNotReady);
  reason_ = communication_rearm_required_ ?
    "communication_ready_rearm_required" :
    "communication_ready_waiting_for_fresh_twist";
}

void Protocol5RuntimeController::update_stop_echo_locked(
  uint16_t command_sequence_echo)
{
  if (!stop_sent_ || stop_echo_confirmed_) {
    return;
  }
  const bool not_before_first =
    command_sequence_echo == first_stop_sequence_ ||
    compare_modular_sequence(
      command_sequence_echo, first_stop_sequence_) ==
    SequenceRelation::Newer;
  const bool not_after_last =
    command_sequence_echo == last_stop_sequence_ ||
    compare_modular_sequence(last_stop_sequence_, command_sequence_echo) ==
    SequenceRelation::Newer;
  stop_echo_confirmed_ = not_before_first && not_after_last;
}

void Protocol5RuntimeController::invalidate_command_locked(
  Protocol5RuntimeTransition &transition)
{
  ++command_generation_;
  fresh_twist_required_ = true;
  transition.invalidate_command = true;
}

void Protocol5RuntimeController::set_inhibit_locked(
  Protocol5MotionInhibitReason reason, bool active,
  Protocol5RuntimeTransition &transition)
{
  const uint32_t mask = protocol5_inhibit_bit(reason);
  const bool was_active = (motion_inhibit_reasons_ & mask) != 0U;
  if (active) {
    motion_inhibit_reasons_ |= mask;
    if (!was_active) {
      invalidate_command_locked(transition);
    }
  } else {
    motion_inhibit_reasons_ &= ~mask;
  }
}

uint16_t Protocol5RuntimeController::next_session_id_locked() const noexcept
{
  const uint16_t next = static_cast<uint16_t>(session_id_ + 1U);
  return next == 0U ? 1U : next;
}

const char *protocol5_communication_state_name(
  Protocol5CommunicationState state) noexcept
{
  switch (state) {
    case Protocol5CommunicationState::EstablishingStop:
      return "ESTABLISHING_STOP";
    case Protocol5CommunicationState::ModeChangingStop:
      return "MODE_CHANGING_STOP";
    case Protocol5CommunicationState::Verifying:
      return "VERIFYING";
    case Protocol5CommunicationState::Ready:
      return "READY";
    case Protocol5CommunicationState::BootChanged:
      return "BOOT_CHANGED";
    case Protocol5CommunicationState::LinkLost:
      return "LINK_LOST";
    case Protocol5CommunicationState::HardTimeoutLocked:
      return "HARD_TIMEOUT_LOCKED";
    case Protocol5CommunicationState::SessionMismatch:
      return "SESSION_MISMATCH";
  }
  return "UNKNOWN";
}

}  // namespace washbot
