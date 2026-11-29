#include "washbot_base_driver/protocol5_mode_state.hpp"

#include <stdexcept>
#include <utility>

namespace washbot
{

Protocol5ModeState::Protocol5ModeState(Protocol5ModeStateConfig config)
: config_(std::move(config))
{
  if (config_.resend_interval <= std::chrono::milliseconds::zero()) {
    throw std::invalid_argument(
            "Protocol 5 command resend interval must be positive");
  }
}

bool Protocol5ModeState::on_mode_request(
  protocol5::RobotMode mode, TimePoint)
{
  if (!valid_mode(mode)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const bool changed = !mode_.has_request || mode_.requested_mode != mode;
  mode_.has_request = true;
  mode_.requested_mode = mode;
  mode_.pending_send = true;
  mode_send_in_flight_ = false;
  if (changed) {
    ++mode_.request_generation;
    mode_.sent = false;
    mode_.acknowledged = false;
    mode_.command_sequence = 0U;
    mode_.echo_matches = false;
    mode_.has_last_sent_time = false;
    mode_.has_last_confirmed_time = false;
    mode_.confirmation_generation = 0U;
    mode_.command_session_id = 0U;
    mode_.has_confirmation_baseline = have_last_system_sequence_;
    mode_.confirmation_baseline_sequence = last_system_sequence_;
  }
  return true;
}

bool Protocol5ModeState::on_camera_request(
  protocol5::CameraTarget target, TimePoint)
{
  if (!valid_camera_target(target)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  const bool changed = !camera_.has_request || camera_.requested_target != target;
  camera_.has_request = true;
  camera_.requested_target = target;
  camera_.pending_send = true;
  camera_send_in_flight_ = false;
  if (changed) {
    ++camera_.request_generation;
    camera_.sent = false;
    camera_.acknowledged = false;
    camera_.command_sequence = 0U;
    camera_.echo_matches = false;
    camera_.semantic_state = Protocol5CameraSemanticState::Pending;
    camera_.has_last_sent_time = false;
    camera_.command_session_id = 0U;
  }
  return true;
}

void Protocol5ModeState::on_transport_available(bool available)
{
  std::lock_guard<std::mutex> lock(mutex_);
  transport_available_ = available;
  if (!available) {
    communication_ready_ = false;
    invalidate_context_locked(false);
  }
}

void Protocol5ModeState::on_session(
  uint16_t session_id, uint16_t boot_id, bool communication_ready,
  TimePoint)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const bool identity_changed = session_id_ != session_id || boot_id_ != boot_id;
  const bool communication_lost = communication_ready_ && !communication_ready;
  if (identity_changed || communication_lost) {
    invalidate_context_locked(identity_changed);
  }
  session_id_ = session_id;
  boot_id_ = boot_id;
  communication_ready_ = communication_ready && session_id != 0U && boot_id != 0U;
  if (communication_ready_ && !identity_changed && !communication_lost) {
    return;
  }
  if (communication_ready_) {
    mode_.pending_send = mode_.has_request;
    camera_.pending_send = camera_.has_request;
  }
}

void Protocol5ModeState::on_communication_lost()
{
  std::lock_guard<std::mutex> lock(mutex_);
  communication_ready_ = false;
  session_id_ = 0U;
  boot_id_ = 0U;
  invalidate_context_locked(true);
}

void Protocol5ModeState::clear_requests_for_admission(bool preserve_mode_request)
{
  std::lock_guard<std::mutex> lock(mutex_);
  const bool retain_mode = preserve_mode_request && mode_.has_request;
  const auto requested_mode = mode_.requested_mode;
  const auto request_generation = mode_.request_generation;
  const bool has_confirmation_baseline = mode_.has_confirmation_baseline;
  const auto confirmation_baseline_sequence = mode_.confirmation_baseline_sequence;
  mode_ = {};
  if (retain_mode) {
    mode_.has_request = true;
    mode_.requested_mode = requested_mode;
    mode_.pending_send = true;
    mode_.request_generation = request_generation;
    mode_.has_confirmation_baseline = has_confirmation_baseline;
    mode_.confirmation_baseline_sequence = confirmation_baseline_sequence;
  }
  camera_ = {};
  mode_send_in_flight_ = false;
  camera_send_in_flight_ = false;
}

std::vector<Protocol5CommandAction> Protocol5ModeState::on_tick(TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  std::vector<Protocol5CommandAction> actions;
  if (!send_context_valid_locked()) {
    return actions;
  }
  if (mode_due_locked(now)) {
    Protocol5CommandAction action;
    action.kind = Protocol5CommandKind::Mode;
    action.session_id = session_id_;
    action.mode = mode_.requested_mode;
    action.request_generation = mode_.request_generation;
    action.request_sequence = mode_.command_sequence;
    actions.push_back(action);
    mode_send_in_flight_ = true;
  }
  if (camera_due_locked(now)) {
    Protocol5CommandAction action;
    action.kind = Protocol5CommandKind::Camera;
    action.session_id = session_id_;
    action.camera_target = camera_.requested_target;
    action.request_generation = camera_.request_generation;
    action.request_sequence = camera_.command_sequence;
    actions.push_back(action);
    camera_send_in_flight_ = true;
  }
  return actions;
}

void Protocol5ModeState::on_send_result(
  const Protocol5CommandAction &action, bool success, TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (action.kind == Protocol5CommandKind::Mode) {
    mode_send_in_flight_ = false;
    if (!mode_.has_request || action.request_generation != mode_.request_generation ||
      action.session_id != session_id_ || action.mode != mode_.requested_mode)
    {
      return;
    }
    mode_.pending_send = !success;
    if (success) {
      mode_.sent = true;
      if (action.request_sequence != 0U) {
        mode_.command_sequence = action.request_sequence;
      }
      mode_.has_last_sent_time = true;
      mode_.last_sent_time = now;
      mode_.command_session_id = action.session_id;
      mode_.resend_after_session_change = false;
    }
    return;
  }

  camera_send_in_flight_ = false;
  if (!camera_.has_request ||
    action.request_generation != camera_.request_generation ||
    action.session_id != session_id_ ||
    action.camera_target != camera_.requested_target)
  {
    return;
  }
  camera_.pending_send = !success;
  if (success) {
    camera_.sent = true;
    if (action.request_sequence != 0U) {
      camera_.command_sequence = action.request_sequence;
    }
    camera_.has_last_sent_time = true;
    camera_.last_sent_time = now;
    camera_.command_session_id = action.session_id;
    camera_.resend_after_session_change = false;
  }
}

bool Protocol5ModeState::on_ack(
  uint8_t request_type, uint16_t request_sequence,
  uint16_t context_id, bool accepted)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (request_sequence == 0U || context_id != session_id_) {
    return false;
  }
  if (request_type == static_cast<uint8_t>(protocol4::MessageType::ModeCommand)) {
    if (!mode_.has_request || mode_.command_session_id != session_id_ ||
        mode_.command_sequence != request_sequence) {
      return false;
    }
    mode_.acknowledged = accepted;
    if (!accepted) {
      mode_.pending_send = false;
      mode_.echo_matches = false;
    }
    return true;
  }
  if (request_type == static_cast<uint8_t>(protocol4::MessageType::CameraCommand)) {
    if (!camera_.has_request || camera_.command_session_id != session_id_ ||
        camera_.command_sequence != request_sequence) {
      return false;
    }
    camera_.acknowledged = accepted;
    if (!accepted) {
      camera_.pending_send = false;
      camera_.echo_matches = false;
    }
    return true;
  }
  return false;
}

Protocol5SystemObservation Protocol5ModeState::on_system_state(
  uint16_t envelope_sequence, const protocol5::SystemState &state,
  TimePoint now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol5SystemObservation observation;
  if (!send_context_valid_locked() || state.boot_id != boot_id_ ||
    state.session_id_echo == 0U || state.session_id_echo != session_id_)
  {
    return observation;
  }

  observation.accepted_for_current_context = true;
  const bool was_confirmed = mode_.has_request &&
    mode_.confirmation_generation == mode_.request_generation;
  observation.current_mode = state.mode;
  if (!mode_.has_actual_mode) {
    mode_.has_actual_mode = true;
    mode_.actual_mode = state.mode;
    observation.mode_baseline_established = true;
  } else if (mode_.actual_mode != state.mode) {
    observation.actual_mode_changed = true;
    observation.previous_mode = mode_.actual_mode;
    mode_.actual_mode = state.mode;
  }
  mode_.task_state = state.state;
  const bool newer_than_baseline = !mode_.has_confirmation_baseline ||
    sequence_is_newer(
      envelope_sequence, mode_.confirmation_baseline_sequence);
  const bool running = state.state == protocol5::TaskState::Running;
  const bool recognized_not_implemented =
    mode_.requested_mode == protocol5::RobotMode::AutoMapping &&
    state.state == protocol5::TaskState::NotImplemented;
  mode_.echo_matches = mode_.has_request && mode_.sent &&
    mode_.command_session_id == session_id_ &&
    mode_.requested_mode == state.mode && newer_than_baseline &&
    (running || recognized_not_implemented);
  if (mode_.echo_matches) {
    mode_.has_last_confirmed_time = true;
    mode_.last_confirmed_time = now;
    mode_.confirmation_generation = mode_.request_generation;
    if (config_.advance_confirmed_sequence_baseline) {
      mode_.has_confirmation_baseline = true;
      mode_.confirmation_baseline_sequence = envelope_sequence;
    }
    observation.mode_transition_succeeded = !was_confirmed;
    observation.mode_motion_authorized = running;
  }

  camera_.has_actual_target = true;
  camera_.actual_target = state.camera_target;
  camera_.camera_state = state.camera_state;
  camera_.echo_matches = camera_.has_request && camera_.sent &&
    camera_.command_session_id == session_id_ &&
    camera_.requested_target == state.camera_target;
  camera_.semantic_state = Protocol5CameraSemanticState::Pending;
  if (camera_.echo_matches) {
    switch (state.camera_state) {
      case protocol5::CameraState::Moving:
        camera_.semantic_state = Protocol5CameraSemanticState::Moving;
        break;
      case protocol5::CameraState::Ready:
        camera_.semantic_state = Protocol5CameraSemanticState::Ready;
        break;
      case protocol5::CameraState::AcceptedUnverified:
        camera_.semantic_state =
          Protocol5CameraSemanticState::AcceptedUnverified;
        break;
      case protocol5::CameraState::Fault:
        camera_.semantic_state = Protocol5CameraSemanticState::Fault;
        break;
      case protocol5::CameraState::Unknown:
        break;
    }
  }
  have_last_system_sequence_ = true;
  last_system_sequence_ = envelope_sequence;
  return observation;
}

Protocol5SystemObservation Protocol5ModeState::on_system_state(
  const protocol5::SystemState &state, TimePoint now)
{
  uint16_t envelope_sequence = 0U;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    envelope_sequence = have_last_system_sequence_ ?
      static_cast<uint16_t>(last_system_sequence_ + 1U) : 1U;
  }
  return on_system_state(envelope_sequence, state, now);
}

Protocol5ModeStateSnapshot Protocol5ModeState::snapshot() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  Protocol5ModeStateSnapshot result;
  result.transport_available = transport_available_;
  result.communication_ready = communication_ready_;
  result.session_id = session_id_;
  result.boot_id = boot_id_;
  result.mode = mode_;
  result.camera = camera_;
  return result;
}

bool Protocol5ModeState::valid_mode(protocol5::RobotMode mode) noexcept
{
  return static_cast<uint8_t>(mode) <=
         static_cast<uint8_t>(protocol5::RobotMode::AutoWork);
}

bool Protocol5ModeState::valid_camera_target(
  protocol5::CameraTarget target) noexcept
{
  return target == protocol5::CameraTarget::Level ||
         target == protocol5::CameraTarget::Down;
}

bool Protocol5ModeState::sequence_is_newer(
  uint16_t current, uint16_t previous) noexcept
{
  const uint16_t difference = static_cast<uint16_t>(current - previous);
  return difference != 0U && difference < 0x8000U;
}

bool Protocol5ModeState::send_context_valid_locked() const noexcept
{
  return transport_available_ && communication_ready_ &&
         session_id_ != 0U && boot_id_ != 0U;
}

void Protocol5ModeState::invalidate_context_locked(bool session_changed)
{
  mode_send_in_flight_ = false;
  mode_.pending_send = mode_.has_request;
  mode_.sent = false;
  mode_.acknowledged = false;
  mode_.command_sequence = 0U;
  mode_.echo_matches = false;
  mode_.has_last_sent_time = false;
  mode_.has_last_confirmed_time = false;
  mode_.confirmation_generation = 0U;
  mode_.command_session_id = 0U;
  mode_.resend_after_session_change = session_changed && mode_.has_request;
  mode_.has_actual_mode = false;

  camera_send_in_flight_ = false;
  camera_.pending_send = camera_.has_request;
  camera_.sent = false;
  camera_.acknowledged = false;
  camera_.command_sequence = 0U;
  camera_.echo_matches = false;
  camera_.semantic_state = Protocol5CameraSemanticState::Pending;
  camera_.has_last_sent_time = false;
  camera_.command_session_id = 0U;
  camera_.resend_after_session_change = session_changed && camera_.has_request;
  camera_.has_actual_target = false;
  camera_.actual_target = protocol5::CameraTarget::Unknown;
  camera_.camera_state = protocol5::CameraState::Unknown;
}

bool Protocol5ModeState::mode_due_locked(TimePoint now) const
{
  if (!mode_.has_request || mode_send_in_flight_) {
    return false;
  }
  return mode_.pending_send || !mode_.has_last_sent_time ||
         now - mode_.last_sent_time >= config_.resend_interval;
}

bool Protocol5ModeState::camera_due_locked(TimePoint now) const
{
  if (!camera_.has_request || camera_send_in_flight_) {
    return false;
  }
  return camera_.pending_send || !camera_.has_last_sent_time ||
         now - camera_.last_sent_time >= config_.resend_interval;
}

const char *protocol5_camera_semantic_state_name(
  Protocol5CameraSemanticState state) noexcept
{
  switch (state) {
    case Protocol5CameraSemanticState::Pending:
      return "pending";
    case Protocol5CameraSemanticState::Moving:
      return "moving";
    case Protocol5CameraSemanticState::Ready:
      return "ready";
    case Protocol5CameraSemanticState::AcceptedUnverified:
      return "accepted-unverified";
    case Protocol5CameraSemanticState::Fault:
      return "fault";
  }
  return "pending";
}

}  // namespace washbot
