#include "washbot_base_driver/protocol5_spray.hpp"

#include <stdexcept>

namespace washbot::protocol5
{
using protocol4::wire::push_u16;
using protocol4::wire::read_u16;

std::vector<uint8_t> encode_spray_command(uint16_t sequence, const SprayCommand &command)
{
  if (command.session_id == 0 || command.water_on > 1 || command.foam_on > 1) {
    throw std::invalid_argument("invalid SPRAY_COMMAND schema");
  }
  std::vector<uint8_t> payload;
  push_u16(payload, command.session_id);
  push_u16(payload, command.height_mm);
  push_u16(payload, command.pitch_axis_mrad);
  payload.push_back(command.water_on);
  payload.push_back(command.foam_on);
  return protocol4::encode_envelope(static_cast<protocol4::MessageType>(0x15), sequence, payload);
}
std::vector<uint8_t> encode_spray_state(uint16_t sequence, const SprayState &state)
{
  if (state.water_on > 1 || state.foam_on > 1 || (state.status & 0xFCU) != 0) {
    throw std::invalid_argument("invalid SPRAY_STATE schema");
  }
  std::vector<uint8_t> payload;
  push_u16(payload, state.height_mm);
  push_u16(payload, state.pitch_axis_mrad);
  payload.push_back(state.water_on);
  payload.push_back(state.foam_on);
  payload.push_back(state.status);
  return protocol4::encode_envelope(static_cast<protocol4::MessageType>(0x15), sequence, payload);
}
SprayDecodeError decode_spray_command(const protocol4::Frame &frame, SprayCommand &command)
{
  if (static_cast<uint8_t>(frame.type) != 0x15) return SprayDecodeError::WrongType;
  if (frame.payload.size() != 8) return SprayDecodeError::InvalidLength;
  const auto *data = frame.payload.data();
  if (read_u16(data) == 0 || data[6] > 1 || data[7] > 1)
    return SprayDecodeError::InvalidValue;
  command = {read_u16(data), read_u16(data + 2), read_u16(data + 4), data[6], data[7]};
  return SprayDecodeError::None;
}
SprayDecodeError decode_spray_state(const protocol4::Frame &frame, SprayState &state)
{
  if (static_cast<uint8_t>(frame.type) != 0x15) return SprayDecodeError::WrongType;
  if (frame.payload.size() != 7) return SprayDecodeError::InvalidLength;
  const auto *data = frame.payload.data();
  if (data[4] > 1 || data[5] > 1) return SprayDecodeError::InvalidValue;
  state = {read_u16(data), read_u16(data + 2), data[4], data[5], data[6]};
  return SprayDecodeError::None;
}
bool SprayConfig::calibrated() const
{
  return enabled && height_min >= 0 && height_max >= height_min && height_max <= 65535 &&
    pitch_min >= 0 && pitch_max >= pitch_min && pitch_max <= 65535 &&
    stopped_linear >= 0 && stopped_angular >= 0 && stopped_samples > 0;
}
bool SprayController::gate_valid() const
{
  return config_.calibrated() && gate_.ready && gate_.session != 0 && gate_.boot != 0 &&
    gate_.capability && gate_.task_allowed && !gate_.inhibited && gate_.fault == 0 &&
    gate_.mode == 5 && gate_.state == 2;
}
bool SprayController::fresh(TimePoint now) const
{
  return have_feedback && now - feedback_time_ < std::chrono::milliseconds(300);
}
bool SprayController::task_gate(TimePoint now) const
{
  return gate_valid() && fresh(now) && acknowledged && authorized && post_ack_feedback;
}
void SprayController::revoke(const std::string &message)
{
  if (authorized || pending) exit_requested_ = true;
  authorized = false;
  pending = false;
  acknowledged = false;
  post_ack_feedback = false;
  target_complete = false;
  have_target_ = false;
  frame_.clear();
  reason = message;
}
bool SprayController::take_exit_request()
{
  const bool requested = exit_requested_;
  exit_requested_ = false;
  return requested;
}
void SprayController::update_gate(const SprayGate &gate, TimePoint now)
{
  if (gate.session != gate_.session || gate.boot != gate_.boot) {
    revoke("session_or_boot_changed");
    if (gate.boot != gate_.boot) feedback_sequence_.reset();
    have_feedback = false;
    issued_ = 0;
    next_sequence_ = 0;
  }
  gate_ = gate;
  if (!gate_valid() && (pending || authorized || reason == "initialization"))
    revoke("safety_gate_closed");
  else if ((pending || authorized) && !fresh(now)) revoke("spray_state_stale");
}
bool SprayController::reject(ResultCode code, uint16_t value, const char *message)
{
  ++rejected_commands;
  result = static_cast<uint8_t>(code);
  detail = value;
  revoke(message);
  return false;
}
bool SprayController::request(SprayCommand command, TimePoint now)
{
  if (!gate_.capability) return reject(ResultCode::UnsupportedCapability, 4, "missing_capability");
  if (!config_.calibrated()) return reject(ResultCode::InvalidState, 0, "calibration_unconfirmed");
  if (command.height_mm < config_.height_min || command.height_mm > config_.height_max)
    return reject(ResultCode::InvalidValue, 2, "height_out_of_range");
  if (command.pitch_axis_mrad < config_.pitch_min || command.pitch_axis_mrad > config_.pitch_max)
    return reject(ResultCode::InvalidValue, 4, "pitch_out_of_range");
  if (command.water_on > 1) return reject(ResultCode::InvalidValue, 6, "invalid_water");
  if (command.foam_on > 1) return reject(ResultCode::InvalidValue, 7, "invalid_foam");
  if (gate_.fault) return reject(ResultCode::FaultActive, gate_.fault, "fault_active");
  if (!gate_valid() || !fresh(now))
    return reject(ResultCode::InvalidState, (gate_.mode << 8) | gate_.state, "gate_closed");
  if ((!have_target_ || target_.height_mm != command.height_mm ||
    target_.pitch_axis_mrad != command.pitch_axis_mrad) && !gate_.stopped)
    return reject(ResultCode::InvalidState, (gate_.mode << 8) | gate_.state, "chassis_not_stopped");
  if (issued_ >= 65536U) return reject(ResultCode::StaleSequence, 0, "sequence_space_exhausted");
  if (authorized && have_target_ && target_.height_mm == command.height_mm &&
    target_.pitch_axis_mrad == command.pitch_axis_mrad && target_.water_on == command.water_on &&
    target_.foam_on == command.foam_on) {
    return true;
  }
  command.session_id = gate_.session;
  target_ = command;
  have_target_ = true;
  sequence = next_sequence_++;
  ++issued_;
  frame_ = encode_spray_command(sequence, target_);
  pending = true;
  authorized = true;
  acknowledged = false;
  post_ack_feedback = false;
  target_complete = false;
  attempts = 0;
  result = 0;
  detail = 0;
  reason = "pending_ack";
  return true;
}
std::vector<uint8_t> SprayController::tick(TimePoint now)
{
  if ((pending || authorized) && (!gate_valid() || !fresh(now))) revoke("safety_or_stale");
  if (!pending) return {};
  if (attempts != 0 && now - sent_time_ < std::chrono::milliseconds(200)) return {};
  if (attempts == 6) { ++ack_timeouts; revoke("ack_timeout"); return {}; }
  ++attempts;
  sent_time_ = now;
  return frame_;
}
bool SprayController::response(const TransactionResponse &response, bool ack, TimePoint now)
{
  if ((pending || authorized) && (!gate_valid() || !fresh(now))) {
    revoke("response_safety_or_stale");
  }
  if (pending && attempts == 6 && now - sent_time_ >= std::chrono::milliseconds(200)) {
    ++ack_timeouts;
    revoke("ack_timeout");
  }
  if (!pending || attempts == 0 || response.request_type != 0x15 ||
    response.request_seq != sequence || response.context_id != gate_.session) {
    ++unexpected_responses;
    return false;
  }
  result = static_cast<uint8_t>(response.result_code);
  detail = response.detail;
  if (!ack || response.result_code != ResultCode::Accepted || response.detail != 0) {
    ++failed_responses;
    revoke("nack_or_invalid_ack");
    return true;
  }
  pending = false;
  acknowledged = true;
  ++accepted_responses;
  ack_time_ = now;
  reason = "accepted_completion_unproven";
  return true;
}
bool SprayController::observe(uint16_t sequence, const SprayState &state, TimePoint now)
{
  if (state.water_on > 1 || state.foam_on > 1) { ++rejected_samples; return false; }
  if (have_feedback && !fresh(now)) {
    revoke("spray_state_stale");
  }
  if (feedback_sequence_.accept(sequence) != SequenceTracker::Result::Accepted) {
    ++rejected_samples;
    return false;
  }
  feedback = state;
  if ((state.status & 0xFCU) != 0) ++reserved_samples;
  feedback.status &= 3U;
  have_feedback = true;
  feedback_time_ = now;
  post_ack_feedback = acknowledged && now > ack_time_;
  target_complete = false;
  return true;
}
}
