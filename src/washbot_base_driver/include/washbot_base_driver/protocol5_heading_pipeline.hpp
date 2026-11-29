#pragma once

#include <cmath>
#include <cstdint>

#include "washbot_base_driver/protocol5_heading_buffer.hpp"
#include "washbot_base_driver/protocol5_heading_envelope.hpp"
#include "washbot_base_driver/protocol5_heading_safety.hpp"

namespace washbot::protocol5
{

struct HeadingPipelineOutput
{
  bool active{false};  // false means explicit STOP, not a zero-heading command.
  double vx_mps{0.0};
  double heading_rad{0.0};
  uint16_t valid_ms{0U};
  HeadingSafetyResult safety{HeadingSafetyResult::Allowed};
  HeadingEnvelopeResult envelope{HeadingEnvelopeResult::Unavailable};
  int64_t expires_steady_ns{0};
  bool hold_last_wire{false};  // no transmit; bounded by a previously sent lease
};

// The caller serializes access and supplies identity-bound, fresh evidence.
// This class never sends bytes or grants a motion permission on its own.
class HeadingPipeline
{
public:
  HeadingReject admit(
    const HeadingGateRequest &request, const HeadingGateContext &context,
    int64_t received_steady_ns, int timeout_ms)
  {
    return buffer_.admit(request, context, received_steady_ns, timeout_ms);
  }

  HeadingPipelineOutput tick(
    const HeadingGateContext &context, HeadingSafetyInput safety,
    HeadingEnvelopeInput envelope, int64_t now_steady_ns, uint16_t wire_valid_ms)
  {
    if (!context.motion_ready && buffer_.has_active()) {
      buffer_.abort();
      return {};
    }
    const auto command = buffer_.active_command(context, now_steady_ns, wire_valid_ms);
    if (!command.has_value()) {
      return {};
    }
    envelope.requested_vx_m_s = !command->can_transmit &&
      std::abs(last_wire_vx_mps_) > std::abs(command->vx_mps) ?
      last_wire_vx_mps_ : command->vx_mps;
    const auto bounds = evaluate_heading_envelope(envelope);
    safety.composite_motion_verified = bounds.result == HeadingEnvelopeResult::Allowed;
    const auto decision = evaluate_heading_safety(safety, command->vx_mps);
    if (decision.result != HeadingSafetyResult::Allowed) {
      buffer_.abort();
      return {false, 0.0, 0.0, 0U, decision.result, bounds.result};
    }
    if (!command->can_transmit) {
      const auto wire = evaluate_heading_safety(safety, last_wire_vx_mps_);
      if (wire.result != HeadingSafetyResult::Allowed ||
          std::abs(wire.vx_mps - last_wire_vx_mps_) > 1.0e-9)
      {
        buffer_.abort();
        const auto reason = wire.result == HeadingSafetyResult::Allowed ?
          HeadingSafetyResult::LinearLimit : wire.result;
        return {false, 0.0, 0.0, 0U, reason, bounds.result};
      }
    }
    return {
      command->can_transmit, decision.vx_mps, command->heading_rad, command->valid_ms,
      decision.result, bounds.result, command->expires_steady_ns, !command->can_transmit};
  }

  bool note_wire_sent(
    int64_t started_ns, uint16_t valid_ms, int64_t request_expiry_ns, double wire_vx_mps) noexcept
  {
    if (!std::isfinite(wire_vx_mps)) {
      buffer_.abort();
      return false;
    }
    if (!buffer_.note_wire_sent(started_ns, valid_ms, request_expiry_ns)) {
      return false;
    }
    last_wire_vx_mps_ = wire_vx_mps;
    return true;
  }

  const std::string &owner_id() const noexcept {return buffer_.owner_id();}
  HeadingReject blocked_reason() const noexcept {return buffer_.blocked_reason();}
  void reset() noexcept {buffer_.reset();}
  void clear() noexcept {buffer_.clear();}
  void abort() noexcept {buffer_.abort();}

private:
  HeadingBuffer buffer_;
  double last_wire_vx_mps_{0.0};
};

}  // namespace washbot::protocol5
