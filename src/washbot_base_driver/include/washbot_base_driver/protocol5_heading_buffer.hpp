#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <optional>

#include "washbot_base_driver/protocol5_heading_gate.hpp"

namespace washbot::protocol5
{

struct BufferedHeadingCommand
{
  double vx_mps{0.0};
  double heading_rad{0.0};
  uint16_t valid_ms{0U};
  int64_t expires_steady_ns{0};
  bool can_transmit{false};
};

// Call under the driver's command mutex. A conflict or an expired active input
// cannot resume within the same runtime context, even if fresh packets arrive.
class HeadingBuffer
{
public:
  HeadingReject admit(
    const HeadingGateRequest &request, const HeadingGateContext &context,
    int64_t received_steady_ns, int timeout_ms)
  {
    if (!synchronize_context(context)) {
      abort();
      return HeadingReject::Identity;
    }
    if (active_ && (received_steady_ns >= expires_steady_ns_ ||
        (last_wire_until_ns_ > 0 && received_steady_ns >= last_wire_until_ns_)))
    {
      // Do not revive motion after either the upstream request or the last
      // actually transmitted MCU lease expired, even if the timer was delayed.
      abort();
    }
    // An inhibited session must still accept its authenticated, fresh STOP;
    // the latch is retained so that STOP cannot silently re-enable motion.
    if (blocked_ != HeadingReject::None && request.mode != 0U) {
      return blocked_;
    }
    if (received_steady_ns < 0 || timeout_ms <= 0) {
      return HeadingReject::Invalid;
    }
    const auto rejection = gate_.admit(request, context);
    if (rejection == HeadingReject::Publisher) {
      clear();
      if (blocked_ == HeadingReject::None) {
        blocked_ = rejection;
      }
      return rejection;
    }
    if (rejection != HeadingReject::None) {
      return rejection;
    }
    if (request.mode == 0U) {
      clear();
      return HeadingReject::None;
    }

    // Future clock tolerance is never added to the usable lifetime.
    const int64_t age_ns = std::max<int64_t>(0, context.now_ns - request.stamp_ns);
    const int64_t validity_ns = static_cast<int64_t>(request.valid_ms) * 1'000'000;
    const int64_t timeout_ns = static_cast<int64_t>(timeout_ms) * 1'000'000;
    const int64_t remaining_ns = std::min(validity_ns - age_ns, timeout_ns);
    if (remaining_ns <= 0 ||
        received_steady_ns > std::numeric_limits<int64_t>::max() - remaining_ns)
    {
      clear();
      return HeadingReject::Stale;
    }
    active_ = true;
    active_sequence_ = request.sequence;
    vx_mps_ = request.vx_mps;
    heading_rad_ = request.heading_rad;
    expires_steady_ns_ = received_steady_ns + remaining_ns;
    return HeadingReject::None;
  }

  std::optional<BufferedHeadingCommand> active_command(
    const HeadingGateContext &context, int64_t now_steady_ns, uint16_t wire_valid_ms)
  {
    if (!synchronize_context(context)) {
      abort();
      return std::nullopt;
    }
    if (!active_ || blocked_ != HeadingReject::None) {
      clear();
      return std::nullopt;
    }
    if (now_steady_ns >= expires_steady_ns_ ||
        (last_wire_until_ns_ > 0 && now_steady_ns >= last_wire_until_ns_))
    {
      abort();
      return std::nullopt;
    }
    // Keep the MCU lease constant across identical heartbeats: its approved
    // heartbeat comparison includes valid_ms. Never issue a lease longer than
    // the upstream command's remaining lifetime.
    const int64_t remaining_ms = (expires_steady_ns_ - now_steady_ns) / 1'000'000;
    if (!context.motion_ready || wire_valid_ms < 50U || wire_valid_ms > 300U) {
      abort();
      return std::nullopt;
    }
    if (remaining_ms < wire_valid_ms) {
      // Do not issue a new wire lease that would outlive the request. A prior
      // successful transmission of this same request may remain effective only
      // until its own conservative wire deadline; it is never retransmitted.
      if (last_wire_sequence_ != active_sequence_ ||
          last_wire_request_expiry_ns_ != expires_steady_ns_ ||
          now_steady_ns >= last_wire_until_ns_)
      {
        abort();
        return std::nullopt;
      }
      return BufferedHeadingCommand{vx_mps_, heading_rad_, wire_valid_ms, expires_steady_ns_, false};
    }
    return BufferedHeadingCommand{vx_mps_, heading_rad_, wire_valid_ms, expires_steady_ns_, true};
  }

  // Call only after a successful wire write, using a timestamp captured no
  // later than the write. The remembered deadline never extends the source.
  bool note_wire_sent(int64_t started_ns, uint16_t valid_ms, int64_t request_expiry_ns) noexcept
  {
    const int64_t duration_ns = static_cast<int64_t>(valid_ms) * 1'000'000;
    if (!active_ || blocked_ != HeadingReject::None || started_ns < 0 ||
        valid_ms < 50U || valid_ms > 300U || request_expiry_ns != expires_steady_ns_ ||
        started_ns > std::numeric_limits<int64_t>::max() - duration_ns ||
        started_ns + duration_ns > request_expiry_ns)
    {
      abort();
      return false;
    }
    last_wire_sequence_ = active_sequence_;
    last_wire_request_expiry_ns_ = request_expiry_ns;
    last_wire_until_ns_ = started_ns + duration_ns;
    return true;
  }

  bool has_active() const noexcept {return active_;}
  HeadingReject blocked_reason() const noexcept {return blocked_;}
  const std::string &owner_id() const noexcept {return gate_.owner_id();}

  // The driver may call this only after independently verifying a safe owner release.
  void reset() noexcept
  {
    clear();
    gate_.reset();
    blocked_ = HeadingReject::None;
    boot_id_ = session_id_ = 0U;
    generation_ = 0U;
  }

  void clear() noexcept
  {
    active_ = false;
    vx_mps_ = 0.0;
    heading_rad_ = 0.0;
    expires_steady_ns_ = 0;
    active_sequence_ = last_wire_sequence_ = 0U;
    last_wire_request_expiry_ns_ = last_wire_until_ns_ = 0;
  }

  void abort() noexcept
  {
    clear();
    if (blocked_ == HeadingReject::None) {
      blocked_ = HeadingReject::Inhibited;
    }
  }

private:
  bool synchronize_context(const HeadingGateContext &context)
  {
    if (context.boot_id == 0U || context.session_id == 0U || context.generation == 0U) {
      return false;
    }
    if (context.boot_id != boot_id_ || context.session_id != session_id_ ||
        context.generation != generation_)
    {
      clear();
      gate_.reset();
      blocked_ = HeadingReject::None;
      boot_id_ = context.boot_id;
      session_id_ = context.session_id;
      generation_ = context.generation;
    }
    return true;
  }

  HeadingGate gate_;
  HeadingReject blocked_{HeadingReject::None};
  uint16_t boot_id_{0U};
  uint16_t session_id_{0U};
  uint64_t generation_{0U};
  bool active_{false};
  double vx_mps_{0.0};
  double heading_rad_{0.0};
  int64_t expires_steady_ns_{0};
  uint64_t active_sequence_{0U};
  uint64_t last_wire_sequence_{0U};
  int64_t last_wire_request_expiry_ns_{0};
  int64_t last_wire_until_ns_{0};
};

}  // namespace washbot::protocol5
