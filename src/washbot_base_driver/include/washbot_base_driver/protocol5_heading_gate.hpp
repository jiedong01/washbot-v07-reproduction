#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>

namespace washbot::protocol5
{

// Admission is independent of ROS transport. The caller must serialize access
// with the command cache and recheck safety before transmitting a frame.
struct HeadingGateRequest
{
  uint8_t mode{0U};       // 0: STOP; 1: absolute heading control
  uint8_t reference{0U};  // 1: IMU power-on reference
  double vx_mps{0.0};
  double heading_rad{0.0};
  uint16_t boot_id{0U};
  uint16_t session_id{0U};
  uint64_t generation{0U};
  uint64_t sequence{0U};
  int64_t stamp_ns{0};
  uint16_t valid_ms{0U};
  // Opaque publisher GID; never logged as an authentication credential.
  std::string publisher_id;
};

struct HeadingGateContext
{
  uint16_t boot_id{0U};
  uint16_t session_id{0U};
  uint64_t generation{0U};
  int64_t now_ns{0};
  double max_speed_mps{0.0};
  bool motion_ready{false};
};

enum class HeadingReject
{
  None,
  Invalid,
  Identity,
  Stale,
  Sequence,
  Publisher,
  Inhibited,
};

class HeadingGate
{
public:
  HeadingReject admit(const HeadingGateRequest &request, const HeadingGateContext &context)
  {
    if (context.boot_id == 0U || context.session_id == 0U || context.generation == 0U) {
      reset();
      return HeadingReject::Identity;
    }
    if (context.boot_id != boot_id_ || context.session_id != session_id_ ||
        context.generation != generation_)
    {
      reset();
      boot_id_ = context.boot_id;
      session_id_ = context.session_id;
      generation_ = context.generation;
    }
    if (request.boot_id != boot_id_ || request.session_id != session_id_ ||
        request.generation != generation_)
    {
      return HeadingReject::Identity;
    }
    constexpr double kPi = 3.14159265358979323846;
    if (request.mode > 1U || request.reference != 1U ||
        !std::isfinite(request.vx_mps) || !std::isfinite(request.heading_rad) ||
        !std::isfinite(context.max_speed_mps) || context.max_speed_mps <= 0.0 ||
        std::abs(request.vx_mps) > context.max_speed_mps ||
        request.heading_rad < -kPi || request.heading_rad > kPi ||
        request.valid_ms < 50U || request.valid_ms > 300U ||
        request.sequence == 0U || request.publisher_id.empty() ||
        std::all_of(request.publisher_id.begin(), request.publisher_id.end(),
          [](char value) { return value == '\0'; }) ||
        (request.mode == 0U && (request.vx_mps != 0.0 || request.heading_rad != 0.0)))
    {
      return HeadingReject::Invalid;
    }
    if (request.stamp_ns < 0 || context.now_ns < 0) {
      return HeadingReject::Stale;
    }
    // A small explicit tolerance allows clock delivery skew but never extends
    // the validity window: the transmission cache must use steady-clock age.
    constexpr int64_t kMaxFutureSkewNs = 20'000'000;
    if ((request.stamp_ns > context.now_ns &&
         request.stamp_ns - context.now_ns > kMaxFutureSkewNs) ||
        (request.stamp_ns <= context.now_ns &&
         context.now_ns - request.stamp_ns >= static_cast<int64_t>(request.valid_ms) * 1'000'000))
    {
      return HeadingReject::Stale;
    }
    if (request.mode == 1U && !context.motion_ready) {
      return HeadingReject::Inhibited;
    }
    if (!owner_.empty() && request.publisher_id != owner_) {
      return HeadingReject::Publisher;
    }
    if (request.sequence <= last_sequence_) {
      return HeadingReject::Sequence;
    }
    if (owner_.empty()) {
      owner_ = request.publisher_id;
    }
    last_sequence_ = request.sequence;
    return HeadingReject::None;
  }

  const std::string &owner_id() const noexcept {return owner_;}

  void reset()
  {
    boot_id_ = 0U;
    session_id_ = 0U;
    generation_ = 0U;
    last_sequence_ = 0U;
    owner_.clear();
  }

private:
  uint16_t boot_id_{0U};
  uint16_t session_id_{0U};
  uint64_t generation_{0U};
  uint64_t last_sequence_{0U};
  std::string owner_;
};

}  // namespace washbot::protocol5
