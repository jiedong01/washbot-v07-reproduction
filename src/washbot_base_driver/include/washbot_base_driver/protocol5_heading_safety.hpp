#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace washbot::protocol5
{

// TrackedHeadingPid_Update rejects configurations above 0.75 rad/s. The
// fixed MCU interface has no host-controlled angular-rate cap, so a lower
// reported ultrasonic rotation limit cannot be enforced by scaling a heading.
constexpr uint16_t kMcuHeadingRateUpperBoundMradS = 750U;

struct HeadingSafetyInput
{
  bool imu_fresh{false};
  bool mcu_rate_bound_known{false};
  // Must be backed by a separate conservative combined-motion assessment.
  // Individual limits or a device build ID alone are not such evidence.
  bool composite_motion_verified{false};
  bool ultrasonic_fresh{false};
  bool ultrasonic_gate_enabled{false};
  uint8_t valid_mask{0U};
  uint8_t stop_mask{0U};
  uint8_t hard_stop_mask{0U};
  uint8_t fault_mask{0U};
  uint16_t forward_limit_mm_s{0U};
  uint16_t reverse_limit_mm_s{0U};
  uint16_t rotation_limit_mrad_s{0U};
};

enum class HeadingSafetyResult
{
  Allowed,
  ImuUnavailable,
  UltrasonicUnavailable,
  Obstacle,
  RotationLimit,
  CompositeMotionUnverified,
  LinearLimit,
};

struct HeadingSafetyDecision
{
  HeadingSafetyResult result{HeadingSafetyResult::UltrasonicUnavailable};
  double vx_mps{0.0};
};

// Acceleration smoothing must never retain a command above the current safety
// limit, including when a limit decreases or the requested direction changes.
inline double clamp_ramped_velocity(double ramped_vx_mps, double allowed_vx_mps) noexcept
{
  if (!std::isfinite(ramped_vx_mps) || !std::isfinite(allowed_vx_mps)) {
    return 0.0;
  }
  return allowed_vx_mps >= 0.0 ?
    std::clamp(ramped_vx_mps, 0.0, allowed_vx_mps) :
    std::clamp(ramped_vx_mps, allowed_vx_mps, 0.0);
}

inline HeadingSafetyDecision evaluate_heading_safety(
  const HeadingSafetyInput &input, double vx_mps) noexcept
{
  if (!input.imu_fresh) {
    return {HeadingSafetyResult::ImuUnavailable, 0.0};
  }
  if (!input.ultrasonic_gate_enabled || !input.ultrasonic_fresh ||
      (input.valid_mask & 0x0FU) != 0x0FU)
  {
    return {HeadingSafetyResult::UltrasonicUnavailable, 0.0};
  }
  // Heading control can rotate even when vx is zero or the target is currently
  // aligned. Preserve protection for all channels throughout active control.
  if (((input.stop_mask | input.hard_stop_mask | input.fault_mask) & 0x0FU) != 0U) {
    return {HeadingSafetyResult::Obstacle, 0.0};
  }
  if (!input.mcu_rate_bound_known ||
      input.rotation_limit_mrad_s < kMcuHeadingRateUpperBoundMradS) {
    return {HeadingSafetyResult::RotationLimit, 0.0};
  }
  if (!input.composite_motion_verified) {
    return {HeadingSafetyResult::CompositeMotionUnverified, 0.0};
  }
  if (!std::isfinite(vx_mps)) {
    return {HeadingSafetyResult::LinearLimit, 0.0};
  }
  if (vx_mps > 0.0) {
    const double limit = static_cast<double>(input.forward_limit_mm_s) / 1000.0;
    if (limit <= 0.0) {
      return {HeadingSafetyResult::LinearLimit, 0.0};
    }
    return {HeadingSafetyResult::Allowed, std::min(vx_mps, limit)};
  }
  if (vx_mps < 0.0) {
    const double limit = static_cast<double>(input.reverse_limit_mm_s) / 1000.0;
    if (limit <= 0.0) {
      return {HeadingSafetyResult::LinearLimit, 0.0};
    }
    return {HeadingSafetyResult::Allowed, std::max(vx_mps, -limit)};
  }
  return {HeadingSafetyResult::Allowed, 0.0};
}

}  // namespace washbot::protocol5
