#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>

namespace washbot::protocol5
{

// All inputs must be backed by the current firmware/transport and sensor
// evidence. In particular, receipt of an ULTRASONIC_STATE is not itself proof
// of the age of the underlying physical measurement.
struct HeadingDelayBudgetInput
{
  bool timing_evidence_available{false};
  uint32_t configured_delay_ms{0U};
  uint32_t trigger_count{0U};
  uint32_t acquisition_round_ms{0U};
  uint32_t transaction_timeout_ms{0U};
  uint32_t task_jitter_ms{0U};
  uint32_t measurement_age_bound_ms{0U};
  uint32_t host_delay_bound_ms{0U};
};

// The MCU's dynamic ultrasonic path adds trigger-count acquisition rounds,
// transaction timeout and task jitter to its configured delay. The host adds
// its own bounded measurement age and processing/transport delay. This is a
// numerical budget, not proof those engineering bounds hold on the robot.
inline std::optional<double> heading_delay_budget_seconds(
  const HeadingDelayBudgetInput &input) noexcept
{
  if (!input.timing_evidence_available || input.trigger_count == 0U ||
      input.acquisition_round_ms == 0U || input.transaction_timeout_ms == 0U ||
      input.host_delay_bound_ms == 0U)
  {
    return std::nullopt;
  }
  const uint64_t total_ms = static_cast<uint64_t>(input.configured_delay_ms) +
    static_cast<uint64_t>(input.trigger_count) * input.acquisition_round_ms +
    input.transaction_timeout_ms + input.task_jitter_ms +
    input.measurement_age_bound_ms + input.host_delay_bound_ms;
  // Reject unrealistic or overflow-prone evidence rather than granting motion.
  if (total_ms > 60'000U) {
    return std::nullopt;
  }
  return static_cast<double>(total_ms) / 1000.0;
}

// Bounds closing speed along any single measured beam by |vx| + r * |wz|.
// This is an additional conservative check, not a guarantee of sensor
// coverage, braking performance, physical stopping, or collision avoidance.
// The caller must obtain and validate parameters and feedback for the current
// identity. A config flag, build ID or bench trace alone is not evidence.
struct HeadingEnvelopeInput
{
  bool parameters_available{false};
  bool feedback_available{false};
  uint8_t valid_mask{0U};
  std::array<uint16_t, 4> distance_mm{};
  double sensor_radius_m{0.0};
  double control_delay_s{0.0};
  double brake_deceleration_m_s2{0.0};
  double stop_margin_m{0.0};
  double mcu_max_turn_rad_s{0.0};
  double requested_vx_m_s{0.0};
  double applied_vx_m_s{0.0};
  double actual_vx_m_s{0.0};
  double applied_wz_rad_s{0.0};
  double actual_wz_rad_s{0.0};
};

enum class HeadingEnvelopeResult
{
  Allowed,
  Unavailable,
  Invalid,
  TooClose,
};

struct HeadingEnvelopeDecision
{
  HeadingEnvelopeResult result{HeadingEnvelopeResult::Unavailable};
  double required_distance_m{0.0};
};

inline HeadingEnvelopeDecision evaluate_heading_envelope(
  const HeadingEnvelopeInput &input) noexcept
{
  if (!input.parameters_available || !input.feedback_available ||
      (input.valid_mask & 0x0FU) != 0x0FU)
  {
    return {HeadingEnvelopeResult::Unavailable, 0.0};
  }
  for (const auto distance : input.distance_mm) {
    if (distance == std::numeric_limits<uint16_t>::max()) {
      return {HeadingEnvelopeResult::Unavailable, 0.0};
    }
  }
  const std::array<double, 10> numbers{{
    input.sensor_radius_m, input.control_delay_s, input.brake_deceleration_m_s2,
    input.stop_margin_m, input.mcu_max_turn_rad_s, input.requested_vx_m_s,
    input.applied_vx_m_s, input.actual_vx_m_s, input.applied_wz_rad_s,
    input.actual_wz_rad_s,
  }};
  if (std::any_of(numbers.begin(), numbers.end(), [](double v) {return !std::isfinite(v);}) ||
      input.sensor_radius_m <= 0.0 || input.control_delay_s < 0.0 ||
      input.brake_deceleration_m_s2 <= 0.0 || input.stop_margin_m <= 0.0 ||
      input.mcu_max_turn_rad_s < 0.75)
  {
    return {HeadingEnvelopeResult::Invalid, 0.0};
  }
  const double linear = std::max({
    std::abs(input.requested_vx_m_s), std::abs(input.applied_vx_m_s),
    std::abs(input.actual_vx_m_s)});
  const double angular = std::max({
    input.mcu_max_turn_rad_s, std::abs(input.applied_wz_rad_s),
    std::abs(input.actual_wz_rad_s)});
  const double unrounded_closing = linear + input.sensor_radius_m * angular;
  // The MCU rounds closing speed upwards to integral mm/s before calculating
  // the braking distance. Do not understate that bound at a threshold edge.
  const double closing = std::ceil(unrounded_closing * 1000.0) / 1000.0;
  const double required = input.stop_margin_m + closing * input.control_delay_s +
    closing * closing / (2.0 * input.brake_deceleration_m_s2);
  if (!std::isfinite(required)) {
    return {HeadingEnvelopeResult::Invalid, 0.0};
  }
  for (const auto distance : input.distance_mm) {
    // A reading at the calculated boundary does not prove clearance.
    if (static_cast<double>(distance) / 1000.0 <= required + 1.0e-9) {
      return {HeadingEnvelopeResult::TooClose, required};
    }
  }
  return {HeadingEnvelopeResult::Allowed, required};
}

}  // namespace washbot::protocol5
