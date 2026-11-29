#include "washbot_base_driver/protocol5_heading_envelope.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace
{
using washbot::protocol5::HeadingEnvelopeInput;
using washbot::protocol5::HeadingEnvelopeResult;
using washbot::protocol5::evaluate_heading_envelope;

HeadingEnvelopeInput input()
{
  HeadingEnvelopeInput v;
  v.parameters_available = true;
  v.feedback_available = true;
  v.valid_mask = 0x0F;
  v.distance_mm = {{1000, 1000, 1000, 1000}};
  v.sensor_radius_m = 0.2;
  v.control_delay_s = 0.3;
  v.brake_deceleration_m_s2 = 0.4;
  v.stop_margin_m = 0.1;
  v.mcu_max_turn_rad_s = 0.75;
  v.requested_vx_m_s = 0.05;
  return v;
}
}  // namespace

TEST(Protocol5HeadingEnvelope, RequiresAllEvidence)
{
  auto v = input();
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Allowed);
  v.parameters_available = false;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Unavailable);
  v = input();
  v.feedback_available = false;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Unavailable);
  v = input();
  v.valid_mask = 0x07;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Unavailable);
  v = input();
  v.distance_mm[2] = 0xFFFF;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Unavailable);
}

TEST(Protocol5HeadingEnvelope, UsesCombinedWorstCaseNotIndependentAxisLimits)
{
  auto v = input();
  // 0.05 + 0.2 * 0.75 = 0.20 m/s closing.
  // 0.1 + 0.20 * 0.3 + 0.20^2 / (2 * 0.4) = 0.21 m.
  v.distance_mm = {{211, 1000, 1000, 1000}};
  const auto allowed = evaluate_heading_envelope(v);
  EXPECT_EQ(allowed.result, HeadingEnvelopeResult::Allowed);
  EXPECT_NEAR(allowed.required_distance_m, 0.21, 1e-12);
  v.distance_mm[0] = 210;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::TooClose);
  v.requested_vx_m_s = 0.0;
  v.distance_mm[0] = 170;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::TooClose);
}

TEST(Protocol5HeadingEnvelope, IncludesAppliedAndMeasuredVelocityMagnitudes)
{
  auto v = input();
  v.actual_vx_m_s = -0.20;
  v.applied_wz_rad_s = -1.0;
  // Closing = 0.20 + 0.2 * 1.0 = 0.40 m/s; threshold = 0.42 m.
  v.distance_mm[3] = 420;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::TooClose);
  v.distance_mm[3] = 421;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Allowed);
}

TEST(Protocol5HeadingEnvelope, InvalidAndUnboundedInputsFailClosed)
{
  auto v = input();
  v.brake_deceleration_m_s2 = 0.0;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Invalid);
  v = input();
  v.sensor_radius_m = -1.0;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Invalid);
  v = input();
  v.actual_wz_rad_s = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Invalid);
  v = input();
  v.mcu_max_turn_rad_s = 0.0;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Invalid);
}

TEST(Protocol5HeadingEnvelope, ConservativelyRoundsClosingSpeedToFirmwareResolution)
{
  auto v = input();
  v.sensor_radius_m = 0.201;
  v.stop_margin_m = 0.10039;
  v.distance_mm[0] = 211;
  // The MCU rounds 200.75 mm/s closing up to 201 before computing braking.
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::TooClose);
}


TEST(Protocol5HeadingEnvelope, IncludesMcuAcquisitionAndHostDelayBudgets)
{
  washbot::protocol5::HeadingDelayBudgetInput budget;
  budget.timing_evidence_available = true;
  budget.configured_delay_ms = 150;
  budget.trigger_count = 2;
  budget.acquisition_round_ms = 750;
  budget.transaction_timeout_ms = 160;
  budget.task_jitter_ms = 20;
  budget.measurement_age_bound_ms = 100;
  budget.host_delay_bound_ms = 20;
  const auto delay = washbot::protocol5::heading_delay_budget_seconds(budget);
  ASSERT_TRUE(delay.has_value());
  EXPECT_NEAR(*delay, 1.95, 1e-12);
  auto v = input();
  v.control_delay_s = *delay;
  v.distance_mm[0] = 530;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::TooClose);
  v.distance_mm[0] = 541;
  EXPECT_EQ(evaluate_heading_envelope(v).result, HeadingEnvelopeResult::Allowed);
}

TEST(Protocol5HeadingEnvelope, RefusesIncompleteOrUnboundedDelayEvidence)
{
  washbot::protocol5::HeadingDelayBudgetInput budget;
  EXPECT_FALSE(washbot::protocol5::heading_delay_budget_seconds(budget));
  budget.timing_evidence_available = true;
  budget.trigger_count = 2;
  budget.acquisition_round_ms = 750;
  budget.transaction_timeout_ms = 160;
  EXPECT_FALSE(washbot::protocol5::heading_delay_budget_seconds(budget));
  budget.host_delay_bound_ms = 20;
  budget.trigger_count = std::numeric_limits<uint32_t>::max();
  EXPECT_FALSE(washbot::protocol5::heading_delay_budget_seconds(budget));
}
