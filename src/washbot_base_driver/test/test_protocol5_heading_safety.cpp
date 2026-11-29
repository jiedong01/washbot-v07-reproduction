#include "washbot_base_driver/protocol5_heading_safety.hpp"
#include "washbot_base_driver/protocol5_source_freshness.hpp"
#include "washbot_base_driver/protocol5_command_echo_window.hpp"

#include <gtest/gtest.h>

namespace
{
using washbot::protocol5::HeadingSafetyInput;
using washbot::protocol5::HeadingSafetyResult;
using washbot::protocol5::evaluate_heading_safety;

HeadingSafetyInput ready()
{
  HeadingSafetyInput input;
  input.imu_fresh = true;
  input.mcu_rate_bound_known = true;
  input.composite_motion_verified = true;
  input.ultrasonic_fresh = true;
  input.ultrasonic_gate_enabled = true;
  input.valid_mask = 0x0F;
  input.forward_limit_mm_s = 200;
  input.reverse_limit_mm_s = 100;
  input.rotation_limit_mrad_s = 750;
  return input;
}
}  // namespace

TEST(Protocol5HeadingSafety, RequiresFreshImuAndAllUltrasonicChannels)
{
  auto input = ready();
  EXPECT_EQ(evaluate_heading_safety(input, 0.05).result, HeadingSafetyResult::Allowed);
  input.imu_fresh = false;
  EXPECT_EQ(evaluate_heading_safety(input, 0.05).result, HeadingSafetyResult::ImuUnavailable);
  input = ready();
  input.valid_mask = 0x07;
  EXPECT_EQ(evaluate_heading_safety(input, 0.05).result, HeadingSafetyResult::UltrasonicUnavailable);
  input = ready();
  input.ultrasonic_gate_enabled = false;
  EXPECT_EQ(evaluate_heading_safety(input, 0.05).result, HeadingSafetyResult::UltrasonicUnavailable);
}

TEST(Protocol5HeadingSafety, BlocksObstaclesEvenIfTranslationIsZero)
{
  auto input = ready();
  input.stop_mask = 0x08;
  EXPECT_EQ(evaluate_heading_safety(input, 0.0).result, HeadingSafetyResult::Obstacle);
  input = ready();
  input.fault_mask = 0x01;
  EXPECT_EQ(evaluate_heading_safety(input, 0.0).result, HeadingSafetyResult::Obstacle);
}

TEST(Protocol5HeadingSafety, DoesNotAssumeTargetSlewLimitsMcuAngularRate)
{
  auto input = ready();
  input.mcu_rate_bound_known = false;
  EXPECT_EQ(evaluate_heading_safety(input, 0.0).result, HeadingSafetyResult::RotationLimit);
  input.mcu_rate_bound_known = true;
  input.rotation_limit_mrad_s = 749;
  EXPECT_EQ(evaluate_heading_safety(input, 0.0).result, HeadingSafetyResult::RotationLimit);
  input.rotation_limit_mrad_s = 750;
  EXPECT_EQ(evaluate_heading_safety(input, 0.0).result, HeadingSafetyResult::Allowed);
}

TEST(Protocol5HeadingSafety, LimitsLinearSpeedWithoutAffectingHeading)
{
  auto input = ready();
  input.forward_limit_mm_s = 30;
  const auto forward = evaluate_heading_safety(input, 0.05);
  EXPECT_EQ(forward.result, HeadingSafetyResult::Allowed);
  EXPECT_DOUBLE_EQ(forward.vx_mps, 0.03);
  input.reverse_limit_mm_s = 20;
  const auto reverse = evaluate_heading_safety(input, -0.05);
  EXPECT_EQ(reverse.result, HeadingSafetyResult::Allowed);
  EXPECT_DOUBLE_EQ(reverse.vx_mps, -0.02);
  input.reverse_limit_mm_s = 0;
  EXPECT_EQ(evaluate_heading_safety(input, -0.05).result, HeadingSafetyResult::LinearLimit);
}

TEST(Protocol5HeadingSafety, SeparateLimitsDoNotProveCombinedMotionSafety)
{
  auto input = ready();
  input.composite_motion_verified = false;
  EXPECT_EQ(evaluate_heading_safety(input, 0.05).result,
            HeadingSafetyResult::CompositeMotionUnverified);
  EXPECT_EQ(evaluate_heading_safety(input, 0.0).result,
            HeadingSafetyResult::CompositeMotionUnverified);
}


TEST(Protocol5SourceFreshness, RejectsBaseOrSystemFramesBehindOtherStream)
{
  using washbot::protocol5::SourceFreshness;
  using washbot::protocol5::compare_source_stamps;
  EXPECT_EQ(compare_source_stamps(1000, 1199, 200, 300), SourceFreshness::Coherent);
  EXPECT_EQ(compare_source_stamps(1000, 1200, 200, 300), SourceFreshness::BaseBehind);
  EXPECT_EQ(compare_source_stamps(1299, 1000, 200, 300), SourceFreshness::Coherent);
  EXPECT_EQ(compare_source_stamps(1300, 1000, 200, 300), SourceFreshness::SystemBehind);
}

TEST(Protocol5SourceFreshness, WrapAndAmbiguousHalfCycleAreHandled)
{
  using washbot::protocol5::SourceFreshness;
  using washbot::protocol5::compare_source_stamps;
  EXPECT_EQ(compare_source_stamps(0xFFFFFFF0U, 0x10U, 200, 300), SourceFreshness::Coherent);
  EXPECT_EQ(compare_source_stamps(0xFFFFFF00U, 0x10U, 200, 300), SourceFreshness::BaseBehind);
  EXPECT_EQ(compare_source_stamps(0x10U, 0xFFFFFE00U, 200, 300), SourceFreshness::SystemBehind);
  EXPECT_EQ(compare_source_stamps(0U, 0x80000000U, 200, 300), SourceFreshness::Ambiguous);
  EXPECT_EQ(compare_source_stamps(0U, 0U, 0, 300), SourceFreshness::Ambiguous);
}


TEST(Protocol5CommandEchoWindow, RequiresMatchingRecentSuccessfullySentCommand)
{
  washbot::protocol5::CommandEchoWindow window;
  constexpr int64_t sent = 5'000'000'000;
  EXPECT_FALSE(window.is_fresh(42, 7, sent, 200));
  EXPECT_FALSE(window.record_sent(0, 7, sent));
  ASSERT_TRUE(window.record_sent(42, 7, sent));
  EXPECT_TRUE(window.is_fresh(42, 7, sent + 199'000'000, 200));
  EXPECT_FALSE(window.is_fresh(42, 7, sent + 200'000'000, 200));
  EXPECT_FALSE(window.is_fresh(43, 7, sent + 1, 200));
  EXPECT_FALSE(window.is_fresh(42, 8, sent + 1, 200));
  EXPECT_FALSE(window.is_fresh(42, 7, sent - 1, 200));
}

TEST(Protocol5CommandEchoWindow, SupportsSequenceWrapAndBoundedHistory)
{
  washbot::protocol5::CommandEchoWindow window;
  ASSERT_TRUE(window.record_sent(42, 65535, 1'000'000'000));
  ASSERT_TRUE(window.record_sent(42, 0, 1'020'000'000));
  EXPECT_TRUE(window.is_fresh(42, 65535, 1'040'000'000, 200));
  EXPECT_TRUE(window.is_fresh(42, 0, 1'040'000'000, 200));
  for (uint16_t i = 1; i <= 1025; ++i) {
    ASSERT_TRUE(window.record_sent(42, i, 1'040'000'000 + i));
  }
  EXPECT_FALSE(window.is_fresh(42, 65535, 1'040'002'000, 200));
}

TEST(Protocol5HeadingSafety, RampedVelocityNeverExceedsCurrentSafetyLimit)
{
  using washbot::protocol5::clamp_ramped_velocity;
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(0.048, 0.03), 0.03);
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(0.012, 0.03), 0.012);
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(-0.048, -0.02), -0.02);
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(-0.012, -0.02), -0.012);
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(0.04, 0.0), 0.0);
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(0.04, -0.02), 0.0);
  EXPECT_DOUBLE_EQ(clamp_ramped_velocity(-0.04, 0.02), 0.0);
}
