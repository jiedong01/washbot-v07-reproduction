#include "washbot_base_driver/protocol5_heading_pipeline.hpp"

#include <gtest/gtest.h>

namespace
{
using namespace washbot::protocol5;

HeadingGateContext context()
{
  HeadingGateContext c;
  c.boot_id = 7;
  c.session_id = 42;
  c.generation = 9;
  c.now_ns = 1'000'000'000;
  c.max_speed_mps = 0.2;
  c.motion_ready = true;
  return c;
}

HeadingGateRequest request()
{
  HeadingGateRequest c;
  c.mode = 1;
  c.reference = 1;
  c.vx_mps = 0.05;
  c.heading_rad = 1.0;
  c.boot_id = 7;
  c.session_id = 42;
  c.generation = 9;
  c.sequence = 1;
  c.stamp_ns = 1'000'000'000;
  c.valid_ms = 300;
  c.publisher_id = "controller";
  return c;
}

HeadingSafetyInput safety()
{
  HeadingSafetyInput s;
  s.imu_fresh = true;
  s.mcu_rate_bound_known = true;
  s.ultrasonic_fresh = true;
  s.ultrasonic_gate_enabled = true;
  s.valid_mask = 0x0F;
  s.forward_limit_mm_s = 30;
  s.reverse_limit_mm_s = 30;
  s.rotation_limit_mrad_s = 750;
  return s;
}

HeadingEnvelopeInput envelope()
{
  HeadingEnvelopeInput e;
  e.parameters_available = e.feedback_available = true;
  e.valid_mask = 0x0F;
  e.distance_mm = {{1000, 1000, 1000, 1000}};
  e.sensor_radius_m = 0.2;
  e.control_delay_s = 0.3;
  e.brake_deceleration_m_s2 = 0.4;
  e.stop_margin_m = 0.1;
  e.mcu_max_turn_rad_s = 0.75;
  return e;
}
constexpr int64_t kReceipt = 10'000'000'000;
}  // namespace

TEST(Protocol5HeadingPipeline, LimitsLinearSpeedWithoutScalingAbsoluteHeading)
{
  HeadingPipeline p;
  auto ctx = context();
  ASSERT_EQ(p.admit(request(), ctx, kReceipt, 300), HeadingReject::None);
  const auto output = p.tick(ctx, safety(), envelope(), kReceipt, 100);
  EXPECT_TRUE(output.active);
  EXPECT_DOUBLE_EQ(output.vx_mps, 0.03);
  EXPECT_DOUBLE_EQ(output.heading_rad, 1.0);
  EXPECT_EQ(output.valid_ms, 100U);
}

TEST(Protocol5HeadingPipeline, ZeroValuesAreActiveUntilExplicitStop)
{
  HeadingPipeline p;
  auto ctx = context();
  auto cmd = request();
  cmd.vx_mps = cmd.heading_rad = 0;
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  EXPECT_TRUE(p.tick(ctx, safety(), envelope(), kReceipt, 100).active);
  cmd.mode = 0;
  cmd.sequence++;
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  EXPECT_FALSE(p.tick(ctx, safety(), envelope(), kReceipt, 100).active);
}

TEST(Protocol5HeadingPipeline, MissingOrUnsafeEvidenceAbortsCurrentContext)
{
  HeadingPipeline p;
  auto ctx = context();
  auto cmd = request();
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  auto e = envelope();
  e.parameters_available = false;
  auto output = p.tick(ctx, safety(), e, kReceipt, 100);
  EXPECT_FALSE(output.active);
  EXPECT_EQ(output.envelope, HeadingEnvelopeResult::Unavailable);
  cmd.sequence++;
  EXPECT_EQ(p.admit(cmd, ctx, kReceipt + 1, 300), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingPipeline, ObstacleAndPublisherConflictNeverResumeOldInput)
{
  HeadingPipeline p;
  auto ctx = context();
  auto cmd = request();
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  auto e = envelope();
  e.distance_mm[0] = 100;
  EXPECT_EQ(p.tick(ctx, safety(), e, kReceipt, 100).envelope,
            HeadingEnvelopeResult::TooClose);
  cmd.sequence++;
  EXPECT_EQ(p.admit(cmd, ctx, kReceipt + 1, 300), HeadingReject::Inhibited);
  ctx.generation++;
  cmd.generation = ctx.generation;
  cmd.sequence = 1;
  EXPECT_EQ(p.admit(cmd, ctx, kReceipt + 1, 300), HeadingReject::None);
  cmd.publisher_id = "other";
  cmd.sequence++;
  EXPECT_EQ(p.admit(cmd, ctx, kReceipt + 2, 300), HeadingReject::Publisher);
  EXPECT_FALSE(p.tick(ctx, safety(), envelope(), kReceipt + 2, 100).active);
}

TEST(Protocol5HeadingPipeline, RuntimeInhibitCannotAutomaticallyResume)
{
  HeadingPipeline p;
  auto ctx = context();
  ASSERT_EQ(p.admit(request(), ctx, kReceipt, 300), HeadingReject::None);
  ASSERT_TRUE(p.tick(ctx, safety(), envelope(), kReceipt, 100).active);
  ctx.motion_ready = false;
  EXPECT_FALSE(p.tick(ctx, safety(), envelope(), kReceipt + 1, 100).active);
  ctx.motion_ready = true;
  EXPECT_FALSE(p.tick(ctx, safety(), envelope(), kReceipt + 2, 100).active);
}

TEST(Protocol5HeadingPipeline, WaitingForRenewalStillChecksLiveSafety)
{
  HeadingPipeline p;
  auto ctx = context();
  auto cmd = request();
  cmd.valid_ms = 150;
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = p.tick(ctx, safety(), envelope(), kReceipt, 100);
  ASSERT_TRUE(first.active);
  ASSERT_TRUE(p.note_wire_sent(kReceipt, 100, first.expires_steady_ns, 0.03));
  const auto hold = p.tick(ctx, safety(), envelope(), kReceipt + 51'000'000, 100);
  EXPECT_FALSE(hold.active);
  EXPECT_TRUE(hold.hold_last_wire);
  auto unsafe = safety();
  unsafe.imu_fresh = false;
  const auto stopped = p.tick(ctx, unsafe, envelope(), kReceipt + 52'000'000, 100);
  EXPECT_FALSE(stopped.active);
  EXPECT_FALSE(stopped.hold_last_wire);
  EXPECT_EQ(stopped.safety, HeadingSafetyResult::ImuUnavailable);
  EXPECT_EQ(p.blocked_reason(), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingPipeline, LowerLinearLimitCancelsHeldWireCommand)
{
  HeadingPipeline p;
  auto ctx = context();
  auto cmd = request();
  cmd.valid_ms = 150;
  auto limits = safety();
  limits.forward_limit_mm_s = 50;
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = p.tick(ctx, limits, envelope(), kReceipt, 100);
  ASSERT_TRUE(first.active);
  ASSERT_TRUE(p.note_wire_sent(kReceipt, 100, first.expires_steady_ns, 0.05));
  limits.forward_limit_mm_s = 30;
  const auto stopped = p.tick(ctx, limits, envelope(), kReceipt + 51'000'000, 100);
  EXPECT_FALSE(stopped.active);
  EXPECT_FALSE(stopped.hold_last_wire);
  EXPECT_EQ(stopped.safety, HeadingSafetyResult::LinearLimit);
  EXPECT_EQ(p.blocked_reason(), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingPipeline, ObstacleDuringHeldWireCommandStopsImmediately)
{
  HeadingPipeline p;
  auto ctx = context();
  auto cmd = request();
  cmd.valid_ms = 150;
  ASSERT_EQ(p.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = p.tick(ctx, safety(), envelope(), kReceipt, 100);
  ASSERT_TRUE(first.active);
  ASSERT_TRUE(p.note_wire_sent(kReceipt, 100, first.expires_steady_ns, 0.03));
  auto close = envelope();
  close.distance_mm[0] = 100;
  const auto stopped = p.tick(ctx, safety(), close, kReceipt + 51'000'000, 100);
  EXPECT_FALSE(stopped.active);
  EXPECT_FALSE(stopped.hold_last_wire);
  EXPECT_EQ(stopped.envelope, HeadingEnvelopeResult::TooClose);
  EXPECT_EQ(p.blocked_reason(), HeadingReject::Inhibited);
}
