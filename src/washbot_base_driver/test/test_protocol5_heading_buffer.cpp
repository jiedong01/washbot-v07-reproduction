#include "washbot_base_driver/protocol5_heading_buffer.hpp"

#include <gtest/gtest.h>

namespace
{
using washbot::protocol5::HeadingBuffer;
using washbot::protocol5::HeadingGateContext;
using washbot::protocol5::HeadingGateRequest;
using washbot::protocol5::HeadingReject;

HeadingGateContext context()
{
  HeadingGateContext value;
  value.boot_id = 7;
  value.session_id = 42;
  value.generation = 9;
  value.now_ns = 1'000'000'000;
  value.max_speed_mps = 0.2;
  value.motion_ready = true;
  return value;
}

HeadingGateRequest request()
{
  HeadingGateRequest value;
  value.mode = 1;
  value.reference = 1;
  value.vx_mps = 0.05;
  value.heading_rad = 1.0;
  value.boot_id = 7;
  value.session_id = 42;
  value.generation = 9;
  value.sequence = 1;
  value.stamp_ns = 950'000'000;
  value.valid_ms = 200;
  value.publisher_id = "one";
  return value;
}

constexpr int64_t kReceipt = 10'000'000'000;
}  // namespace

TEST(Protocol5HeadingBuffer, RemainingLifetimeNeverExtendsRequest)
{
  HeadingBuffer buffer;
  auto ctx = context();
  ASSERT_EQ(buffer.admit(request(), ctx, kReceipt, 300), HeadingReject::None);
  auto output = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->valid_ms, 100U);
  EXPECT_EQ(output->expires_steady_ns, kReceipt + 150'000'000);
  output = buffer.active_command(ctx, kReceipt + 50'000'000, 100);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->valid_ms, 100U);
  EXPECT_DOUBLE_EQ(output->heading_rad, 1.0);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 51'000'000, 100).has_value());
}

TEST(Protocol5HeadingBuffer, FutureClockToleranceDoesNotExtendLifetime)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  cmd.stamp_ns = ctx.now_ns + 20'000'000;
  cmd.valid_ms = 100;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  auto output = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(output.has_value());
  EXPECT_EQ(output->valid_ms, 100U);
}

TEST(Protocol5HeadingBuffer, ZeroHeadingAndVelocityAreActiveUntilExplicitStop)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  cmd.vx_mps = 0.0;
  cmd.heading_rad = 0.0;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  ASSERT_TRUE(buffer.active_command(ctx, kReceipt, 100).has_value());
  cmd.mode = 0;
  cmd.sequence++;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt, 100).has_value());
  cmd.mode = 1;
  cmd.sequence--;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::Sequence);
}

TEST(Protocol5HeadingBuffer, PublisherConflictStopsAndLatchesUntilNewGeneration)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  cmd.sequence++;
  cmd.publisher_id = "two";
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::Publisher);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt, 100).has_value());
  cmd.publisher_id = "one";
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::Publisher);
  ctx.generation++;
  cmd.generation = ctx.generation;
  cmd.sequence = 1;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
}

TEST(Protocol5HeadingBuffer, AbortRequiresNewRuntimeContext)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  buffer.abort();
  cmd.sequence++;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::Inhibited);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt, 100).has_value());
  ctx.session_id++;
  cmd.session_id = ctx.session_id;
  cmd.sequence = 1;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
}

TEST(Protocol5HeadingBuffer, MissingContextCannotReleaseOwnership)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  auto missing = ctx;
  missing.boot_id = 0;
  EXPECT_EQ(buffer.admit(cmd, missing, kReceipt, 300), HeadingReject::Identity);
  cmd.publisher_id = "two";
  cmd.sequence++;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, ExpiryRequiresNewContext)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 150'000'000, 100).has_value());
  cmd.sequence++;
  cmd.stamp_ns = ctx.now_ns;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 151'000'000, 300), HeadingReject::Inhibited);
}


TEST(Protocol5HeadingBuffer, InsufficientWireLeaseCannotResumeOnLateRenewal)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  ASSERT_TRUE(buffer.active_command(ctx, kReceipt, 100).has_value());
  // The original request has not expired, but less than a full wire lease
  // remains. Once STOP is required, another late input cannot revive it.
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 51'000'000, 100).has_value());
  cmd.sequence++;
  cmd.stamp_ns = ctx.now_ns;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 52'000'000, 300), HeadingReject::Inhibited);
}


TEST(Protocol5HeadingBuffer, MissingContextCannotReviveThePreviousOwner)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  auto missing = ctx;
  missing.session_id = 0;
  EXPECT_FALSE(buffer.active_command(missing, kReceipt, 100).has_value());
  cmd.sequence++;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 1, 300), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, InhibitedOwnerCanStillStopWithoutRearmingMotion)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  buffer.abort();
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::Inhibited);
  cmd.mode = 0;
  cmd.vx_mps = 0.0;
  cmd.heading_rad = 0.0;
  cmd.sequence++;
  auto other = cmd;
  other.publisher_id = "two";
  EXPECT_EQ(buffer.admit(other, ctx, kReceipt + 1, 300), HeadingReject::Publisher);
  ctx.motion_ready = false;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 2, 300), HeadingReject::None);
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::Inhibited);
  cmd.mode = 1;
  cmd.sequence++;
  ctx.motion_ready = true;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 3, 300), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, HoldsOnlyAlreadySentWireLeaseWhileAwaitingFreshInput)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  EXPECT_TRUE(first->can_transmit);
  ASSERT_TRUE(buffer.note_wire_sent(kReceipt, 100, first->expires_steady_ns));
  const auto hold = buffer.active_command(ctx, kReceipt + 51'000'000, 100);
  ASSERT_TRUE(hold.has_value());
  EXPECT_FALSE(hold->can_transmit);
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::None);

  // Renewal is still before the previous wire and input deadlines. It is a
  // fresh command from the same owner, not recovery after a STOP or timeout.
  ctx.now_ns += 75'000'000;
  cmd.stamp_ns = ctx.now_ns;
  cmd.valid_ms = 150;
  cmd.sequence++;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt + 75'000'000, 300), HeadingReject::None);
  const auto renewed = buffer.active_command(ctx, kReceipt + 75'000'000, 100);
  ASSERT_TRUE(renewed.has_value());
  EXPECT_TRUE(renewed->can_transmit);
}

TEST(Protocol5HeadingBuffer, UnrenewedWireDeadlineLatchesAndCannotRevive)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(buffer.note_wire_sent(kReceipt, 100, first->expires_steady_ns));
  ASSERT_TRUE(buffer.active_command(ctx, kReceipt + 99'000'000, 100).has_value());
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 100'000'000, 100).has_value());
  cmd.sequence++;
  cmd.stamp_ns = ctx.now_ns;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 101'000'000, 300), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, DifferentRequestCannotBorrowPriorWireLease)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(buffer.note_wire_sent(kReceipt, 100, first->expires_steady_ns));
  // A separately received, aged request must not reuse the preceding request's
  // wire allowance when it is too old to issue its own complete wire lease.
  ctx.now_ns += 70'000'000;
  cmd.sequence++;
  cmd.stamp_ns = ctx.now_ns - 75'000'000;
  cmd.valid_ms = 150;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt + 70'000'000, 300), HeadingReject::None);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 70'000'000, 100).has_value());
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, RefusesWireLeaseBeyondOriginalRequest)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  EXPECT_FALSE(buffer.note_wire_sent(kReceipt + 51'000'000, 100, first->expires_steady_ns));
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, ExplicitStopClearsHeldWireLease)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(buffer.note_wire_sent(kReceipt, 100, first->expires_steady_ns));
  ASSERT_TRUE(buffer.active_command(ctx, kReceipt + 60'000'000, 100).has_value());
  ctx.now_ns += 60'000'000;
  cmd.stamp_ns = ctx.now_ns;
  cmd.sequence++;
  cmd.mode = 0;
  cmd.vx_mps = cmd.heading_rad = 0.0;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt + 60'000'000, 300), HeadingReject::None);
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 61'000'000, 100).has_value());
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::None);
}

TEST(Protocol5HeadingBuffer, ExpiredWireCannotBeRevivedByInputBeforeDelayedTimer)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(buffer.note_wire_sent(kReceipt, 100, first->expires_steady_ns));
  ctx.now_ns += 101'000'000;
  cmd.sequence++;
  cmd.stamp_ns = ctx.now_ns;
  EXPECT_EQ(buffer.admit(cmd, ctx, kReceipt + 101'000'000, 300), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingBuffer, ExpiredWireCannotBeResentWhenUpstreamStillFresh)
{
  HeadingBuffer buffer;
  auto cmd = request();
  auto ctx = context();
  cmd.stamp_ns = ctx.now_ns;
  cmd.valid_ms = 300;
  ASSERT_EQ(buffer.admit(cmd, ctx, kReceipt, 300), HeadingReject::None);
  const auto first = buffer.active_command(ctx, kReceipt, 100);
  ASSERT_TRUE(first.has_value());
  ASSERT_TRUE(buffer.note_wire_sent(kReceipt, 100, first->expires_steady_ns));
  EXPECT_FALSE(buffer.active_command(ctx, kReceipt + 101'000'000, 100).has_value());
  EXPECT_EQ(buffer.blocked_reason(), HeadingReject::Inhibited);
}
