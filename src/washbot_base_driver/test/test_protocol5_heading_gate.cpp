#include "washbot_base_driver/protocol5_heading_gate.hpp"
#include "washbot_base_driver/protocol5_heading_owner.hpp"

#include <gtest/gtest.h>

#include <limits>

namespace
{
using washbot::protocol5::HeadingGate;
using washbot::protocol5::HeadingGateContext;
using washbot::protocol5::HeadingGateRequest;
using washbot::protocol5::HeadingReject;

HeadingGateContext context()
{
  HeadingGateContext ctx;
  ctx.boot_id = 7;
  ctx.session_id = 42;
  ctx.generation = 9;
  ctx.now_ns = 1'000'000'000;
  ctx.max_speed_mps = 0.2;
  ctx.motion_ready = true;
  return ctx;
}

HeadingGateRequest request()
{
  HeadingGateRequest cmd;
  cmd.mode = 1;
  cmd.reference = 1;
  cmd.vx_mps = 0.05;
  cmd.heading_rad = 1.0;
  cmd.boot_id = 7;
  cmd.session_id = 42;
  cmd.generation = 9;
  cmd.sequence = 1;
  cmd.stamp_ns = 950'000'000;
  cmd.valid_ms = 100;
  cmd.publisher_id = "publisher-one";
  return cmd;
}
}  // namespace

TEST(Protocol5HeadingGate, AcceptsFreshValidHeadingAndRejectsReplay)
{
  HeadingGate gate;
  const auto ctx = context();
  const auto cmd = request();
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::None);
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Sequence);
}

TEST(Protocol5HeadingGate, RejectsStaleFutureAndInvalidValues)
{
  HeadingGate gate;
  const auto ctx = context();
  auto cmd = request();
  cmd.stamp_ns = ctx.now_ns - 100'000'000;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Stale);
  cmd = request();
  cmd.stamp_ns = ctx.now_ns + 20'000'001;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Stale);
  cmd = request();
  cmd.heading_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Invalid);
  cmd = request();
  cmd.heading_rad = 3.2;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Invalid);
  cmd = request();
  cmd.vx_mps = 0.21;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Invalid);
  cmd = request();
  cmd.reference = 2;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Invalid);
  cmd = request();
  cmd.publisher_id = std::string(24, '\0');
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Invalid);
  // Invalid requests must not consume the sequence.
  EXPECT_EQ(gate.admit(request(), ctx), HeadingReject::None);
}

TEST(Protocol5HeadingGate, RequiresCurrentIdentityAndExclusivePublisher)
{
  HeadingGate gate;
  auto ctx = context();
  auto cmd = request();
  cmd.session_id++;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Identity);
  cmd = request();
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::None);
  cmd.sequence++;
  cmd.publisher_id = "publisher-two";
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Publisher);
  // A fresh runtime generation revokes the old owner's command sequence.
  ctx.generation++;
  cmd.generation = ctx.generation;
  cmd.sequence = 1;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::None);
}

TEST(Protocol5HeadingGate, StopIsExplicitAndNeverGuessedFromZeroHeading)
{
  HeadingGate gate;
  auto ctx = context();
  auto cmd = request();
  cmd.vx_mps = 0;
  cmd.heading_rad = 0;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::None);
  cmd.sequence++;
  cmd.mode = 0;
  ctx.motion_ready = false;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::None);
  cmd.sequence++;
  cmd.mode = 1;
  EXPECT_EQ(gate.admit(cmd, ctx), HeadingReject::Inhibited);
}

TEST(Protocol5HeadingOwner, ReleaseRequiresAbsentOwnerExpiredInputsAndStoppedFeedback)
{
  washbot::protocol5::HeadingOwnerReleaseEvidence evidence;
  evidence.last_owner_input_ns = 1'000'000'000LL;
  evidence.now_ns = evidence.last_owner_input_ns + washbot::protocol5::kHeadingOwnerQuietNs + 1;
  EXPECT_FALSE(washbot::protocol5::can_release_heading_owner(evidence));
  evidence.previous_owner_present = false;
  evidence.current_identity_matches = true;
  evidence.fresh_stopped_feedback = true;
  EXPECT_FALSE(washbot::protocol5::can_release_heading_owner(evidence));
  evidence.candidate_stop_valid = true;
  EXPECT_TRUE(washbot::protocol5::can_release_heading_owner(evidence));
  evidence.now_ns--;
  EXPECT_FALSE(washbot::protocol5::can_release_heading_owner(evidence));
  evidence.now_ns += 2;
  evidence.previous_owner_present = true;
  EXPECT_FALSE(washbot::protocol5::can_release_heading_owner(evidence));
  evidence.previous_owner_present = false;
  evidence.fresh_stopped_feedback = false;
  EXPECT_FALSE(washbot::protocol5::can_release_heading_owner(evidence));
  evidence.fresh_stopped_feedback = true;
  evidence.current_identity_matches = false;
  EXPECT_FALSE(washbot::protocol5::can_release_heading_owner(evidence));
}
