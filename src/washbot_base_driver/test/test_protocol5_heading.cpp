#include "washbot_base_driver/protocol5.hpp"

#include <gtest/gtest.h>

#include <stdexcept>
#include <vector>

namespace
{
using washbot::protocol4::ControlMode;
using washbot::protocol5::HeadingCommand;

HeadingCommand example()
{
  HeadingCommand command;
  command.session_id = 0x1234;
  command.vx_mm_s = 50;
  command.heading_mrad = 1571;
  command.valid_ms = 200;
  command.mode = ControlMode::Velocity;
  return command;
}
}  // namespace

TEST(Protocol5Heading, MatchesMcuVerifiedGoldenFrame)
{
  const auto command = example();
  const std::vector<uint8_t> expected{
    0xAA, 0x55, 0x01, 0x01, 0x01, 0x00, 0x0A, 0x00,
    0x34, 0x12, 0x32, 0x00, 0x23, 0x06, 0xC8, 0x00,
    0x01, 0x01, 0x21, 0x31,
  };
  EXPECT_EQ(washbot::protocol5::encode_heading_command(1, command), expected);
}

TEST(Protocol5Heading, ZeroHeadingWithZeroSpeedRemainsActive)
{
  auto command = example();
  command.vx_mm_s = 0;
  command.heading_mrad = 0;
  const auto frame = washbot::protocol5::encode_heading_command(5, command);
  EXPECT_EQ(frame[16], 1U);
  command.mode = ControlMode::Stop;
  EXPECT_EQ(washbot::protocol5::encode_heading_command(5, command)[16], 0U);
}

TEST(Protocol5Heading, EnforcesAnglesSessionAndCommandValidity)
{
  auto command = example();
  for (const int16_t heading : {-3142, 0, 3142}) {
    command.heading_mrad = heading;
    EXPECT_NO_THROW(washbot::protocol5::encode_heading_command(1, command));
  }
  for (const int16_t heading : {-3143, 3143}) {
    command.heading_mrad = heading;
    EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
  }
  command = example();
  command.session_id = 0;
  EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
  command = example();
  command.valid_ms = 49;
  EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
  command.valid_ms = 301;
  EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
  command = example();
  command.flags = 0;
  EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
  command.flags = 0x09;
  EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
}

TEST(Protocol5Heading, NonMovingModesRequireZeroFields)
{
  auto command = example();
  for (const auto mode : {ControlMode::Stop, ControlMode::QuickStop, ControlMode::Disable}) {
    command.mode = mode;
    EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
    command.vx_mm_s = 0;
    command.heading_mrad = 0;
    EXPECT_NO_THROW(washbot::protocol5::encode_heading_command(1, command));
    command = example();
  }
}

TEST(Protocol5Heading, RejectsBrakeFlagForActiveControl)
{
  auto command = example();
  command.flags |= washbot::protocol4::kFlagActiveBrakeRequest;
  EXPECT_THROW(washbot::protocol5::encode_heading_command(1, command), std::invalid_argument);
}

TEST(Protocol5Heading, RequiresAbsoluteHeadingCapability)
{
  washbot::protocol5::DeviceInfo info;
  info.capability_bits = 0x0B;
  EXPECT_FALSE(washbot::protocol5::has_absolute_heading_capability(info));
  info.capability_bits = 0x2B;
  EXPECT_TRUE(washbot::protocol5::has_absolute_heading_capability(info));
}
