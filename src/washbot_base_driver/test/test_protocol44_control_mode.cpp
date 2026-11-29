#include <cstdint>

#include "gtest/gtest.h"
#include "washbot_base_driver/protocol44_control_mode.hpp"

namespace
{

using washbot::Protocol44ControlModeController;
using washbot::protocol4::ControlMode;

TEST(Protocol44ControlMode, RejectsInvalidAndConcurrentRequests)
{
  Protocol44ControlModeController controller;
  EXPECT_FALSE(controller.request(4U, true).accepted);

  const auto stop = controller.request(
    static_cast<uint8_t>(ControlMode::Stop), true);
  EXPECT_TRUE(stop.accepted);
  EXPECT_FALSE(stop.completed);
  EXPECT_TRUE(stop.invalidate_command);
  EXPECT_FALSE(controller.request(
      static_cast<uint8_t>(ControlMode::QuickStop), true).accepted);
}

TEST(Protocol44ControlMode, StopAndQuickStopRemainDistinctOverrides)
{
  Protocol44ControlModeController stop_controller;
  stop_controller.request(static_cast<uint8_t>(ControlMode::Stop), true);
  EXPECT_EQ(
    stop_controller.mode_for_send(true, false).value(), ControlMode::Stop);
  stop_controller.on_cmd_sent(ControlMode::Stop, 10U);
  EXPECT_TRUE(stop_controller.observe(ControlMode::Stop, 10U, true, true));
  EXPECT_TRUE(stop_controller.snapshot().completed);
  EXPECT_EQ(
    stop_controller.mode_for_send(true, true).value(), ControlMode::Stop);

  Protocol44ControlModeController quick_controller;
  quick_controller.request(static_cast<uint8_t>(ControlMode::QuickStop), true);
  EXPECT_EQ(
    quick_controller.mode_for_send(true, false).value(),
    ControlMode::QuickStop);
  quick_controller.on_cmd_sent(ControlMode::QuickStop, 20U);
  EXPECT_FALSE(quick_controller.observe(ControlMode::Stop, 20U, true, true));
  EXPECT_TRUE(quick_controller.observe(
      ControlMode::QuickStop, 20U, true, true));
}

TEST(Protocol44ControlMode, DisableQuickStopsBeforeDisablingAndNeedsObservedZero)
{
  Protocol44ControlModeController controller;
  controller.request(static_cast<uint8_t>(ControlMode::Disable), true);
  EXPECT_EQ(
    controller.mode_for_send(true, false).value(), ControlMode::QuickStop);
  controller.on_cmd_sent(ControlMode::QuickStop, 30U);
  EXPECT_FALSE(controller.observe(ControlMode::Disable, 30U, false, true));
  EXPECT_TRUE(controller.snapshot().pending);
  EXPECT_EQ(
    controller.mode_for_send(true, true).value(), ControlMode::Disable);
  controller.on_cmd_sent(ControlMode::Disable, 31U);
  EXPECT_FALSE(controller.observe(ControlMode::Disable, 30U, true, true));
  EXPECT_TRUE(controller.observe(ControlMode::Disable, 31U, true, true));
  EXPECT_TRUE(controller.snapshot().completed);
  EXPECT_TRUE(controller.allows_disabled_state());
}

TEST(Protocol44ControlMode, PhysicalConfirmationRequiresMatchingSession)
{
  Protocol44ControlModeController controller;
  controller.request(static_cast<uint8_t>(ControlMode::Stop), true);
  controller.on_cmd_sent(ControlMode::Stop, 40U);
  EXPECT_FALSE(controller.observe(ControlMode::Stop, 40U, true, false));
  EXPECT_TRUE(controller.snapshot().pending);
  EXPECT_TRUE(controller.observe(ControlMode::Stop, 40U, true, true));
}

TEST(Protocol44ControlMode, VelocityUnlockRejectsUnsafeStateAndRequiresNewCommand)
{
  Protocol44ControlModeController controller;
  controller.request(static_cast<uint8_t>(ControlMode::Stop), true);
  controller.on_cmd_sent(ControlMode::Stop, 50U);
  ASSERT_TRUE(controller.observe(ControlMode::Stop, 50U, true, true));

  EXPECT_FALSE(controller.request(
      static_cast<uint8_t>(ControlMode::Velocity), false).accepted);
  EXPECT_FALSE(controller.velocity_unlocked());

  const auto unlock = controller.request(
    static_cast<uint8_t>(ControlMode::Velocity), true);
  EXPECT_TRUE(unlock.accepted);
  EXPECT_TRUE(unlock.completed);
  EXPECT_TRUE(unlock.invalidate_command);
  EXPECT_TRUE(controller.velocity_unlocked());
  EXPECT_FALSE(controller.mode_for_send(true, true).has_value());
}

TEST(Protocol44ControlMode, SessionNotReadyAlwaysSelectsStop)
{
  Protocol44ControlModeController controller;
  controller.request(static_cast<uint8_t>(ControlMode::QuickStop), true);
  EXPECT_EQ(
    controller.mode_for_send(false, false).value(), ControlMode::Stop);
}

TEST(Protocol44ControlMode, SessionInvalidationRequiresOverrideReconfirmation)
{
  Protocol44ControlModeController controller;
  controller.request(static_cast<uint8_t>(ControlMode::Stop), true);
  controller.on_cmd_sent(ControlMode::Stop, 60U);
  ASSERT_TRUE(controller.observe(ControlMode::Stop, 60U, true, true));

  controller.on_session_invalidated();
  const auto invalidated = controller.snapshot();
  EXPECT_TRUE(invalidated.override_active);
  EXPECT_TRUE(invalidated.pending);
  EXPECT_FALSE(invalidated.completed);
  EXPECT_FALSE(invalidated.command_echoed);
  EXPECT_FALSE(controller.observe(ControlMode::Stop, 60U, true, true));

  controller.on_cmd_sent(ControlMode::Stop, 61U);
  EXPECT_FALSE(controller.observe(ControlMode::Stop, 60U, true, true));
  EXPECT_TRUE(controller.observe(ControlMode::Stop, 61U, true, true));
}

TEST(Protocol44ControlMode, SessionInvalidationDiscardsPendingModeEvidence)
{
  Protocol44ControlModeController controller;
  controller.request(static_cast<uint8_t>(ControlMode::QuickStop), true);
  controller.on_cmd_sent(ControlMode::QuickStop, 70U);

  controller.on_session_invalidated();
  controller.on_cmd_sent(ControlMode::Stop, 71U);
  EXPECT_FALSE(controller.observe(ControlMode::QuickStop, 70U, true, true));

  controller.on_cmd_sent(ControlMode::QuickStop, 72U);
  EXPECT_FALSE(controller.observe(ControlMode::QuickStop, 71U, true, true));
  EXPECT_TRUE(controller.observe(ControlMode::QuickStop, 72U, true, true));
}

}  // namespace
