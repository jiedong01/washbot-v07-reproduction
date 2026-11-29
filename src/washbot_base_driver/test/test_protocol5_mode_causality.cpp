#include "washbot_base_driver/protocol5_mode_causality.hpp"

#include <gtest/gtest.h>

using washbot::protocol5::ModeCausality;

TEST(Protocol5ModeCausality, DelayedOldRunningStateCannotConfirmNewMode)
{
  ModeCausality tracker;
  tracker.acknowledge(7, 42, 9, 1000);
  tracker.observe_base(7, 42, 500, 999, true);  // STOP was sent before the ACK.
  tracker.observe_system(7, 42, 9, 501, true);
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.observe_base(7, 42, 550, 1001, false);  // A motion echo is never a STOP anchor.
  tracker.observe_system(7, 42, 9, 551, true);
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.observe_base(7, 42, 600, 1002, true);
  tracker.observe_system(7, 42, 9, 599, true);  // Old system packet arrived late.
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.observe_system(7, 42, 9, 600, true);  // Same millisecond has ambiguous order.
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.observe_system(7, 42, 9, 601, false); // STARTING cannot authorize motion.
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.observe_system(7, 42, 9, 602, true);
  EXPECT_TRUE(tracker.confirmed(7, 42, 9));
  EXPECT_FALSE(tracker.confirmed(7, 43, 9));
  EXPECT_FALSE(tracker.confirmed(7, 42, 10));
  tracker.acknowledge(7, 42, 9, 1100);  // Duplicate ACK cannot erase evidence.
  EXPECT_TRUE(tracker.confirmed(7, 42, 9));
  tracker.invalidate(7, 42, 9);
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.acknowledge(7, 42, 9, 1150);
  tracker.observe_system(7, 42, 9, 603, true);
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.acknowledge(8, 43, 10, 1200);
  EXPECT_FALSE(tracker.confirmed(8, 43, 10));
}

TEST(Protocol5ModeCausality, McuStampWrapDoesNotCompareOldPacketsAsNew)
{
  ModeCausality tracker;
  tracker.acknowledge(7, 42, 9, 1000);
  tracker.observe_base(7, 42, 0xFFFFFFFEU, 1001, true);
  tracker.observe_system(7, 42, 9, 0xFFFFFFFDU, true);
  EXPECT_FALSE(tracker.confirmed(7, 42, 9));
  tracker.observe_system(7, 42, 9, 1U, true);
  EXPECT_TRUE(tracker.confirmed(7, 42, 9));
}

#include "washbot_base_driver/protocol5_command_echo_window.hpp"

TEST(Protocol5ModeCausality, OnlySuccessfulStopEchoCanSupplyAnchor)
{
  washbot::protocol5::CommandEchoWindow window;
  ASSERT_TRUE(window.record_sent(42, 7, 1000, false));
  EXPECT_FALSE(window.stop_sent_ns(42, 7).has_value());
  ASSERT_TRUE(window.record_sent(42, 8, 1001, true));
  ASSERT_TRUE(window.stop_sent_ns(42, 8).has_value());
  EXPECT_EQ(*window.stop_sent_ns(42, 8), 1001);
  EXPECT_FALSE(window.stop_sent_ns(43, 8).has_value());
}
