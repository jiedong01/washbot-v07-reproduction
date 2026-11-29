#include <cstdint>

#include "gtest/gtest.h"
#include "washbot_base_driver/protocol44_session.hpp"

namespace
{

using washbot::Protocol44SessionConfig;
using washbot::Protocol44SessionController;
using washbot::Protocol44SessionState;
using washbot::Protocol44TimeoutSource;
using washbot::protocol4::BaseState;
using washbot::protocol4::ControlMode;
using washbot::protocol4::UltrasonicState;

Protocol44SessionConfig one_frame_config()
{
  Protocol44SessionConfig config;
  config.healthy_base_frames_required = 1;
  config.healthy_ultrasonic_frames_required = 1;
  config.stopped_frames_required = 1;
  return config;
}

BaseState healthy_base(
  uint16_t boot_id, uint16_t session_id, uint16_t command_echo)
{
  BaseState state;
  state.boot_id = boot_id;
  state.session_id_echo = session_id;
  state.cmd_seq_echo = command_echo;
  return state;
}

UltrasonicState healthy_ultrasonic()
{
  UltrasonicState state;
  state.valid_mask = 0x0FU;
  return state;
}

void establish_ready(
  Protocol44SessionController &controller, uint16_t boot_id,
  uint16_t session_id, uint16_t stop_sequence)
{
  controller.on_cmd_sent(session_id, stop_sequence, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_base_state(
    healthy_base(boot_id, session_id, stop_sequence), true);
  ASSERT_TRUE(controller.ready());
}

TEST(Protocol44Session, RequiresCurrentStopEchoActualZeroAndHealthyStreams)
{
  Protocol44SessionConfig config;
  config.healthy_base_frames_required = 2;
  config.healthy_ultrasonic_frames_required = 2;
  config.stopped_frames_required = 2;
  Protocol44SessionController controller(config, 0x1200U);

  controller.on_cmd_sent(0x1200U, 10U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_base_state(healthy_base(1U, 0x1200U, 11U), true);
  EXPECT_FALSE(controller.ready());
  EXPECT_FALSE(controller.snapshot().stop_echo_confirmed);

  controller.on_base_state(healthy_base(1U, 0x1200U, 10U), true);
  EXPECT_TRUE(controller.ready());
  EXPECT_TRUE(controller.snapshot().stop_echo_confirmed);

  Protocol44SessionController stuck(config, 0x1200U);
  stuck.on_cmd_sent(0x1200U, 20U, ControlMode::Stop);
  stuck.on_ultrasonic_state(healthy_ultrasonic(), true);
  stuck.on_ultrasonic_state(healthy_ultrasonic(), true);
  stuck.on_base_state(healthy_base(1U, 0x1200U, 19U), true);
  stuck.on_base_state(healthy_base(1U, 0x1200U, 19U), true);
  EXPECT_FALSE(stuck.ready());
  EXPECT_EQ(stuck.snapshot().state, Protocol44SessionState::Verifying);
}

TEST(Protocol44Session, AcceptsStopEchoAcrossSequenceWrapOnlyWithinSentWindow)
{
  Protocol44SessionController controller(one_frame_config(), 0x2200U);
  controller.on_cmd_sent(0x2200U, 0xFFFFU, ControlMode::Stop);
  controller.on_cmd_sent(0x2200U, 0U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_base_state(healthy_base(1U, 0x2200U, 1U), true);
  EXPECT_FALSE(controller.snapshot().stop_echo_confirmed);
  controller.on_base_state(healthy_base(1U, 0x2200U, 0U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, BootChangeRotatesSessionAndRejectsOldContext)
{
  Protocol44SessionController controller(one_frame_config(), 0x3300U);
  establish_ready(controller, 1U, 0x3300U, 5U);

  const auto changed = controller.on_base_state(
    healthy_base(2U, 0x3300U, 5U), true);
  const auto changed_snapshot = controller.snapshot();
  EXPECT_TRUE(changed.boot_changed);
  EXPECT_TRUE(changed.session_changed);
  EXPECT_TRUE(changed.invalidate_command);
  EXPECT_TRUE(changed.cancel_maintenance);
  EXPECT_EQ(changed_snapshot.session_id, 0x3301U);
  EXPECT_NE(changed_snapshot.state, Protocol44SessionState::Ready);

  controller.on_cmd_sent(0x3301U, 6U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_base_state(healthy_base(2U, 0x3300U, 6U), true);
  EXPECT_FALSE(controller.ready());
  controller.on_base_state(healthy_base(2U, 0x3301U, 6U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, BootChangedStateSurvivesHealthyFrameWarmup)
{
  Protocol44SessionController controller(one_frame_config(), 0x3350U);
  establish_ready(controller, 1U, 0x3350U, 5U);

  const auto warming = controller.on_base_state(
    healthy_base(2U, 0x3350U, 5U), false);
  EXPECT_TRUE(warming.boot_changed);
  EXPECT_EQ(controller.snapshot().state, Protocol44SessionState::BootChanged);
  EXPECT_EQ(controller.snapshot().reason, "waiting_for_base_health");
  EXPECT_TRUE(warming.invalidate_command);
}

TEST(Protocol44Session, BaseAndUltrasonicArrivalOrderAreEquivalent)
{
  Protocol44SessionController base_first(one_frame_config(), 0x4400U);
  base_first.on_cmd_sent(0x4400U, 7U, ControlMode::Stop);
  base_first.on_base_state(healthy_base(1U, 0x4400U, 7U), true);
  EXPECT_FALSE(base_first.ready());
  base_first.on_ultrasonic_state(healthy_ultrasonic(), true);
  EXPECT_TRUE(base_first.ready());

  Protocol44SessionController ultrasonic_first(one_frame_config(), 0x4400U);
  ultrasonic_first.on_cmd_sent(0x4400U, 7U, ControlMode::Stop);
  ultrasonic_first.on_ultrasonic_state(healthy_ultrasonic(), true);
  EXPECT_FALSE(ultrasonic_first.ready());
  ultrasonic_first.on_base_state(healthy_base(1U, 0x4400U, 7U), true);
  EXPECT_TRUE(ultrasonic_first.ready());
}

TEST(Protocol44Session, HardTimeoutRequiresFreshStopAndHealthyRearm)
{
  Protocol44SessionController controller(one_frame_config(), 0x5500U);
  establish_ready(controller, 1U, 0x5500U, 10U);

  auto hard_timeout = healthy_base(1U, 0x5500U, 10U);
  hard_timeout.status_flags = uint32_t{1} << 2U;
  const auto locked = controller.on_base_state(hard_timeout, false);
  EXPECT_EQ(controller.snapshot().state, Protocol44SessionState::HardTimeoutLocked);
  EXPECT_TRUE(locked.invalidate_command);
  EXPECT_TRUE(locked.cancel_maintenance);

  controller.on_base_state(healthy_base(1U, 0x5500U, 10U), true);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  EXPECT_FALSE(controller.ready());
  controller.on_cmd_sent(0x5500U, 20U, ControlMode::Stop);
  controller.on_base_state(healthy_base(1U, 0x5500U, 20U), true);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, StateLossInvalidatesOldCommandAndOldStopEvidence)
{
  Protocol44SessionController controller(one_frame_config(), 0x6600U);
  establish_ready(controller, 1U, 0x6600U, 30U);

  const auto lost = controller.on_timeout(Protocol44TimeoutSource::BaseState);
  EXPECT_EQ(controller.snapshot().state, Protocol44SessionState::LinkLost);
  EXPECT_TRUE(lost.invalidate_command);
  EXPECT_TRUE(lost.cancel_maintenance);

  controller.on_base_state(healthy_base(1U, 0x6600U, 30U), true);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  EXPECT_FALSE(controller.ready());
  controller.on_cmd_sent(0x6600U, 31U, ControlMode::Stop);
  controller.on_base_state(healthy_base(1U, 0x6600U, 31U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, ExplicitVelocityUnlockRequiresFreshStopRearm)
{
  Protocol44SessionController controller(one_frame_config(), 0x6700U);
  establish_ready(controller, 1U, 0x6700U, 30U);

  const auto rearm = controller.on_control_mode_rearm();
  EXPECT_TRUE(rearm.invalidate_command);
  EXPECT_TRUE(rearm.cancel_maintenance);
  EXPECT_FALSE(controller.ready());
  EXPECT_EQ(
    controller.snapshot().state,
    Protocol44SessionState::EstablishingStop);

  controller.on_base_state(healthy_base(1U, 0x6700U, 30U), true);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  EXPECT_FALSE(controller.ready());
  controller.on_cmd_sent(0x6700U, 31U, ControlMode::Stop);
  controller.on_base_state(healthy_base(1U, 0x6700U, 31U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, WarningStaysReadyWhileProtectiveStateInvalidates)
{
  Protocol44SessionController controller(one_frame_config(), 0x6800U);
  establish_ready(controller, 1U, 0x6800U, 30U);

  auto warning = healthy_ultrasonic();
  warning.active_mask = 0x01U;
  warning.warning_mask = 0x01U;
  warning.safety_state = 1U;
  warning.forward_limit_mm_s = 500U;
  warning.reverse_limit_mm_s = 1000U;
  warning.rotation_limit_mrad_s = 300U;
  const auto warning_error =
    washbot::protocol4::validate_protocol44_ultrasonic_state(warning);
  ASSERT_EQ(
    warning_error,
    washbot::protocol4::Protocol44UltrasonicError::None);
  const auto warning_transition = controller.on_ultrasonic_state(
    warning,
    washbot::protocol4::protocol44_ultrasonic_session_healthy(
      warning, warning_error));
  EXPECT_TRUE(controller.ready());
  EXPECT_FALSE(warning_transition.invalidate_command);

  auto stop = warning;
  stop.warning_mask = 0U;
  stop.stop_mask = 0x01U;
  stop.safety_state = 2U;
  stop.forward_limit_mm_s = 0U;
  stop.reverse_limit_mm_s = 0U;
  stop.rotation_limit_mrad_s = 0U;
  const auto stop_error =
    washbot::protocol4::validate_protocol44_ultrasonic_state(stop);
  ASSERT_EQ(
    stop_error,
    washbot::protocol4::Protocol44UltrasonicError::None);
  const auto stopped = controller.on_ultrasonic_state(
    stop,
    washbot::protocol4::protocol44_ultrasonic_session_healthy(
      stop, stop_error));
  EXPECT_FALSE(controller.ready());
  EXPECT_TRUE(stopped.invalidate_command);
  EXPECT_TRUE(stopped.cancel_maintenance);
  EXPECT_EQ(controller.snapshot().state, Protocol44SessionState::SafetyLocked);
}

TEST(Protocol44Session, RejectsZeroBootWithoutUsingItAsRearmEvidence)
{
  Protocol44SessionController controller(one_frame_config(), 0x6900U);
  controller.on_cmd_sent(0x6900U, 40U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);

  const auto rejected = controller.on_base_state(
    healthy_base(0U, 0x6900U, 40U), true);
  const auto rejected_snapshot = controller.snapshot();
  EXPECT_FALSE(controller.ready());
  EXPECT_EQ(rejected_snapshot.state, Protocol44SessionState::SafetyLocked);
  EXPECT_TRUE(rejected.invalidate_command);
  EXPECT_TRUE(rejected.cancel_maintenance);
  EXPECT_FALSE(rejected_snapshot.have_boot_id);
  EXPECT_FALSE(rejected_snapshot.base_healthy);
  EXPECT_FALSE(rejected_snapshot.stop_echo_confirmed);
  EXPECT_EQ(rejected_snapshot.healthy_base_frames, 0);
  EXPECT_EQ(rejected_snapshot.stopped_frames, 0);

  controller.on_cmd_sent(0x6900U, 41U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_base_state(healthy_base(0U, 0x6900U, 41U), true);
  EXPECT_FALSE(controller.ready());
  controller.on_cmd_sent(0x6900U, 42U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);
  controller.on_base_state(healthy_base(1U, 0x6900U, 42U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, WrongSessionFramesDoNotAccumulateRearmEvidence)
{
  auto config = one_frame_config();
  config.healthy_base_frames_required = 2;
  config.stopped_frames_required = 2;
  Protocol44SessionController controller(config, 0x6A00U);
  controller.on_cmd_sent(0x6A00U, 50U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);

  controller.on_base_state(healthy_base(1U, 0x6A01U, 50U), true);
  controller.on_base_state(healthy_base(1U, 0x6A01U, 50U), true);
  const auto mismatched_snapshot = controller.snapshot();
  EXPECT_FALSE(controller.ready());
  EXPECT_FALSE(mismatched_snapshot.base_healthy);
  EXPECT_FALSE(mismatched_snapshot.stop_echo_confirmed);
  EXPECT_EQ(mismatched_snapshot.healthy_base_frames, 0);
  EXPECT_EQ(mismatched_snapshot.stopped_frames, 0);

  controller.on_base_state(healthy_base(1U, 0x6A00U, 50U), true);
  EXPECT_FALSE(controller.ready());
  controller.on_base_state(healthy_base(1U, 0x6A00U, 50U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, ActualMotionResetsStoppedRearmEvidence)
{
  auto config = one_frame_config();
  config.stopped_frames_required = 2;
  Protocol44SessionController controller(config, 0x6B00U);
  controller.on_cmd_sent(0x6B00U, 60U, ControlMode::Stop);
  controller.on_ultrasonic_state(healthy_ultrasonic(), true);

  controller.on_base_state(healthy_base(1U, 0x6B00U, 60U), true);
  EXPECT_FALSE(controller.ready());
  auto moving = healthy_base(1U, 0x6B00U, 60U);
  moving.vx_actual_mm_s = 21;
  controller.on_base_state(moving, true);
  EXPECT_EQ(controller.snapshot().stopped_frames, 0);
  controller.on_base_state(healthy_base(1U, 0x6B00U, 60U), true);
  EXPECT_FALSE(controller.ready());
  controller.on_base_state(healthy_base(1U, 0x6B00U, 60U), true);
  EXPECT_TRUE(controller.ready());
}

TEST(Protocol44Session, BootChangeSessionWrapSkipsZero)
{
  Protocol44SessionController controller(one_frame_config(), 0xFFFFU);
  establish_ready(controller, 1U, 0xFFFFU, 70U);

  const auto changed = controller.on_base_state(
    healthy_base(2U, 0xFFFFU, 70U), true);
  EXPECT_TRUE(changed.boot_changed);
  EXPECT_TRUE(changed.session_changed);
  EXPECT_EQ(controller.snapshot().session_id, 1U);
  EXPECT_FALSE(controller.ready());
}

TEST(Protocol44Session, InvalidConfigurationAndZeroSessionAreRejected)
{
  auto config = one_frame_config();
  config.stopped_frames_required = 0;
  EXPECT_THROW(Protocol44SessionController(config, 1U), std::invalid_argument);
  EXPECT_THROW(
    Protocol44SessionController(one_frame_config(), 0U),
    std::invalid_argument);
}

}  // namespace
