#include <gtest/gtest.h>

#include "washbot_base_driver/protocol5_runtime.hpp"
#include "washbot_base_driver/protocol42_odometry.hpp"

namespace
{

using washbot::Protocol5CommunicationState;
using washbot::Protocol5DiscardedFrameReason;
using washbot::Protocol5MotionInhibitReason;
using washbot::Protocol5RuntimeController;
using washbot::Protocol5SensorAvailability;
using washbot::protocol5_inhibit_bit;
using washbot::protocol4::BaseState;
using washbot::protocol4::ControlMode;

BaseState stopped_base(
  uint16_t boot_id, uint16_t session_id, uint16_t sequence,
  uint32_t status_flags = 0U)
{
  BaseState state;
  state.boot_id = boot_id;
  state.session_id_echo = session_id;
  state.cmd_seq_echo = sequence;
  state.control_mode = static_cast<uint8_t>(ControlMode::Stop);
  state.safety_state = 0U;
  state.status_flags = status_flags;
  return state;
}

void establish(Protocol5RuntimeController &runtime, uint16_t boot_id = 11U)
{
  const auto initial = runtime.snapshot();
  runtime.on_cmd_sent(initial.session_id, 40U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(stopped_base(boot_id, initial.session_id, 40U));
  }
  ASSERT_TRUE(runtime.snapshot().communication_ready);
  runtime.on_ultrasonic_availability(
    Protocol5SensorAvailability::Available);
  runtime.on_odom_availability(
    Protocol5SensorAvailability::Available);
}

TEST(Protocol5Runtime, SingleBadOrUnknownFrameKeepsSession)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  const auto before = runtime.snapshot();

  runtime.on_frame_discarded(Protocol5DiscardedFrameReason::Crc);
  runtime.on_frame_discarded(Protocol5DiscardedFrameReason::Length);
  runtime.on_frame_discarded(
    Protocol5DiscardedFrameReason::SemanticInvalid);
  runtime.on_frame_discarded(Protocol5DiscardedFrameReason::UnknownType);
  runtime.on_frame_discarded(Protocol5DiscardedFrameReason::UnknownEnum);

  const auto after = runtime.snapshot();
  EXPECT_TRUE(after.communication_ready);
  EXPECT_EQ(after.session_id, before.session_id);
  EXPECT_EQ(after.command_generation, before.command_generation);
  EXPECT_EQ(after.discarded_frames, before.discarded_frames + 5U);
  EXPECT_EQ(after.crc_discarded_frames, before.crc_discarded_frames + 1U);
  EXPECT_EQ(
    after.length_discarded_frames,
    before.length_discarded_frames + 1U);
  EXPECT_EQ(
    after.semantic_invalid_frames,
    before.semantic_invalid_frames + 1U);
  EXPECT_EQ(
    after.unknown_type_frames, before.unknown_type_frames + 1U);
  EXPECT_EQ(
    after.unknown_enum_frames, before.unknown_enum_frames + 1U);
}

TEST(Protocol5Runtime, BaseHardTimeoutRebuildsCommunication)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  const auto before = runtime.snapshot();

  const auto transition = runtime.on_base_state(
    stopped_base(11U, before.session_id, 40U, uint32_t{1} << 2U));
  const auto after = runtime.snapshot();

  EXPECT_EQ(
    after.communication_state,
    Protocol5CommunicationState::HardTimeoutLocked);
  EXPECT_FALSE(after.communication_ready);
  EXPECT_TRUE(after.communication_rearm_required);
  EXPECT_NE(after.session_id, before.session_id);
  EXPECT_TRUE(transition.invalidate_command);
  EXPECT_TRUE(transition.cancel_maintenance);
}

TEST(Protocol5Runtime, BaseTimeoutAndTransportLossAreIdempotent)
{
  Protocol5RuntimeController runtime;
  establish(runtime);

  runtime.on_base_state_timeout();
  const auto once = runtime.snapshot();
  runtime.on_transport_lost();
  const auto repeated = runtime.snapshot();

  EXPECT_EQ(repeated.session_id, once.session_id);
  EXPECT_EQ(repeated.command_generation, once.command_generation);
  EXPECT_FALSE(repeated.communication_ready);
}

TEST(Protocol5Runtime, BootChangeRebuildsCommunication)
{
  Protocol5RuntimeController runtime;
  establish(runtime, 11U);
  const auto before = runtime.snapshot();

  const auto transition = runtime.on_reliable_session_state(12U, 0U);
  const auto after = runtime.snapshot();

  EXPECT_TRUE(transition.boot_changed);
  EXPECT_EQ(
    after.communication_state, Protocol5CommunicationState::BootChanged);
  EXPECT_EQ(after.boot_id, 12U);
  EXPECT_NE(after.session_id, before.session_id);
  EXPECT_TRUE(after.communication_rearm_required);
}

TEST(Protocol5Runtime, OnlyEstablishedNonzeroEchoMismatchRebuilds)
{
  Protocol5RuntimeController runtime;
  const auto initial = runtime.snapshot();
  runtime.on_reliable_session_state(11U, 99U);
  EXPECT_EQ(runtime.snapshot().session_id, initial.session_id);

  establish(runtime);
  runtime.on_reliable_session_state(11U, 0U);
  EXPECT_TRUE(runtime.snapshot().communication_ready);
  const auto ready = runtime.snapshot();
  runtime.on_reliable_session_state(11U, 99U);

  const auto mismatch = runtime.snapshot();
  EXPECT_EQ(
    mismatch.communication_state,
    Protocol5CommunicationState::SessionMismatch);
  EXPECT_NE(mismatch.session_id, ready.session_id);
}

TEST(Protocol5Runtime, UltrasonicDangerOnlyInhibitsMotion)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  ASSERT_TRUE(runtime.on_fresh_twist());
  const auto before = runtime.snapshot();

  runtime.on_ultrasonic_danger(true);
  const auto inhibited = runtime.snapshot();
  EXPECT_TRUE(inhibited.communication_ready);
  EXPECT_EQ(inhibited.session_id, before.session_id);
  EXPECT_TRUE(inhibited.motion_inhibited);
  EXPECT_TRUE(inhibited.fresh_twist_required);
  EXPECT_NE(
    inhibited.motion_inhibit_reasons &
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::UltrasonicDanger),
    0U);

  runtime.on_ultrasonic_danger(false);
  const auto recovered = runtime.snapshot();
  EXPECT_TRUE(recovered.communication_ready);
  EXPECT_FALSE(recovered.motion_inhibited);
  EXPECT_TRUE(recovered.fresh_twist_required);
  EXPECT_TRUE(runtime.on_fresh_twist());
  EXPECT_FALSE(runtime.snapshot().fresh_twist_required);
}

TEST(Protocol5Runtime, SemanticInvalidPrecedesStaleWithoutImmediateInhibit)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  runtime.on_ultrasonic_availability(
    Protocol5SensorAvailability::Available);
  ASSERT_TRUE(runtime.on_fresh_twist());

  runtime.on_frame_discarded(
    Protocol5DiscardedFrameReason::SemanticInvalid);
  EXPECT_FALSE(runtime.snapshot().motion_inhibited);

  runtime.on_ultrasonic_availability(
    Protocol5SensorAvailability::Stale);
  EXPECT_TRUE(runtime.snapshot().motion_inhibited);
  EXPECT_TRUE(runtime.snapshot().communication_ready);
}

TEST(Protocol5Runtime, UltrasonicFaultRecoveryKeepsSessionAndNeedsNewTwist)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  runtime.on_ultrasonic_availability(
    Protocol5SensorAvailability::Available);
  ASSERT_TRUE(runtime.on_fresh_twist());
  const auto before = runtime.snapshot();

  runtime.on_ultrasonic_availability(
    Protocol5SensorAvailability::Fault);
  runtime.on_ultrasonic_availability(
    Protocol5SensorAvailability::Available);
  const auto recovered = runtime.snapshot();

  EXPECT_EQ(recovered.session_id, before.session_id);
  EXPECT_TRUE(recovered.communication_ready);
  EXPECT_FALSE(recovered.motion_inhibited);
  EXPECT_TRUE(recovered.fresh_twist_required);
  EXPECT_GT(recovered.command_generation, before.command_generation);
}

TEST(Protocol5Runtime, OdomUnavailableClosesMotionWithoutDroppingCommunication)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  ASSERT_TRUE(runtime.on_fresh_twist());
  const auto before = runtime.snapshot();
  runtime.on_odom_availability(Protocol5SensorAvailability::Unavailable);

  const auto inhibited = runtime.snapshot();
  EXPECT_TRUE(inhibited.communication_ready);
  EXPECT_TRUE(inhibited.motion_inhibited);
  EXPECT_TRUE(inhibited.fresh_twist_required);
  EXPECT_GT(inhibited.command_generation, before.command_generation);
  EXPECT_NE(
    inhibited.motion_inhibit_reasons &
    protocol5_inhibit_bit(Protocol5MotionInhibitReason::OdomUnavailable),
    0U);

  runtime.on_odom_availability(Protocol5SensorAvailability::Available);
  const auto recovered = runtime.snapshot();
  EXPECT_TRUE(recovered.communication_ready);
  EXPECT_FALSE(recovered.motion_inhibited);
  EXPECT_TRUE(recovered.fresh_twist_required);
  EXPECT_TRUE(runtime.on_fresh_twist());
}

TEST(Protocol5Runtime, StationaryOdometryClearsOnlyOdomInhibitAfterValidation)
{
  Protocol5RuntimeController runtime;
  washbot::Protocol42OdometryValidator validator;
  establish(runtime);
  auto sample = stopped_base(11U, runtime.snapshot().session_id, 40U);
  sample.status_flags = washbot::kProtocolStatusOdomInvalid;
  auto observe = [&]() {
      sample.stamp_ms += 20U;
      const auto decision = validator.observe(sample);
      runtime.on_odom_availability(decision.publish_odometry ?
        Protocol5SensorAvailability::Available : Protocol5SensorAvailability::Unavailable);
      return decision.publish_odometry;
    };
  EXPECT_FALSE(observe());
  EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons, 0x800U);
  EXPECT_FALSE(runtime.on_fresh_twist());
  sample.status_flags = 0U;
  EXPECT_FALSE(observe());
  EXPECT_FALSE(observe());
  EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons, 0x800U);
  runtime.on_base_motion_safety(true);
  EXPECT_TRUE(observe());
  EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons & 0x800U, 0U);
  EXPECT_NE(runtime.snapshot().motion_inhibit_reasons &
    protocol5_inhibit_bit(Protocol5MotionInhibitReason::BaseSafety), 0U);
  EXPECT_FALSE(runtime.on_fresh_twist());
  runtime.on_base_motion_safety(false);
  EXPECT_TRUE(runtime.snapshot().fresh_twist_required);
  EXPECT_TRUE(runtime.on_fresh_twist());
  sample.status_flags = washbot::kProtocolStatusOdomInvalid;
  EXPECT_FALSE(observe());
  EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons, 0x800U);
  EXPECT_FALSE(runtime.on_fresh_twist());
}

TEST(Protocol5Runtime, ManualUltrasonicOptOutRetainsOtherMotionGates)
{
  washbot::Protocol5RuntimeConfig config;
  config.ultrasonic_motion_gate = false;
  Protocol5RuntimeController runtime(config);
  EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons & 0x40U, 0U);
  EXPECT_FALSE(runtime.on_fresh_twist());
  establish(runtime);
  for (const auto availability : {Protocol5SensorAvailability::Unavailable,
      Protocol5SensorAvailability::Stale, Protocol5SensorAvailability::Fault}) {
    runtime.on_ultrasonic_availability(availability);
    runtime.on_ultrasonic_danger(true);
    EXPECT_EQ(runtime.snapshot().ultrasonic_availability, availability);
    EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons, 0U);
    EXPECT_TRUE(runtime.on_fresh_twist());
  }
  runtime.on_odom_availability(Protocol5SensorAvailability::Unavailable);
  EXPECT_EQ(runtime.snapshot().motion_inhibit_reasons, 0x800U);
  EXPECT_FALSE(runtime.on_fresh_twist());
  runtime.on_odom_availability(Protocol5SensorAvailability::Available);
  runtime.on_base_motion_safety(true);
  EXPECT_FALSE(runtime.on_fresh_twist());
  runtime.on_base_motion_safety(false);
  EXPECT_TRUE(runtime.on_fresh_twist());
  runtime.on_mode_change();
  EXPECT_FALSE(runtime.on_fresh_twist());
  runtime.on_transport_lost();
  EXPECT_FALSE(runtime.on_fresh_twist());
  EXPECT_TRUE(runtime.snapshot().communication_rearm_required);
}

TEST(Protocol5Runtime, ImuFaultDoesNotAffectCommunicationOrMotion)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  const auto before = runtime.snapshot();

  runtime.on_imu_availability(Protocol5SensorAvailability::Fault);
  const auto after = runtime.snapshot();

  EXPECT_TRUE(after.communication_ready);
  EXPECT_EQ(after.session_id, before.session_id);
  EXPECT_FALSE(after.motion_inhibited);
  EXPECT_EQ(after.imu_availability, Protocol5SensorAvailability::Fault);
}

TEST(Protocol5Runtime, CommunicationRearmRequiresMatchingGeneration)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  runtime.on_transport_lost();
  auto rebuilding = runtime.snapshot();
  runtime.on_cmd_sent(rebuilding.session_id, 60U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(
      stopped_base(11U, rebuilding.session_id, 60U));
  }
  const auto recovered = runtime.snapshot();
  ASSERT_TRUE(recovered.communication_ready);
  ASSERT_TRUE(recovered.communication_rearm_required);

  EXPECT_FALSE(runtime.on_communication_rearm(
      recovered.command_generation - 1U));
  EXPECT_TRUE(runtime.on_communication_rearm(
      recovered.command_generation));
  EXPECT_TRUE(runtime.snapshot().fresh_twist_required);
  EXPECT_TRUE(runtime.on_fresh_twist());
}

TEST(Protocol5Runtime, ModeChangeStopsOldSessionAndRebuildsNewSession)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  ASSERT_TRUE(runtime.on_fresh_twist());
  const auto before = runtime.snapshot();

  const auto transition = runtime.on_mode_change();
  const auto after = runtime.snapshot();

  EXPECT_TRUE(transition.invalidate_command);
  EXPECT_FALSE(after.communication_ready);
  EXPECT_EQ(after.session_id, before.session_id);
  EXPECT_EQ(
    after.communication_state,
    Protocol5CommunicationState::ModeChangingStop);
  EXPECT_TRUE(after.mode_transition_pending);
  EXPECT_GT(after.command_generation, before.command_generation);
  EXPECT_TRUE(after.fresh_twist_required);

  runtime.on_cmd_sent(after.session_id, 80U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(stopped_base(11U, after.session_id, 80U));
  }
  const auto rebuilding = runtime.snapshot();
  EXPECT_NE(rebuilding.session_id, before.session_id);
  EXPECT_FALSE(rebuilding.communication_ready);
  EXPECT_TRUE(rebuilding.mode_transition_pending);

  runtime.on_cmd_sent(rebuilding.session_id, 90U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(
      stopped_base(11U, rebuilding.session_id, 90U));
  }
  const auto ready = runtime.snapshot();
  ASSERT_TRUE(ready.communication_ready);
  EXPECT_TRUE(ready.mode_transition_pending);
  EXPECT_NE(
    ready.motion_inhibit_reasons &
    protocol5_inhibit_bit(Protocol5MotionInhibitReason::ModeTransition),
    0U);
  EXPECT_TRUE(runtime.on_mode_transition_complete(true));
  EXPECT_FALSE(runtime.snapshot().mode_transition_pending);
  EXPECT_TRUE(runtime.on_fresh_twist());
}

TEST(Protocol5Runtime, NotImplementedModeRemainsMotionInhibited)
{
  Protocol5RuntimeController runtime;
  establish(runtime);
  runtime.on_mode_change();
  auto changing = runtime.snapshot();
  runtime.on_cmd_sent(changing.session_id, 80U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(stopped_base(11U, changing.session_id, 80U));
  }
  changing = runtime.snapshot();
  runtime.on_cmd_sent(changing.session_id, 90U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(stopped_base(11U, changing.session_id, 90U));
  }

  ASSERT_TRUE(runtime.on_mode_transition_complete(false));
  const auto blocked = runtime.snapshot();
  EXPECT_FALSE(blocked.mode_transition_pending);
  EXPECT_TRUE(blocked.motion_inhibited);
  EXPECT_FALSE(runtime.on_fresh_twist());
}

}  // namespace

TEST(Protocol5RuntimeHeadingStop, RequiresTheExactHealthyRuntimeIdentity)
{
  washbot::Protocol5RuntimeController runtime;
  establish(runtime);
  auto current = runtime.snapshot();
  ASSERT_TRUE(current.have_boot_id);
  ASSERT_TRUE(current.fresh_twist_required);
  EXPECT_FALSE(runtime.on_fresh_heading_stop(current.boot_id + 1U, current.session_id,
                                            current.command_generation));
  EXPECT_FALSE(runtime.on_fresh_heading_stop(current.boot_id, current.session_id + 1U,
                                            current.command_generation));
  EXPECT_FALSE(runtime.on_fresh_heading_stop(current.boot_id, current.session_id,
                                            current.command_generation + 1U));
  EXPECT_TRUE(runtime.snapshot().fresh_twist_required);
  runtime.on_base_motion_safety(true);
  current = runtime.snapshot();
  EXPECT_FALSE(runtime.on_fresh_heading_stop(current.boot_id, current.session_id,
                                            current.command_generation));
  EXPECT_TRUE(runtime.snapshot().fresh_twist_required);
  runtime.on_base_motion_safety(false);
  current = runtime.snapshot();
  ASSERT_FALSE(current.motion_inhibited);
  EXPECT_TRUE(runtime.on_fresh_heading_stop(current.boot_id, current.session_id,
                                           current.command_generation));
  EXPECT_FALSE(runtime.snapshot().fresh_twist_required);
}

TEST(Protocol5RuntimeHeadingStop, ExplicitStopOnlyDuringIntentionalSessionRebuild)
{
  washbot::Protocol5RuntimeController runtime;
  establish(runtime);
  EXPECT_FALSE(washbot::protocol5_mode_rebuild_requires_stop(runtime.snapshot()));
  runtime.on_mode_change();
  auto changing = runtime.snapshot();
  EXPECT_FALSE(washbot::protocol5_mode_rebuild_requires_stop(changing));
  runtime.on_cmd_sent(changing.session_id, 80U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(stopped_base(11U, changing.session_id, 80U));
  }
  auto rebuilding = runtime.snapshot();
  EXPECT_TRUE(washbot::protocol5_mode_rebuild_requires_stop(rebuilding));
  runtime.on_cmd_sent(rebuilding.session_id, 90U, ControlMode::Stop);
  for (int count = 0; count < 3; ++count) {
    runtime.on_base_state(stopped_base(11U, rebuilding.session_id, 90U));
  }
  EXPECT_FALSE(washbot::protocol5_mode_rebuild_requires_stop(runtime.snapshot()));
  runtime.on_base_state_timeout();
  EXPECT_FALSE(washbot::protocol5_mode_rebuild_requires_stop(runtime.snapshot()));
}
