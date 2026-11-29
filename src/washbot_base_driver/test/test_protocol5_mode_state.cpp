#include <gtest/gtest.h>

#include <chrono>
#include <utility>

#include "washbot_base_driver/protocol5_mode_state.hpp"

namespace
{

using namespace std::chrono_literals;
using washbot::Protocol5CameraSemanticState;
using washbot::Protocol5CommandAction;
using washbot::Protocol5CommandKind;
using washbot::Protocol5ModeState;
using washbot::protocol5::CameraState;
using washbot::protocol5::CameraTarget;
using washbot::protocol5::RobotMode;
using washbot::protocol5::SystemState;
using washbot::protocol5::TaskState;

constexpr uint16_t kBoot = 17U;
constexpr uint16_t kSession = 29U;

Protocol5ModeState::TimePoint time_at(std::chrono::milliseconds offset)
{
  return Protocol5ModeState::TimePoint{} + offset;
}

void ready(Protocol5ModeState &state, uint16_t session = kSession)
{
  state.on_transport_available(true);
  state.on_session(session, kBoot, true, time_at(0ms));
}

SystemState system_state(
  RobotMode mode, TaskState task, CameraTarget target,
  CameraState camera_state, uint16_t session = kSession,
  uint16_t boot = kBoot)
{
  SystemState state;
  state.boot_id = boot;
  state.session_id_echo = session;
  state.mode = mode;
  state.state = task;
  state.camera_target = target;
  state.camera_state = camera_state;
  return state;
}

Protocol5CommandAction send_one(
  Protocol5ModeState &state, Protocol5ModeState::TimePoint now)
{
  const auto actions = state.on_tick(now);
  EXPECT_EQ(actions.size(), 1U);
  if (actions.empty()) {
    return {};
  }
  state.on_send_result(actions.front(), true, now);
  return actions.front();
}

TEST(Protocol5ModeState, StartupDoesNotInventCommands)
{
  Protocol5ModeState state;
  ready(state);

  EXPECT_TRUE(state.on_tick(time_at(0ms)).empty());
  const auto snapshot = state.snapshot();
  EXPECT_FALSE(snapshot.mode.has_request);
  EXPECT_FALSE(snapshot.camera.has_request);
}

TEST(Protocol5ModeState, InvalidValuesDoNotReplaceLegalRequests)
{
  Protocol5ModeState state;
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoWork, time_at(0ms)));
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Level, time_at(0ms)));

  EXPECT_FALSE(state.on_mode_request(static_cast<RobotMode>(6U), time_at(1ms)));
  EXPECT_FALSE(state.on_camera_request(CameraTarget::Unknown, time_at(1ms)));
  EXPECT_FALSE(state.on_camera_request(static_cast<CameraTarget>(3U), time_at(1ms)));

  const auto snapshot = state.snapshot();
  EXPECT_EQ(snapshot.mode.requested_mode, RobotMode::AutoWork);
  EXPECT_EQ(snapshot.camera.requested_target, CameraTarget::Level);
}

TEST(Protocol5ModeState, LatestPreSessionTargetsSendImmediatelyWhenReady)
{
  Protocol5ModeState state;
  ASSERT_TRUE(state.on_mode_request(RobotMode::ManualMapping, time_at(0ms)));
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoNavigation, time_at(1ms)));
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Level, time_at(0ms)));
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Down, time_at(1ms)));

  state.on_transport_available(true);
  EXPECT_TRUE(state.on_tick(time_at(2ms)).empty());
  ready(state);
  const auto actions = state.on_tick(time_at(3ms));

  ASSERT_EQ(actions.size(), 2U);
  EXPECT_EQ(actions[0].kind, Protocol5CommandKind::Mode);
  EXPECT_EQ(actions[0].mode, RobotMode::AutoNavigation);
  EXPECT_EQ(actions[0].session_id, kSession);
  EXPECT_EQ(actions[1].kind, Protocol5CommandKind::Camera);
  EXPECT_EQ(actions[1].camera_target, CameraTarget::Down);
  EXPECT_EQ(actions[1].session_id, kSession);
}

TEST(Protocol5ModeState, SameTargetRefreshIsIdempotent)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::ManualNavigation, time_at(0ms)));
  const auto first = send_one(state, time_at(0ms));
  const auto generation = state.snapshot().mode.request_generation;

  ASSERT_TRUE(state.on_mode_request(RobotMode::ManualNavigation, time_at(10ms)));
  const auto refresh = send_one(state, time_at(10ms));

  EXPECT_EQ(refresh.request_generation, first.request_generation);
  EXPECT_EQ(state.snapshot().mode.request_generation, generation);
}

TEST(Protocol5ModeState, ModeAndCameraUseIndependentOneHertzSchedules)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoWork, time_at(0ms)));
  auto mode = send_one(state, time_at(0ms));
  EXPECT_EQ(mode.kind, Protocol5CommandKind::Mode);

  ASSERT_TRUE(state.on_camera_request(CameraTarget::Down, time_at(400ms)));
  auto camera = send_one(state, time_at(400ms));
  EXPECT_EQ(camera.kind, Protocol5CommandKind::Camera);
  EXPECT_TRUE(state.on_tick(time_at(999ms)).empty());

  auto actions = state.on_tick(time_at(1000ms));
  ASSERT_EQ(actions.size(), 1U);
  EXPECT_EQ(actions.front().kind, Protocol5CommandKind::Mode);
  state.on_send_result(actions.front(), true, time_at(1000ms));
  EXPECT_TRUE(state.on_tick(time_at(1399ms)).empty());
  actions = state.on_tick(time_at(1400ms));
  ASSERT_EQ(actions.size(), 1U);
  EXPECT_EQ(actions.front().kind, Protocol5CommandKind::Camera);
}

TEST(Protocol5ModeState, ModeRequestNeverCreatesCameraRequest)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoWork, time_at(0ms)));

  const auto action = send_one(state, time_at(0ms));
  EXPECT_EQ(action.kind, Protocol5CommandKind::Mode);
  EXPECT_FALSE(state.snapshot().camera.has_request);
}

TEST(Protocol5ModeState, SessionChangeInvalidatesAndResendsBothTargets)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoMapping, time_at(0ms)));
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Level, time_at(0ms)));
  auto actions = state.on_tick(time_at(0ms));
  ASSERT_EQ(actions.size(), 2U);
  for (const auto &action : actions) {
    state.on_send_result(action, true, time_at(0ms));
  }

  state.on_session(30U, kBoot, false, time_at(100ms));
  EXPECT_TRUE(state.on_tick(time_at(100ms)).empty());
  auto lost = state.snapshot();
  EXPECT_FALSE(lost.mode.sent);
  EXPECT_FALSE(lost.camera.sent);
  EXPECT_FALSE(lost.mode.echo_matches);
  EXPECT_TRUE(lost.mode.resend_after_session_change);

  state.on_session(30U, kBoot, true, time_at(200ms));
  actions = state.on_tick(time_at(200ms));
  ASSERT_EQ(actions.size(), 2U);
  EXPECT_EQ(actions[0].session_id, 30U);
  EXPECT_EQ(actions[1].session_id, 30U);
}

TEST(Protocol5ModeState, AdmissionTimeoutPreservesModeForRebuiltSession)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::ManualMapping, time_at(0ms)));
  const auto first = send_one(state, time_at(0ms));
  EXPECT_EQ(first.session_id, kSession);

  state.on_communication_lost();
  state.clear_requests_for_admission(true);
  auto lost = state.snapshot();
  EXPECT_TRUE(lost.mode.has_request);
  EXPECT_FALSE(lost.mode.sent);
  EXPECT_TRUE(lost.mode.pending_send);

  state.on_session(30U, kBoot, false, time_at(100ms));
  state.on_session(30U, kBoot, true, time_at(200ms));
  const auto actions = state.on_tick(time_at(200ms));
  ASSERT_EQ(actions.size(), 1U);
  EXPECT_EQ(actions.front().kind, Protocol5CommandKind::Mode);
  EXPECT_EQ(actions.front().mode, RobotMode::ManualMapping);
  EXPECT_EQ(actions.front().session_id, 30U);
}

TEST(Protocol5ModeState, OldOrZeroSessionSystemStateCannotConfirm)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoWork, time_at(0ms)));
  send_one(state, time_at(0ms));
  state.on_session(30U, kBoot, true, time_at(1ms));

  auto old = system_state(
    RobotMode::AutoWork, TaskState::Running, CameraTarget::Unknown,
    CameraState::Unknown, kSession);
  EXPECT_FALSE(state.on_system_state(old, time_at(2ms)).accepted_for_current_context);
  old.session_id_echo = 0U;
  EXPECT_FALSE(state.on_system_state(old, time_at(3ms)).accepted_for_current_context);
  EXPECT_FALSE(state.snapshot().mode.echo_matches);
}

TEST(Protocol5ModeState, ModeEchoPreservesTaskStateAndMismatch)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_mode_request(RobotMode::AutoMapping, time_at(0ms)));
  send_one(state, time_at(0ms));

  auto mismatch = system_state(
    RobotMode::Idle, TaskState::Running, CameraTarget::Unknown,
    CameraState::Unknown);
  state.on_system_state(mismatch, time_at(10ms));
  EXPECT_FALSE(state.snapshot().mode.echo_matches);

  const auto not_implemented = system_state(
    RobotMode::AutoMapping, TaskState::NotImplemented,
    CameraTarget::Unknown, CameraState::Unknown);
  state.on_system_state(not_implemented, time_at(20ms));
  const auto snapshot = state.snapshot().mode;
  EXPECT_TRUE(snapshot.echo_matches);
  EXPECT_EQ(snapshot.task_state, TaskState::NotImplemented);
  EXPECT_EQ(snapshot.confirmation_generation, snapshot.request_generation);
}

TEST(Protocol5ModeState, ModeConfirmationRequiresNewerSystemSequence)
{
  Protocol5ModeState state;
  ready(state);
  auto baseline = system_state(
    RobotMode::Idle, TaskState::Idle, CameraTarget::Unknown,
    CameraState::Unknown);
  state.on_system_state(100U, baseline, time_at(0ms));
  ASSERT_TRUE(state.on_mode_request(RobotMode::ManualMapping, time_at(1ms)));
  send_one(state, time_at(1ms));

  auto running = system_state(
    RobotMode::ManualMapping, TaskState::Running, CameraTarget::Unknown,
    CameraState::Unknown);
  auto observation = state.on_system_state(100U, running, time_at(2ms));
  EXPECT_FALSE(observation.mode_transition_succeeded);
  EXPECT_FALSE(state.snapshot().mode.echo_matches);

  observation = state.on_system_state(101U, running, time_at(3ms));
  EXPECT_TRUE(observation.mode_transition_succeeded);
  EXPECT_TRUE(observation.mode_motion_authorized);
  EXPECT_TRUE(state.snapshot().mode.echo_matches);
}

TEST(Protocol5ModeState, FirstModeIsBaselineAndTaskChangesDoNotChangeMode)
{
  Protocol5ModeState state;
  ready(state);
  auto first = system_state(
    RobotMode::Idle, TaskState::Idle, CameraTarget::Unknown,
    CameraState::Unknown);
  auto observation = state.on_system_state(first, time_at(0ms));
  EXPECT_TRUE(observation.mode_baseline_established);
  EXPECT_FALSE(observation.actual_mode_changed);

  first.state = TaskState::Running;
  observation = state.on_system_state(first, time_at(10ms));
  EXPECT_FALSE(observation.actual_mode_changed);
  EXPECT_EQ(state.snapshot().mode.task_state, TaskState::Running);

  first.mode = RobotMode::ManualMapping;
  observation = state.on_system_state(first, time_at(20ms));
  EXPECT_TRUE(observation.actual_mode_changed);
  EXPECT_EQ(observation.previous_mode, RobotMode::Idle);
  EXPECT_EQ(observation.current_mode, RobotMode::ManualMapping);
}

class CameraFeedbackTest : public testing::TestWithParam<
    std::pair<CameraState, Protocol5CameraSemanticState>> {};

TEST_P(CameraFeedbackTest, RecordsOnlyReportedCameraSemantics)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Level, time_at(0ms)));
  send_one(state, time_at(0ms));

  const auto [reported, expected] = GetParam();
  const auto feedback = system_state(
    RobotMode::Idle, TaskState::Idle, CameraTarget::Level, reported);
  state.on_system_state(feedback, time_at(10ms));

  const auto snapshot = state.snapshot().camera;
  EXPECT_TRUE(snapshot.echo_matches);
  EXPECT_EQ(snapshot.camera_state, reported);
  EXPECT_EQ(snapshot.semantic_state, expected);
}

INSTANTIATE_TEST_SUITE_P(
  Protocol5CameraStates, CameraFeedbackTest,
  testing::Values(
    std::make_pair(CameraState::Moving, Protocol5CameraSemanticState::Moving),
    std::make_pair(CameraState::Ready, Protocol5CameraSemanticState::Ready),
    std::make_pair(CameraState::Fault, Protocol5CameraSemanticState::Fault),
    std::make_pair(
      CameraState::AcceptedUnverified,
      Protocol5CameraSemanticState::AcceptedUnverified)));

TEST(Protocol5ModeState, CameraMismatchAndUnknownRemainPending)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Down, time_at(0ms)));
  send_one(state, time_at(0ms));

  state.on_system_state(
    system_state(
      RobotMode::Idle, TaskState::Idle, CameraTarget::Level,
      CameraState::Ready),
    time_at(10ms));
  EXPECT_FALSE(state.snapshot().camera.echo_matches);
  EXPECT_EQ(
    state.snapshot().camera.semantic_state,
    Protocol5CameraSemanticState::Pending);

  state.on_system_state(
    system_state(
      RobotMode::Idle, TaskState::Idle, CameraTarget::Down,
      CameraState::Unknown),
    time_at(20ms));
  EXPECT_TRUE(state.snapshot().camera.echo_matches);
  EXPECT_EQ(
    state.snapshot().camera.semantic_state,
    Protocol5CameraSemanticState::Pending);
}

TEST(Protocol5ModeState, ResendTimeoutAndSendFailureNeverInferReady)
{
  Protocol5ModeState state;
  ready(state);
  ASSERT_TRUE(state.on_camera_request(CameraTarget::Down, time_at(0ms)));
  auto actions = state.on_tick(time_at(0ms));
  ASSERT_EQ(actions.size(), 1U);
  state.on_send_result(actions.front(), false, time_at(0ms));
  EXPECT_FALSE(state.snapshot().camera.sent);
  EXPECT_EQ(
    state.snapshot().camera.semantic_state,
    Protocol5CameraSemanticState::Pending);

  actions = state.on_tick(time_at(1000ms));
  ASSERT_EQ(actions.size(), 1U);
  state.on_send_result(actions.front(), true, time_at(1000ms));
  EXPECT_EQ(
    state.snapshot().camera.semantic_state,
    Protocol5CameraSemanticState::Pending);
}


TEST(Protocol5ModeState, ManualModeConfirmationSurvivesSequenceWrapAndRejectsReplay)
{
  Protocol5ModeState state;
  ready(state);
  const auto running = system_state(
    RobotMode::ManualNavigation, TaskState::Running, CameraTarget::Unknown,
    CameraState::Unknown);
  state.on_system_state(1000U, running, time_at(0ms));
  ASSERT_TRUE(state.on_mode_request(RobotMode::ManualNavigation, time_at(1ms)));
  send_one(state, time_at(1ms));

  for (uint32_t index = 1U; index <= 70000U; ++index) {
    const auto sequence = static_cast<uint16_t>(1000U + index);
    const auto observation = state.on_system_state(
      sequence, running, time_at(std::chrono::milliseconds(index * 100U)));
    ASSERT_TRUE(observation.mode_motion_authorized) << index;
    ASSERT_TRUE(state.snapshot().mode.echo_matches) << index;
  }
  const auto last = static_cast<uint16_t>(71000U);
  EXPECT_FALSE(state.on_system_state(last, running, time_at(7000100ms)).mode_motion_authorized);
  EXPECT_FALSE(state.on_system_state(
    static_cast<uint16_t>(last - 1U), running, time_at(7000200ms)).mode_motion_authorized);
  EXPECT_TRUE(state.on_system_state(
    static_cast<uint16_t>(last + 1U), running, time_at(7000300ms)).mode_motion_authorized);
  auto wrong_session = running;
  wrong_session.session_id_echo = kSession + 1U;
  EXPECT_FALSE(state.on_system_state(
    static_cast<uint16_t>(last + 2U), wrong_session,
    time_at(7000400ms)).accepted_for_current_context);
}

}  // namespace
