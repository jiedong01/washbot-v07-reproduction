#pragma once

#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include "washbot_base_driver/protocol5.hpp"

namespace washbot
{

enum class Protocol5CommandKind : uint8_t
{
  Mode,
  Camera,
};

enum class Protocol5CameraSemanticState : uint8_t
{
  Pending,
  Moving,
  Ready,
  AcceptedUnverified,
  Fault,
};

struct Protocol5ModeCommandSnapshot
{
  bool has_request{false};
  protocol5::RobotMode requested_mode{protocol5::RobotMode::Idle};
  bool has_actual_mode{false};
  protocol5::RobotMode actual_mode{protocol5::RobotMode::Idle};
  protocol5::TaskState task_state{protocol5::TaskState::Idle};
  bool pending_send{false};
  bool sent{false};
  bool acknowledged{false};
  uint16_t command_sequence{0U};
  bool echo_matches{false};
  bool has_last_sent_time{false};
  std::chrono::steady_clock::time_point last_sent_time{};
  bool has_last_confirmed_time{false};
  std::chrono::steady_clock::time_point last_confirmed_time{};
  uint64_t request_generation{0U};
  uint64_t confirmation_generation{0U};
  uint16_t command_session_id{0U};
  bool resend_after_session_change{false};
  bool has_confirmation_baseline{false};
  uint16_t confirmation_baseline_sequence{0U};
};

struct Protocol5CameraCommandSnapshot
{
  bool has_request{false};
  protocol5::CameraTarget requested_target{protocol5::CameraTarget::Unknown};
  bool has_actual_target{false};
  protocol5::CameraTarget actual_target{protocol5::CameraTarget::Unknown};
  protocol5::CameraState camera_state{protocol5::CameraState::Unknown};
  bool pending_send{false};
  bool sent{false};
  bool acknowledged{false};
  uint16_t command_sequence{0U};
  bool echo_matches{false};
  Protocol5CameraSemanticState semantic_state{
    Protocol5CameraSemanticState::Pending};
  bool has_last_sent_time{false};
  std::chrono::steady_clock::time_point last_sent_time{};
  uint64_t request_generation{0U};
  uint16_t command_session_id{0U};
  bool resend_after_session_change{false};
};

struct Protocol5ModeStateSnapshot
{
  bool transport_available{false};
  bool communication_ready{false};
  uint16_t session_id{0U};
  uint16_t boot_id{0U};
  Protocol5ModeCommandSnapshot mode;
  Protocol5CameraCommandSnapshot camera;
};

struct Protocol5CommandAction
{
  Protocol5CommandKind kind{Protocol5CommandKind::Mode};
  uint16_t session_id{0U};
  protocol5::RobotMode mode{protocol5::RobotMode::Idle};
  protocol5::CameraTarget camera_target{protocol5::CameraTarget::Unknown};
  uint64_t request_generation{0U};
  uint16_t request_sequence{0U};
};

struct Protocol5SystemObservation
{
  bool accepted_for_current_context{false};
  bool mode_baseline_established{false};
  bool actual_mode_changed{false};
  bool mode_transition_succeeded{false};
  bool mode_motion_authorized{false};
  protocol5::RobotMode previous_mode{protocol5::RobotMode::Idle};
  protocol5::RobotMode current_mode{protocol5::RobotMode::Idle};
};

struct Protocol5ModeStateConfig
{
  std::chrono::milliseconds resend_interval{1000};
  // P5 and P6 may remain in one mode across a sequence wrap. Advance only
  // on a confirmed newer echo so a long session never uses an obsolete baseline.
  bool advance_confirmed_sequence_baseline{true};
};

class Protocol5ModeState
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;

  explicit Protocol5ModeState(Protocol5ModeStateConfig config = {});

  bool on_mode_request(protocol5::RobotMode mode, TimePoint now);
  bool on_camera_request(protocol5::CameraTarget target, TimePoint now);
  void on_transport_available(bool available);
  void on_session(
    uint16_t session_id, uint16_t boot_id, bool communication_ready,
    TimePoint now);
  void on_communication_lost();
  void clear_requests_for_admission(bool preserve_mode_request = false);
  std::vector<Protocol5CommandAction> on_tick(TimePoint now);
  void on_send_result(
    const Protocol5CommandAction &action, bool success, TimePoint now);
  bool on_ack(uint8_t request_type, uint16_t request_sequence,
    uint16_t context_id, bool accepted);
  Protocol5SystemObservation on_system_state(
    uint16_t envelope_sequence, const protocol5::SystemState &state,
    TimePoint now);
  Protocol5SystemObservation on_system_state(
    const protocol5::SystemState &state, TimePoint now);
  Protocol5ModeStateSnapshot snapshot() const;

private:
  static bool valid_mode(protocol5::RobotMode mode) noexcept;
  static bool valid_camera_target(protocol5::CameraTarget target) noexcept;
  static bool sequence_is_newer(uint16_t current, uint16_t previous) noexcept;
  bool send_context_valid_locked() const noexcept;
  void invalidate_context_locked(bool session_changed);
  bool mode_due_locked(TimePoint now) const;
  bool camera_due_locked(TimePoint now) const;

  Protocol5ModeStateConfig config_;
  mutable std::mutex mutex_;
  bool transport_available_{false};
  bool communication_ready_{false};
  uint16_t session_id_{0U};
  uint16_t boot_id_{0U};
  Protocol5ModeCommandSnapshot mode_;
  Protocol5CameraCommandSnapshot camera_;
  bool mode_send_in_flight_{false};
  bool camera_send_in_flight_{false};
  bool have_last_system_sequence_{false};
  uint16_t last_system_sequence_{0U};
};

const char *protocol5_camera_semantic_state_name(
  Protocol5CameraSemanticState state) noexcept;

}  // namespace washbot
