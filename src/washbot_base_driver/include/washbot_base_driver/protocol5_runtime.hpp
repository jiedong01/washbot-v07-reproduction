#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "washbot_base_driver/protocol4.hpp"

namespace washbot
{

enum class Protocol5CommunicationState : uint8_t
{
  EstablishingStop,
  ModeChangingStop,
  Verifying,
  Ready,
  BootChanged,
  LinkLost,
  HardTimeoutLocked,
  SessionMismatch,
};

enum class Protocol5SensorAvailability : uint8_t
{
  Unknown,
  Available,
  Stale,
  Fault,
  Unavailable,
};

enum class Protocol5DiscardedFrameReason : uint8_t
{
  Crc,
  Length,
  SemanticInvalid,
  UnknownType,
  UnknownEnum,
};

enum class Protocol5MotionInhibitReason : uint32_t
{
  CommunicationNotReady = uint32_t{1} << 0U,
  CommunicationRearmRequired = uint32_t{1} << 1U,
  BaseSafety = uint32_t{1} << 2U,
  UltrasonicDanger = uint32_t{1} << 3U,
  UltrasonicStale = uint32_t{1} << 4U,
  UltrasonicFault = uint32_t{1} << 5U,
  UltrasonicUnavailable = uint32_t{1} << 6U,
  ModeTransition = uint32_t{1} << 7U,
  ImuStale = uint32_t{1} << 8U,
  ImuFault = uint32_t{1} << 9U,
  ImuUnavailable = uint32_t{1} << 10U,
  OdomUnavailable = uint32_t{1} << 11U,
};

constexpr uint32_t protocol5_inhibit_bit(
  Protocol5MotionInhibitReason reason) noexcept
{
  return static_cast<uint32_t>(reason);
}

struct Protocol5RuntimeConfig
{
  bool ultrasonic_motion_gate{true};
  int healthy_base_frames_required{3};
  int stopped_frames_required{3};
  int16_t stopped_linear_threshold_mm_s{20};
  int16_t stopped_angular_threshold_mrad_s{30};
};

struct Protocol5RuntimeTransition
{
  Protocol5CommunicationState previous{
    Protocol5CommunicationState::EstablishingStop};
  Protocol5CommunicationState current{
    Protocol5CommunicationState::EstablishingStop};
  bool state_changed{false};
  bool invalidate_command{false};
  bool cancel_maintenance{false};
  bool boot_changed{false};
  bool session_changed{false};
  bool became_ready{false};
  std::string reason{"waiting_for_session_stop"};
};

struct Protocol5RuntimeSnapshot
{
  Protocol5CommunicationState communication_state{
    Protocol5CommunicationState::EstablishingStop};
  bool communication_ready{false};
  uint16_t session_id{1U};
  bool have_boot_id{false};
  uint16_t boot_id{0U};
  bool stop_sent{false};
  bool stop_echo_confirmed{false};
  int healthy_base_frames{0};
  int stopped_frames{0};
  bool motion_inhibited{true};
  uint32_t motion_inhibit_reasons{
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::CommunicationNotReady) |
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::UltrasonicUnavailable) |
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::OdomUnavailable)};
  uint64_t command_generation{1U};
  bool fresh_twist_required{true};
  bool communication_rearm_required{false};
  bool mode_transition_pending{false};
  Protocol5SensorAvailability odom_availability{
    Protocol5SensorAvailability::Unknown};
  Protocol5SensorAvailability ultrasonic_availability{
    Protocol5SensorAvailability::Unknown};
  Protocol5SensorAvailability imu_availability{
    Protocol5SensorAvailability::Unknown};
  uint64_t discarded_frames{0U};
  uint64_t crc_discarded_frames{0U};
  uint64_t length_discarded_frames{0U};
  uint64_t semantic_invalid_frames{0U};
  uint64_t unknown_type_frames{0U};
  uint64_t unknown_enum_frames{0U};
  std::string reason{"waiting_for_session_stop"};
};

// The old session has already reported stopped; the new session can bind only
// through explicit STOP frames. This never applies to an unexpected link loss.
inline bool protocol5_mode_rebuild_requires_stop(const Protocol5RuntimeSnapshot &snapshot) noexcept
{
  return snapshot.mode_transition_pending &&
         (snapshot.communication_state == Protocol5CommunicationState::EstablishingStop ||
          snapshot.communication_state == Protocol5CommunicationState::Verifying);
}

class Protocol5RuntimeController
{
public:
  explicit Protocol5RuntimeController(
    Protocol5RuntimeConfig config = {}, uint16_t initial_session_id = 1U);

  Protocol5RuntimeTransition on_cmd_sent(
    uint16_t session_id, uint16_t sequence,
    protocol4::ControlMode mode);
  Protocol5RuntimeTransition on_base_state(
    const protocol4::BaseState &state);
  Protocol5RuntimeTransition on_reliable_session_state(
    uint16_t boot_id, uint16_t session_id_echo);
  Protocol5RuntimeTransition on_transport_lost();
  Protocol5RuntimeTransition on_base_state_timeout();
  Protocol5RuntimeTransition on_frame_discarded(
    Protocol5DiscardedFrameReason reason);
  Protocol5RuntimeTransition on_base_motion_safety(bool inhibited);
  Protocol5RuntimeTransition on_ultrasonic_danger(bool active);
  Protocol5RuntimeTransition on_ultrasonic_availability(
    Protocol5SensorAvailability availability);
  Protocol5RuntimeTransition on_odom_availability(
    Protocol5SensorAvailability availability);
  Protocol5RuntimeTransition on_imu_availability(
    Protocol5SensorAvailability availability);
  Protocol5RuntimeTransition on_mode_change();
  bool on_mode_transition_complete(bool allow_motion);

  bool on_communication_rearm(uint64_t command_generation);
  bool on_fresh_twist();
  // Called only after a validated P5 STOP was successfully sent.
  bool on_fresh_heading_stop(uint16_t boot_id, uint16_t session_id, uint64_t generation);
  Protocol5RuntimeSnapshot snapshot() const;

private:
  Protocol5RuntimeTransition begin_transition_locked() const;
  Protocol5RuntimeTransition finish_transition_locked(
    Protocol5RuntimeTransition transition) const;
  bool observe_identity_locked(
    uint16_t boot_id, uint16_t session_id_echo,
    Protocol5RuntimeTransition &transition);
  void enter_communication_rebuild_locked(
    Protocol5CommunicationState state, const char *reason,
    bool require_rearm, Protocol5RuntimeTransition &transition);
  void advance_communication_locked();
  void update_stop_echo_locked(uint16_t command_sequence_echo);
  void invalidate_command_locked(Protocol5RuntimeTransition &transition);
  void set_inhibit_locked(
    Protocol5MotionInhibitReason reason, bool active,
    Protocol5RuntimeTransition &transition);
  uint16_t next_session_id_locked() const noexcept;

  Protocol5RuntimeConfig config_;
  mutable std::mutex mutex_;
  Protocol5CommunicationState communication_state_{
    Protocol5CommunicationState::EstablishingStop};
  uint16_t session_id_{1U};
  bool have_boot_id_{false};
  uint16_t boot_id_{0U};
  bool stop_sent_{false};
  uint16_t first_stop_sequence_{0U};
  uint16_t last_stop_sequence_{0U};
  bool stop_echo_confirmed_{false};
  int healthy_base_frames_{0};
  int stopped_frames_{0};
  bool communication_ready_{false};
  bool communication_event_latched_{false};
  bool communication_rearm_required_{false};
  bool mode_transition_pending_{false};
  uint32_t motion_inhibit_reasons_{
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::CommunicationNotReady) |
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::UltrasonicUnavailable) |
    protocol5_inhibit_bit(
      Protocol5MotionInhibitReason::OdomUnavailable)};
  uint64_t command_generation_{1U};
  bool fresh_twist_required_{true};
  Protocol5SensorAvailability odom_availability_{
    Protocol5SensorAvailability::Unknown};
  Protocol5SensorAvailability ultrasonic_availability_{
    Protocol5SensorAvailability::Unknown};
  Protocol5SensorAvailability imu_availability_{
    Protocol5SensorAvailability::Unknown};
  uint64_t discarded_frames_{0U};
  uint64_t crc_discarded_frames_{0U};
  uint64_t length_discarded_frames_{0U};
  uint64_t semantic_invalid_frames_{0U};
  uint64_t unknown_type_frames_{0U};
  uint64_t unknown_enum_frames_{0U};
  std::string reason_{"waiting_for_session_stop"};
};

const char *protocol5_communication_state_name(
  Protocol5CommunicationState state) noexcept;

}  // namespace washbot
