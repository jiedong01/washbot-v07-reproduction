#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "washbot_base_driver/protocol4.hpp"

namespace washbot
{

enum class Protocol44SessionState
{
  EstablishingStop,
  Verifying,
  Ready,
  BootChanged,
  LinkLost,
  HardTimeoutLocked,
  SafetyLocked,
};

enum class Protocol44TimeoutSource
{
  BaseState,
  UltrasonicState,
  Transport,
};

struct Protocol44SessionConfig
{
  int healthy_base_frames_required{3};
  int healthy_ultrasonic_frames_required{3};
  int stopped_frames_required{3};
  int16_t stopped_linear_threshold_mm_s{20};
  int16_t stopped_angular_threshold_mrad_s{30};
  bool require_ultrasonic{true};
};

struct Protocol44SessionTransition
{
  Protocol44SessionState previous{Protocol44SessionState::EstablishingStop};
  Protocol44SessionState current{Protocol44SessionState::EstablishingStop};
  bool state_changed{false};
  bool invalidate_command{false};
  bool cancel_maintenance{false};
  bool boot_changed{false};
  bool session_changed{false};
  bool became_ready{false};
  std::string reason{"initializing"};
};

struct Protocol44SessionSnapshot
{
  Protocol44SessionState state{Protocol44SessionState::EstablishingStop};
  uint16_t session_id{1U};
  bool have_boot_id{false};
  uint16_t boot_id{0U};
  bool stop_sent{false};
  bool stop_echo_confirmed{false};
  bool base_healthy{false};
  bool ultrasonic_healthy{false};
  bool hard_timeout_active{false};
  int healthy_base_frames{0};
  int healthy_ultrasonic_frames{0};
  int stopped_frames{0};
  std::string reason{"initializing"};
};

class Protocol44SessionController
{
public:
  explicit Protocol44SessionController(
    Protocol44SessionConfig config = {}, uint16_t initial_session_id = 1U);

  Protocol44SessionTransition on_cmd_sent(
    uint16_t session_id, uint16_t sequence,
    protocol4::ControlMode mode);
  Protocol44SessionTransition on_base_state(
    const protocol4::BaseState &state, bool healthy);
  Protocol44SessionTransition on_ultrasonic_state(
    const protocol4::UltrasonicState &state, bool healthy);
  Protocol44SessionTransition on_timeout(Protocol44TimeoutSource source);
  Protocol44SessionTransition on_boot_change(uint16_t boot_id);
  Protocol44SessionTransition on_control_mode_rearm();

  Protocol44SessionSnapshot snapshot() const;
  bool ready() const;

private:
  Protocol44SessionTransition begin_transition_locked() const;
  Protocol44SessionTransition finish_transition_locked(
    Protocol44SessionTransition transition) const;
  void observe_boot_locked(
    uint16_t boot_id, Protocol44SessionTransition &transition);
  void enter_locked_state_locked(
    Protocol44SessionState state, const char *reason,
    Protocol44SessionTransition &transition);
  void clear_rearm_evidence_locked(bool clear_health);
  void update_stop_echo_locked(uint16_t command_sequence_echo);
  void advance_if_verified_locked();
  bool all_streams_healthy_locked() const;
  bool rearm_stop_verified_locked() const;
  uint16_t next_session_id_locked() const;

  Protocol44SessionConfig config_;
  mutable std::mutex mutex_;
  Protocol44SessionState state_{Protocol44SessionState::EstablishingStop};
  uint16_t session_id_{1U};
  bool have_boot_id_{false};
  uint16_t boot_id_{0U};
  bool stop_sent_{false};
  uint16_t first_stop_sequence_{0U};
  uint16_t last_stop_sequence_{0U};
  bool stop_echo_confirmed_{false};
  bool base_observed_{false};
  bool base_healthy_{false};
  bool ultrasonic_observed_{false};
  bool ultrasonic_healthy_{false};
  bool hard_timeout_active_{false};
  int healthy_base_frames_{0};
  int healthy_ultrasonic_frames_{0};
  int stopped_frames_{0};
  std::string reason_{"waiting_for_session_stop"};
};

const char *protocol44_session_state_name(Protocol44SessionState state) noexcept;

}  // namespace washbot
