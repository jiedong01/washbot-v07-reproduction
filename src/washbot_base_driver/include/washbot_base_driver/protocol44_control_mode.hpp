#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

#include "washbot_base_driver/protocol4.hpp"

namespace washbot
{

struct Protocol44ControlModeRequestResult
{
  bool accepted{false};
  bool completed{false};
  bool invalidate_command{false};
  uint64_t generation{0U};
  std::string reason;
};

struct Protocol44ControlModeSnapshot
{
  protocol4::ControlMode requested_mode{protocol4::ControlMode::Velocity};
  bool override_active{false};
  bool pending{false};
  bool completed{false};
  bool command_echoed{false};
  uint64_t generation{0U};
  std::string reason{"velocity_unlocked_waiting_for_new_twist"};
};

class Protocol44ControlModeController
{
public:
  Protocol44ControlModeRequestResult request(
    uint8_t requested_mode, bool velocity_unlock_allowed);
  void on_session_invalidated();
  void on_cmd_sent(protocol4::ControlMode mode, uint16_t sequence);
  bool observe(
    protocol4::ControlMode observed_mode, uint16_t command_sequence_echo,
    bool actual_stopped,
    bool matching_session);
  std::optional<protocol4::ControlMode> mode_for_send(
    bool session_ready, bool actual_stopped) const;

  Protocol44ControlModeSnapshot snapshot() const;
  bool velocity_unlocked() const;
  bool allows_disabled_state() const;

private:
  mutable std::mutex mutex_;
  Protocol44ControlModeSnapshot state_;
  bool command_sent_{false};
  uint16_t first_command_sequence_{0U};
  uint16_t last_command_sequence_{0U};
};

const char *protocol44_control_mode_name(protocol4::ControlMode mode) noexcept;

}  // namespace washbot
