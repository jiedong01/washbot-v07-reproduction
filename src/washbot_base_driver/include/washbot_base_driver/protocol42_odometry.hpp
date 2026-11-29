#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>

#include "washbot_base_driver/protocol4.hpp"

namespace washbot
{

constexpr uint32_t protocol_status_bit(unsigned int index)
{
  return static_cast<uint32_t>(1U) << index;
}

constexpr uint32_t kProtocolStatusEstop = protocol_status_bit(3);
constexpr uint32_t kProtocolStatusLeftEncoderFault = protocol_status_bit(7);
constexpr uint32_t kProtocolStatusRightEncoderFault = protocol_status_bit(8);
constexpr uint32_t kProtocolStatusLeftDriverFault = protocol_status_bit(9);
constexpr uint32_t kProtocolStatusRightDriverFault = protocol_status_bit(10);
constexpr uint32_t kProtocolStatusOvercurrent = protocol_status_bit(11);
constexpr uint32_t kProtocolStatusUndervoltage = protocol_status_bit(12);
constexpr uint32_t kProtocolStatusOvertemp = protocol_status_bit(13);
constexpr uint32_t kProtocolStatusOdomInvalid = protocol_status_bit(16);
constexpr uint32_t kProtocolStatusControlLoopOverrun = protocol_status_bit(20);

constexpr uint32_t kProtocol42BasicFaultMask =
  kProtocolStatusEstop |
  kProtocolStatusLeftEncoderFault |
  kProtocolStatusRightEncoderFault |
  kProtocolStatusLeftDriverFault |
  kProtocolStatusRightDriverFault |
  kProtocolStatusOvercurrent |
  kProtocolStatusUndervoltage |
  kProtocolStatusOvertemp |
  kProtocolStatusControlLoopOverrun;

enum class OdometryValidityState
{
  Initializing,
  Invalid,
  Validating,
  Valid,
  Lost,
  ResetDetected,
};

inline const char *odometry_validity_state_name(OdometryValidityState state)
{
  switch (state) {
    case OdometryValidityState::Initializing: return "INITIALIZING";
    case OdometryValidityState::Invalid: return "INVALID";
    case OdometryValidityState::Validating: return "VALIDATING";
    case OdometryValidityState::Valid: return "VALID";
    case OdometryValidityState::Lost: return "LOST";
    case OdometryValidityState::ResetDetected: return "RESET_DETECTED";
  }
  return "UNKNOWN";
}

struct OdometryValidatorConfig
{
  int valid_frames_required{3};
  int64_t max_position_step_mm{250};
  int64_t max_yaw_step_mrad{500};
  int64_t max_tick_step{1000000};
  int64_t tick_reset_min_abs{1000};
  int64_t tick_reset_zero_window{10};
};

struct OdometryDecision
{
  OdometryValidityState state{OdometryValidityState::Initializing};
  bool publish_odometry{false};
  bool reset_detected{false};
  bool fault_active{false};
  std::string reason{"waiting_for_first_state"};
};

inline bool protocol41_invalid_odometry_semantics(
  const protocol4::BaseState &state)
{
  return (state.status_flags & kProtocolStatusOdomInvalid) != 0U &&
         state.x_mm == 0 && state.y_mm == 0 && state.yaw_mrad == 0 &&
         state.left_ticks == 0 && state.right_ticks == 0;
}

inline bool udp_peer_matches(
  uint32_t expected_address, uint16_t expected_port,
  uint32_t actual_address, uint16_t actual_port,
  bool verify_ip, bool verify_port)
{
  return (!verify_ip || expected_address == actual_address) &&
         (!verify_port || expected_port == actual_port);
}

class Protocol42OdometryValidator
{
public:
  explicit Protocol42OdometryValidator(
    OdometryValidatorConfig config = OdometryValidatorConfig{})
  : config_(config)
  {
    if (config_.valid_frames_required <= 0 ||
        config_.max_position_step_mm <= 0 ||
        config_.max_yaw_step_mrad <= 0 ||
        config_.max_tick_step <= 0 ||
        config_.tick_reset_min_abs <= 0 ||
        config_.tick_reset_zero_window < 0)
    {
      throw std::invalid_argument("invalid Protocol 4.2 odometry validator configuration");
    }
  }

  OdometryDecision observe(const protocol4::BaseState &sample)
  {
    const bool fault_active =
      (sample.status_flags & kProtocol42BasicFaultMask) != 0U ||
      sample.safety_state == 4U || sample.safety_state == 5U;
    if ((sample.status_flags & kProtocolStatusOdomInvalid) != 0U ||
        fault_active)
    {
      const bool was_valid =
        state_ == OdometryValidityState::Valid ||
        state_ == OdometryValidityState::Validating;
      state_ = was_valid ? OdometryValidityState::Lost :
        OdometryValidityState::Invalid;
      consecutive_valid_ = 0;
      have_previous_ = false;
      return decision(
        false, false, fault_active,
        fault_active ? "basic_fault_or_estop" : "ODOM_INVALID");
    }

    bool reset_detected = false;
    std::string invalid_reason;
    if (have_previous_) {
      if (sample.boot_id != previous_.boot_id) {
        reset_detected = true;
        invalid_reason = "boot_id_changed";
      } else {
        const uint32_t stamp_delta =
          static_cast<uint32_t>(sample.stamp_ms - previous_.stamp_ms);
        if (stamp_delta == 0U) {
          invalid_reason = "timestamp_not_advancing";
        } else if (stamp_delta > (uint32_t{1} << 31U)) {
          reset_detected = true;
          invalid_reason = "timestamp_regressed";
        }
      }

      if (invalid_reason.empty() &&
          (absolute_difference(sample.x_mm, previous_.x_mm) >
            static_cast<uint64_t>(config_.max_position_step_mm) ||
          absolute_difference(sample.y_mm, previous_.y_mm) >
            static_cast<uint64_t>(config_.max_position_step_mm) ||
          absolute_difference(sample.yaw_mrad, previous_.yaw_mrad) >
            static_cast<uint64_t>(config_.max_yaw_step_mrad)))
      {
        invalid_reason = "pose_jump";
      }
      if (invalid_reason.empty() &&
          (absolute_difference(sample.left_ticks, previous_.left_ticks) >
            static_cast<uint64_t>(config_.max_tick_step) ||
          absolute_difference(sample.right_ticks, previous_.right_ticks) >
            static_cast<uint64_t>(config_.max_tick_step)))
      {
        invalid_reason = "tick_jump";
      }
      if (invalid_reason.empty() && looks_like_tick_reset(sample, previous_)) {
        reset_detected = true;
        invalid_reason = "ticks_reset";
      }
    }

    previous_ = sample;
    have_previous_ = true;
    if (!invalid_reason.empty()) {
      state_ = reset_detected ? OdometryValidityState::ResetDetected :
        OdometryValidityState::Lost;
      consecutive_valid_ = 0;
      return decision(false, reset_detected, false, invalid_reason);
    }

    if (state_ != OdometryValidityState::Valid) {
      state_ = OdometryValidityState::Validating;
      ++consecutive_valid_;
      if (consecutive_valid_ >= config_.valid_frames_required) {
        state_ = OdometryValidityState::Valid;
      }
    }
    return decision(
      state_ == OdometryValidityState::Valid, false, false,
      state_ == OdometryValidityState::Valid ?
      "continuous_valid_states_confirmed" : "collecting_valid_states");
  }

  void mark_state_timeout()
  {
    state_ = OdometryValidityState::Lost;
    consecutive_valid_ = 0;
    have_previous_ = false;
    last_reason_ = "BASE_STATE_timeout";
  }

  OdometryValidityState state() const noexcept
  {
    return state_;
  }

  const std::string &last_reason() const noexcept
  {
    return last_reason_;
  }

  int consecutive_valid() const noexcept
  {
    return consecutive_valid_;
  }

private:
  template<typename IntegerT>
  static uint64_t absolute_difference(IntegerT left, IntegerT right)
  {
    const long double difference =
      static_cast<long double>(left) - static_cast<long double>(right);
    return static_cast<uint64_t>(std::fabs(difference));
  }

  bool looks_like_tick_reset(
    const protocol4::BaseState &sample,
    const protocol4::BaseState &previous) const
  {
    const bool previous_accumulated =
      absolute_difference(previous.left_ticks, int64_t{0}) >=
      static_cast<uint64_t>(config_.tick_reset_min_abs) ||
      absolute_difference(previous.right_ticks, int64_t{0}) >=
      static_cast<uint64_t>(config_.tick_reset_min_abs);
    const bool current_near_zero =
      absolute_difference(sample.left_ticks, int64_t{0}) <=
      static_cast<uint64_t>(config_.tick_reset_zero_window) &&
      absolute_difference(sample.right_ticks, int64_t{0}) <=
      static_cast<uint64_t>(config_.tick_reset_zero_window);
    const bool pose_rebuilt =
      absolute_difference(sample.x_mm, int32_t{0}) <= 10U &&
      absolute_difference(sample.y_mm, int32_t{0}) <= 10U &&
      absolute_difference(sample.yaw_mrad, int32_t{0}) <= 10U;
    return previous_accumulated && current_near_zero && pose_rebuilt;
  }

  OdometryDecision decision(
    bool publish, bool reset, bool fault, const std::string &reason)
  {
    last_reason_ = reason;
    return {state_, publish, reset, fault, reason};
  }

  OdometryValidatorConfig config_;
  OdometryValidityState state_{OdometryValidityState::Initializing};
  int consecutive_valid_{0};
  bool have_previous_{false};
  protocol4::BaseState previous_;
  std::string last_reason_{"waiting_for_first_state"};
};

}  // namespace washbot
