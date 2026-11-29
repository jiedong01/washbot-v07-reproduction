#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include "washbot_base_driver/protocol5.hpp"
#include "washbot_base_driver/protocol_profile.hpp"

namespace washbot::protocol5
{
struct SprayCommand
{
  uint16_t session_id{0};
  uint16_t height_mm{0};
  uint16_t pitch_axis_mrad{0};
  uint8_t water_on{0};
  uint8_t foam_on{0};
};
struct SprayState
{
  uint16_t height_mm{0};
  uint16_t pitch_axis_mrad{0};
  uint8_t water_on{0};
  uint8_t foam_on{0};
  uint8_t status{0};
};
enum class SprayDecodeError {None, WrongType, InvalidLength, InvalidValue};
std::vector<uint8_t> encode_spray_command(uint16_t sequence, const SprayCommand &command);
std::vector<uint8_t> encode_spray_state(uint16_t sequence, const SprayState &state);
SprayDecodeError decode_spray_command(const protocol4::Frame &frame, SprayCommand &command);
SprayDecodeError decode_spray_state(const protocol4::Frame &frame, SprayState &state);

struct SprayConfig
{
  bool enabled{false};
  int height_min{-1};
  int height_max{-1};
  int pitch_min{-1};
  int pitch_max{-1};
  int stopped_linear{-1};
  int stopped_angular{-1};
  int stopped_samples{-1};
  bool calibrated() const;
};
struct SprayGate
{
  uint16_t session{0};
  uint16_t boot{0};
  bool ready{false};
  bool capability{false};
  bool stopped{false};
  bool task_allowed{false};
  bool inhibited{true};
  uint8_t mode{0};
  uint8_t state{0};
  uint16_t fault{0};
};
class SprayController
{
public:
  using Clock = std::chrono::steady_clock;
  using TimePoint = Clock::time_point;
  explicit SprayController(SprayConfig config = {}): config_(config) {}
  void update_gate(const SprayGate &gate, TimePoint now);
  bool request(SprayCommand command, TimePoint now);
  std::vector<uint8_t> tick(TimePoint now);
  bool response(const TransactionResponse &response, bool ack, TimePoint now);
  bool observe(uint16_t sequence, const SprayState &state, TimePoint now);
  void revoke(const std::string &reason);
  bool fresh(TimePoint now) const;
  bool task_gate(TimePoint now) const;
  bool take_exit_request();
  const SprayGate &gate() const {return gate_;}
  std::optional<SprayCommand> target() const
  {
    return have_target_ ? std::optional<SprayCommand>(target_) : std::nullopt;
  }
  int64_t feedback_age_ms(TimePoint now) const
  {
    return have_feedback ?
      std::chrono::duration_cast<std::chrono::milliseconds>(now - feedback_time_).count() : -1;
  }
  uint16_t feedback_sequence() const {return feedback_sequence_.last();}
  bool acknowledged{false};
  bool pending{false};
  bool authorized{false};
  bool target_complete{false};
  bool have_feedback{false};
  bool post_ack_feedback{false};
  uint16_t sequence{0};
  uint8_t attempts{0};
  uint8_t result{0};
  uint16_t detail{0};
  uint64_t reserved_samples{0};
  uint64_t rejected_samples{0};
  uint64_t unexpected_responses{0};
  uint64_t accepted_responses{0};
  uint64_t failed_responses{0};
  uint64_t ack_timeouts{0};
  uint64_t rejected_commands{0};
  SprayState feedback;
  std::string reason{"initialization"};
private:
  bool gate_valid() const;
  bool reject(ResultCode code, uint16_t value, const char *message);
  SprayConfig config_;
  SprayGate gate_;
  SprayCommand target_;
  bool have_target_{false};
  bool exit_requested_{false};
  uint32_t issued_{0};
  uint16_t next_sequence_{0};
  SequenceTracker feedback_sequence_;
  TimePoint feedback_time_{};
  TimePoint ack_time_{};
  TimePoint sent_time_{};
  std::vector<uint8_t> frame_;
};
}
