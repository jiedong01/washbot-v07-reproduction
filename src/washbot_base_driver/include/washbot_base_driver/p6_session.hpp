#pragma once

#include "washbot_base_driver/protocol6_rc1.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace washbot_base_driver::p6_session {
namespace wire = washbot_base_driver::protocol6_rc1;

struct Endpoint {
  std::array<uint8_t, 4> address{};
  uint16_t port{};
  bool operator==(const Endpoint &other) const {
    return address == other.address && port == other.port;
  }
};
struct Config {
  Endpoint mcu{{192, 168, 10, 5}, 20001};
  uint64_t heartbeat_ms{100};
  uint64_t link_age_ms{500};
  uint64_t reply_timeout_ms{1000};
  uint64_t stop_timeout_ms{2000};
  // Owner must durably and exclusively reserve this entire non-overlapping
  // range before exposing any handle; usable handles are (seed, limit].
  // Core cannot verify persistence. Never derive this from a ROS request.
  uint64_t handle_seed{}, handle_limit{};
  // A separately, durably and exclusively reserved wire-session range.
  // Usable session IDs are (session_seed, session_limit]; never wrap.
  uint32_t session_seed{}, session_limit{};
  std::array<uint64_t, 8> camera_workflows{};
};
enum class Phase { NoLink, Ready, Opening, Active, Closing, Lost };
enum class Status { Queued, Sent, Accepted, Rejected, UnknownResult, TimedOut, Invalidated };
enum class StopStatus { None, Pending, Accepted, Stopped, Unconfirmed, TimedOut, Rejected };
enum class ReleaseStatus { None, Stopping, Closing, Complete, Unknown };
enum class Submit { Ok, Busy, Invalid, Unauthorized, NotReady, Exhausted };
struct AcquireResult { Submit code{Submit::NotReady}; uint64_t handle{}; };
struct LinkReference {
  uint64_t boot_id{};
  uint32_t stamp_ms{};
  uint64_t received_steady_ms{};
};
struct DeviceResult {
  wire::Type type{};
  uint32_t request_id{};
  Status status{Status::Queued};
  uint8_t result{};
  uint16_t ref_seq{};
  uint64_t handle{}, boot_id{};
  uint32_t session_id{};
};
struct ControlResult {
  uint64_t handle{}, boot_id{};
  uint32_t session_id{}, request_id{};
  wire::ControlOperation operation{};
  uint16_t ref_seq{};
  Status status{Status::Queued};
  Status response_status{Status::Queued};
  StopStatus stop_status{StopStatus::None};
  bool response_received{};
  uint8_t result{};
};
struct EventNotice {
  wire::Event event{};
  uint64_t received_steady_ms{}, input_epoch{};
  bool retired_input{};
  bool identity_uncertain{};  // Too old for the bounded dedup window.
  const char *stop_match_rejection{};  // Diagnostic only; static lifetime.
};
template<class T> struct Telemetry {
  T value{};
  uint16_t frame_seq{};
  uint64_t received_steady_ms{};
};
using LinkFeedback = Telemetry<wire::LinkState>;
using OdomFeedback = Telemetry<wire::Odom>;
using ImuFeedback = Telemetry<wire::Imu>;
struct ActionFeedback {
  wire::ActionState value{};
  uint16_t frame_seq{};
  uint64_t received_steady_ms{}, handle{};
};
struct DeviceFeedback {
  wire::Type type{};
  std::array<uint8_t,32> payload{};
  uint16_t frame_seq{};
  uint32_t mcu_stamp_ms{};
  uint64_t received_steady_ms{};
};
struct Outbound {
  uint64_t token{};
  wire::Type type{};
  uint32_t request_id{};
  uint16_t seq{};
  std::vector<uint8_t> bytes{};
};

// Rules are supplied only by trusted program composition, never a ROS input.
struct Rule { uint64_t workflow{}; wire::Type type{}; };
namespace test_support { class SessionHarness; }

// No IO, sleeping, callbacks, threads or internally read clock. Calls must be
// serialized by the owner; now_ms is from one steady monotonic clock. Outbound
// must be sent immediately and report_sent() called before the next poll.
class Session {
 public:
  explicit Session(const Config &config);
  ~Session();
  Session(Session &&) noexcept;
  Session &operator=(Session &&) noexcept;
  Session(const Session &) = delete;
  Session &operator=(const Session &) = delete;

  AcquireResult acquire(uint64_t workflow, uint64_t now_ms);
  Submit submit_goal(uint64_t handle, wire::ControlOperation operation,
      uint32_t action, uint32_t revision, int32_t target, uint16_t valid_ms,
      uint64_t input_epoch, uint64_t now_ms, uint32_t &request_id);
  Submit submit_lease(uint64_t handle, uint32_t action, uint16_t valid_ms,
      uint64_t input_epoch, uint64_t now_ms, uint32_t &request_id);
  Submit stop(uint64_t handle, uint64_t now_ms, uint32_t &request_id);
  Submit release(uint64_t handle, uint64_t now_ms);
  Submit submit_device(uint64_t handle, wire::Type type,
      const std::vector<uint8_t> &body, uint64_t now_ms, uint32_t &request_id);
  bool receive(const Endpoint &source, const uint8_t *data, std::size_t size,
      uint64_t now_ms);
  bool poll_outbound(uint64_t now_ms, Outbound &out);
  bool report_sent(uint64_t token, bool success, uint64_t now_ms);
  void tick(uint64_t now_ms);
  bool link_reference(uint64_t now_ms, LinkReference &out);
  bool take_device_result(uint64_t originating_handle, wire::Type type,
      uint32_t request_id, DeviceResult &out);
  // Emits changed transaction evidence; late responses can produce a second
  // update. The bounded ledger retains unanswered transactions for correlation.
  bool take_control_result(uint64_t originating_handle, uint32_t request_id,
      ControlResult &out);
  bool control_result_overflowed() const;
  bool take_event(EventNotice &out);
  // Raw decoded evidence, not proof of physical validity/completion. The
  // caller interprets MCU stamps, flags and epochs; max_age_ms is Host time.
  bool latest_link(uint64_t now_ms, uint64_t max_age_ms, LinkFeedback &out);
  bool latest_odom(uint64_t now_ms, uint64_t max_age_ms, OdomFeedback &out);
  bool latest_imu(uint64_t now_ms, uint64_t max_age_ms, ImuFeedback &out);
  bool latest_action(uint64_t handle, uint64_t now_ms, uint64_t max_age_ms, ActionFeedback &out);
  bool latest_device(wire::Type type, uint64_t now_ms, uint64_t max_age_ms,
      DeviceFeedback &out);
  Phase phase() const;
  uint64_t handle() const;
  uint32_t session_id() const;
  uint64_t boot_id() const;
  StopStatus stop_status() const;
  uint32_t stop_request_id() const;
  ReleaseStatus release_status() const;
  bool motion_locked() const;
  // Motion layer snapshots this for a fresh press; STOP, blocking and session
  // loss advance it and reject GOAL/LEASE submitted under an older value.
  uint64_t input_epoch() const;
  bool event_overflowed() const;
  Status goal_status() const;

 private:
  // Declarations preserve one class definition across all builds. Definitions
  // exist only in the separate, non-installed test library. The friend itself
  // is not a security boundary against trusted in-process native code.
  Session(const Config &, const std::array<Rule, 8> &rules);
  Session(const Config &, const std::array<Rule, 8> &rules,
      const std::array<uint32_t, 3> &test_request_floors);
  friend class test_support::SessionHarness;
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace washbot_base_driver::p6_session

