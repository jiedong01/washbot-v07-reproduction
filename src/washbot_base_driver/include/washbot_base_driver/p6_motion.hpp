#pragma once

#include "washbot_base_driver/p6_session.hpp"
#include <cstdint>

namespace washbot_base_driver::p6_motion {
namespace session = washbot_base_driver::p6_session;

enum class Direction : uint8_t { Stop=0, Forward=1, Reverse=2, Left=3, Right=4 };
enum class Phase : uint8_t { Idle, Running, Stopping, Reached, Fault };
struct Config {
  uint16_t lease_valid_ms{200};
  uint64_t lease_interval_ms{80};
  uint64_t progress_age_ms{200};
  uint64_t progress_grace_ms{350};
  uint64_t stop_timeout_ms{2000};
  int32_t lead_mm{200}, lead_mrad{200}, revision_step{20};
};
struct Snapshot {
  Phase phase{Phase::Idle};
  Direction direction{Direction::Stop};
  uint64_t handle{}, boot_id{}, input_epoch{};
  uint32_t session_id{}, action_id{}, revision{}, request_id{}, stop_request_id{};
  int32_t target{}, progress{};
  uint32_t mcu_progress_ms{};
  uint64_t host_rx_steady_ms{};
  bool progress_valid{}, needs_release{};
  const char *reason{"idle"};
};

struct CallResult {
  bool accepted{};
  uint32_t goal_request_id{}, stop_request_id{}, action_id{}, revision{};
  int32_t target{};
  uint8_t operation{};
  explicit operator bool() const { return accepted; }
};

// Single-threaded owner only. The owner receives network frames, drains
// Session::take_event exactly once, and forwards each notice to observe().
// The motion component does not own Session, clock, IO, events, or results.
class Motion {
 public:
  explicit Motion(const Config &config = {});
  // Collect the returned IDs immediately, before the next call. Every call
  // creates at most one GOAL and one STOP; IDs remain visible on failure.
  // For STOP, valid_ms=0 always means stop-only. A positive valid_ms is
  // trusted owner-validated remaining lifetime of a post-recovery release;
  // this core does not authenticate or validate the producer's clock.
  CallResult input(session::Session &session, uint64_t handle, uint64_t sequence,
      uint8_t direction, uint16_t valid_ms, uint64_t now_ms);
  CallResult observe(session::Session &session, const session::EventNotice &event,
      uint64_t now_ms);
  CallResult tick(session::Session &session, uint64_t now_ms);
  const Snapshot &snapshot() const { return state_; }
 private:
  bool input_impl(session::Session &, uint64_t, uint64_t, uint8_t, uint16_t, uint64_t);
  void observe_impl(session::Session &, const session::EventNotice &, uint64_t);
  void tick_impl(session::Session &, uint64_t);
  void capture_goal(uint32_t, uint32_t, uint32_t, int32_t, session::wire::ControlOperation);
  void capture_stop_change(const session::Session &, uint32_t, CallResult &);
  bool valid_config() const;
  bool bind(session::Session &session, uint64_t handle, uint64_t now_ms);
  void request_stop(session::Session &session, uint64_t now_ms,
      bool fault, const char *reason);
  void fault(session::Session &session, uint64_t now_ms, const char *reason);
  void start_goal(session::Session &session, uint64_t now_ms);
  bool progress(session::Session &session, uint64_t now_ms);
  Config config_;
  Snapshot state_{};
  Direction desired_{Direction::Stop};
  uint64_t last_sequence_{}, clock_ms_{}, deadline_ms_{}, goal_since_ms_{};
  uint64_t lease_due_ms_{}, stop_since_ms_{};
  uint32_t action_counter_{}, odom_epoch_{};
  uint16_t imu_epoch_{};
  bool clock_set_{}, halt_after_stop_{}, fault_release_gate_{}, stop_evidence_disqualified_{};
  CallResult *call_{};  // owner calls are serialized and non-reentrant

};
}  // namespace washbot_base_driver::p6_motion
