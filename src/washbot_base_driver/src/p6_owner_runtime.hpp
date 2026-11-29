#pragma once

#include "washbot_base_driver/p6_motion.hpp"
#include "washbot_base_driver/p6_session.hpp"
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace washbot_base_driver::p6_owner {
namespace ps = washbot_base_driver::p6_session;
namespace pm = washbot_base_driver::p6_motion;
namespace pw = washbot_base_driver::protocol6_rc1;

constexpr uint64_t kManualWorkflow = 1;
constexpr uint64_t kCameraWorkflow = 2;
struct Config {
  std::string state_dir, local_ip{"0.0.0.0"}, mcu_ip{"192.168.10.5"};
  uint16_t local_port{20001}, mcu_port{20001};
};
struct Goal {
  uint64_t handle{}, boot{};
  uint32_t session{}, request{}, action{}, revision{};
  int32_t target{};
  uint8_t operation{}, direction{};
};
struct State {
  ps::Phase phase{ps::Phase::NoLink};
  ps::StopStatus stop_status{ps::StopStatus::None};
  ps::ReleaseStatus release_status{ps::ReleaseStatus::None};
  uint64_t handle{}, boot{}, link_rx_ns{}, action_rx_ns{}, action_rx_ms{};
  uint32_t session{}, stop_request_id{};
  pw::LinkState link{}, last_link{};
  uint64_t last_link_rx_ns{};
  const char *link_withheld_reason{"UNKNOWN"};
  bool have_link{}, motion_locked{}, evidence_fault{}, have_motion{};
  bool awaiting_active_link{}, release_required{}, release_stop_pending{}, owner_invalidated{};
  bool sequence_exhausted{};
  pm::Snapshot motion{};
  Goal accepted_goal{};
  uint8_t goal_result{};
};
enum class StopStage { IntentReceived, Queued, UdpSend, Response, StopEvent, ReleaseQueued, IntentBound };
struct StopEvidence {
  StopStage stage{};
  uint64_t handle{}, boot{}, observed_ns{}, input_seq{};
  uint32_t session{}, request{}, event_id{}, mcu_stamp_ms{};
  uint16_t frame_seq{};
  int code{};
  bool outcome{};
};
struct InputRejection {
  uint64_t handle, boot_id, sequence, issued_ns, observed_ns;
  uint32_t session_id, stop_request_id;
  uint16_t valid_ms;
  const char *reason;
};
struct Callbacks {
  std::function<void(const InputRejection &)> input_rejected;
  std::function<void(const ps::EventNotice &)> event;
  std::function<void(const ps::ControlResult &, const Goal &)> control_result;
  std::function<void(const ps::DeviceResult &)> device_result;
  std::function<void(const pw::Frame &, uint64_t)> telemetry;
  std::function<void(const std::string &, const std::string &)> error;
};
struct Acquire {
  ps::Submit code{ps::Submit::NotReady};
  uint64_t handle{}, boot{};
  uint32_t session{};
};
struct DeviceSubmit {
  ps::Submit code{ps::Submit::NotReady};
  uint32_t request{};
};

// Serial execution only; the same instance owns the only socket and allocator.
class Runtime {
 public:
  explicit Runtime(const Config &);
  ~Runtime();
  Runtime(const Runtime &) = delete;
  Runtime &operator=(const Runtime &) = delete;
  void set_callbacks(Callbacks);
  Acquire acquire(uint64_t workflow);
  ps::Submit release(uint64_t handle, uint64_t workflow);
  DeviceSubmit submit_camera(uint64_t handle, uint64_t boot, uint32_t session,
                             const std::vector<uint8_t> &body);
  void input(uint64_t handle, uint64_t sequence, uint8_t direction,
             uint16_t valid_ms, uint64_t issued_ns);
  void pump();
  State state() const;
  bool take_stop_evidence(StopEvidence &) noexcept;
  uint64_t dropped_stop_evidence() const noexcept;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
uint64_t monotonic_ns();
void provision(const std::string &directory);
}
