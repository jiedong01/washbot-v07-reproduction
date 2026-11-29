#include "p6_owner_runtime.hpp"
#include "washbot_base_driver/p6_allocator.hpp"
#include "washbot_base_driver/p6_input_freshness.hpp"

#include <arpa/inet.h>
#include <pthread.h>
#include <sys/socket.h>
#include <unistd.h>
#include <time.h>
#include <algorithm>
#include <atomic>
#include <array>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace washbot_base_driver::p6_owner {
namespace pa = washbot_base_driver::p6_allocator;
namespace pf = washbot_base_driver::p6_input_freshness;
namespace {
volatile sig_atomic_t forked_child = 0;
int fork_socket = -1;
std::atomic<bool> process_owner_in_use{false};
struct ProcessSlot {
  pid_t creator{getpid()};
  bool held{};
  ProcessSlot() {
    if (forked_child || process_owner_in_use.exchange(true))
      throw std::runtime_error("a P6 owner already exists in this process");
    held = true;
  }
  ~ProcessSlot() {
    if (held && !forked_child && getpid() == creator) process_owner_in_use.store(false);
  }
};
void close_socket_in_child() {
  forked_child = 1;
  if (fork_socket >= 0) { ::close(fork_socket); fork_socket = -1; }
}
std::array<uint8_t,4> ipv4(const std::string &text) {
  in_addr a{};
  if (inet_pton(AF_INET, text.c_str(), &a) != 1)
    throw std::invalid_argument("invalid IPv4 address: " + text);
  const auto *p = reinterpret_cast<const uint8_t *>(&a.s_addr);
  return {p[0], p[1], p[2], p[3]};
}
struct ControlTrack {
  uint64_t handle{}, boot{};
  uint32_t session{}, id{};
  pw::ControlOperation operation{};
  Goal goal{};
};
struct DeviceTrack { uint64_t handle{}; pw::Type type{}; uint32_t id{}; };
}
uint64_t monotonic_ns() {
  timespec ts{};
  if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0 || ts.tv_sec < 0 ||
      static_cast<uint64_t>(ts.tv_sec) >
          (std::numeric_limits<uint64_t>::max() - 999999999ULL) / 1000000000ULL)
    throw std::runtime_error("CLOCK_MONOTONIC is unavailable or overflows");
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}
void provision(const std::string &directory) { pa::Allocator::provision(directory); }

namespace {
uint64_t evidence_time() noexcept {
  timespec ts{};
  if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0 || ts.tv_sec < 0 ||
      static_cast<uint64_t>(ts.tv_sec) >
          (std::numeric_limits<uint64_t>::max() - 999999999ULL) / 1000000000ULL)
    return 0;
  return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<uint64_t>(ts.tv_nsec);
}
}  // namespace

struct Runtime::Impl {
  explicit Impl(const Config &);
  ~Impl();
  bool alive() const { return !forked_child && getpid() == creator_pid; }
  void error(const std::string &where, const std::string &what) {
    if (callbacks.error) callbacks.error(where, what);
  }
  void track(uint64_t, uint64_t, uint32_t, uint32_t, pw::ControlOperation, const Goal & = {});
  void track_stop(uint32_t, uint64_t, uint64_t, uint32_t, bool new_request = false,
                  uint64_t stop_input_seq = 0);
  template<typename F> auto checked(F &&fn, uint64_t stop_input_seq = 0) -> decltype(fn()) {
    const auto old_id = session->stop_request_id();
    const auto old_handle = session->handle();
    const auto old_boot = session->boot_id();
    const auto old_session = session->session_id();
    auto result = fn();
    const auto after = session->stop_request_id();
    if (after && after != old_id)
      track_stop(after, old_handle ? old_handle : session->handle(),
                 old_boot ? old_boot : session->boot_id(),
                 old_session ? old_session : session->session_id(), true, stop_input_seq);
    return result;
  }
  template<typename F> void checked_void(F &&fn) {
    const auto old_id = session->stop_request_id();
    const auto old_handle = session->handle();
    const auto old_boot = session->boot_id();
    const auto old_session = session->session_id();
    fn();
    const auto after = session->stop_request_id();
    if (after && after != old_id)
      track_stop(after, old_handle ? old_handle : session->handle(),
                 old_boot ? old_boot : session->boot_id(),
                 old_session ? old_session : session->session_id(), true);
  }
  void capture(const pm::CallResult &, uint64_t, uint64_t, uint32_t);
  void drain_results();
  void drain_events(uint64_t);
  void flush(uint64_t);
  void fail_closed(uint64_t, const std::string &);
  void latch_release(bool new_fault = false);
  void update_recovery(uint64_t);
  void pump();
  State state() const;
  void remember_stop(const StopEvidence &) noexcept;
  void observe_stop_frame(const pw::Frame &, uint64_t, bool) noexcept;

  ProcessSlot process_slot{};
  pid_t creator_pid{getpid()};
  int socket{-1};
  sockaddr_in peer{};
  std::unique_ptr<pa::Allocator> allocator;
  std::unique_ptr<ps::Session> session;
  std::unique_ptr<pm::Motion> motion;
  Callbacks callbacks{};
  uint64_t last_handle{}, last_boot{}, workflow{}, highest_input_seq{};
  uint32_t last_session{};
  bool ledger_fault{}, fault_reported{}, saw_stop{};
  bool awaiting_active_link{}, suspect_reported{}, release_required{}, terminal_owner{};
  bool sequence_exhausted{};
  uint32_t recovery_stop_id{};
  uint64_t recovery_ready_ns{}, open_reference_ns{}, pending_deadline_ns{};
  Goal accepted_goal{};
  uint8_t goal_result{};
  std::array<StopEvidence, 64> stop_evidence{};
  std::array<StopEvidence, 2> last_stop_feedback{};
  std::size_t stop_evidence_head{}, stop_evidence_size{};
  uint64_t stop_evidence_dropped{};
  std::vector<ControlTrack> controls;
  std::vector<DeviceTrack> devices;
  pw::LinkState last_link{};
  uint64_t last_link_ns{}, last_action_ns{}, last_action_ms{};
};

Runtime::Impl::Impl(const Config &c) {
  if (c.state_dir.empty())
    throw std::invalid_argument("state_dir required; provision an empty 0700 directory explicitly");
  if (!c.local_port || !c.mcu_port) throw std::invalid_argument("UDP ports must be nonzero");
  (void)ipv4(c.local_ip);
  const auto peer_address = ipv4(c.mcu_ip);
  pa::Range reserved{};
  try {
    allocator = std::make_unique<pa::Allocator>(c.state_dir);
    reserved = allocator->reserve(1024, 1024);
  } catch (const std::exception &e) {
    throw std::runtime_error(std::string("allocator state unavailable, damaged, interrupted, locked or exhausted; ") +
        "do not delete, overwrite or re-provision existing state; investigate: " + e.what());
  }
  ps::Config config;
  config.mcu = {peer_address, c.mcu_port};
  config.handle_seed = reserved.handle_seed;
  config.handle_limit = reserved.handle_limit;
  config.session_seed = reserved.session_seed;
  config.session_limit = reserved.session_limit;
  config.camera_workflows[0] = kCameraWorkflow;
  session = std::make_unique<ps::Session>(config);
  socket = ::socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (socket < 0) throw std::runtime_error("UDP socket: " + std::string(std::strerror(errno)));
  sockaddr_in local{};
  local.sin_family = AF_INET; local.sin_port = htons(c.local_port);
  (void)inet_pton(AF_INET, c.local_ip.c_str(), &local.sin_addr);
  if (::bind(socket, reinterpret_cast<sockaddr *>(&local), sizeof(local)) != 0) {
    const auto e = std::string(std::strerror(errno)); ::close(socket); socket = -1;
    throw std::runtime_error("exclusive UDP bind failed: " + e);
  }
  peer.sin_family = AF_INET; peer.sin_port = htons(c.mcu_port);
  (void)inet_pton(AF_INET, c.mcu_ip.c_str(), &peer.sin_addr);
  fork_socket = socket;
  if (pthread_atfork(nullptr, nullptr, close_socket_in_child) != 0) {
    ::close(socket); socket = -1; fork_socket = -1;
    throw std::runtime_error("could not register fork guard");
  }
}
Runtime::Impl::~Impl() {
  if (!alive()) return;
  try {
    if (!terminal_owner && session && session->phase() == ps::Phase::Active && session->handle()) {
      uint32_t id = 0; const auto now = monotonic_ns() / 1000000ULL;
      (void)checked([&] { return session->stop(session->handle(), now, id); });
      flush(now);
      error("shutdown", "best-effort STOP sent; STOPPED unconfirmed");
    }
  } catch (...) { }
  if (socket >= 0) { ::close(socket); socket = -1; fork_socket = -1; }
}

void Runtime::Impl::track(uint64_t h, uint64_t b, uint32_t sid, uint32_t id,
                          pw::ControlOperation op, const Goal &goal) {
  if (!h || !id) { ledger_fault = true; return; }
  for (auto &t : controls) if (t.handle == h && t.id == id) {
    if (goal.request) t.goal = goal;
    return;
  }
  if (controls.size() >= 64) { ledger_fault = true; return; }
  controls.push_back({h, b, sid, id, op, goal});
}
void Runtime::Impl::track_stop(uint32_t id, uint64_t h, uint64_t b, uint32_t sid,
                               bool new_request, uint64_t stop_input_seq) {
  if (!id) return;
  track(h, b, sid, id, pw::ControlOperation::Stop);
  if (new_request) remember_stop({StopStage::Queued, h, b, evidence_time(), stop_input_seq, sid, id});
  saw_stop = true;
  if (release_required && recovery_stop_id != id) {
    recovery_stop_id = id; recovery_ready_ns = 0;
  }
}
void Runtime::Impl::latch_release(bool new_fault) {
  if (release_required && !new_fault) return;
  release_required = true; recovery_ready_ns = 0;
  const auto status = session->stop_status();
  recovery_stop_id = (status == ps::StopStatus::Pending || status == ps::StopStatus::Accepted)
      ? session->stop_request_id() : 0;
}
void Runtime::Impl::update_recovery(uint64_t ns) {
  if (!release_required) { recovery_ready_ns = 0; return; }
  const auto now_ms = ns / 1000000ULL;
  ps::LinkReference link{};
  const bool current = checked([&] { return session->link_reference(now_ms, link); });
  const bool ready = !terminal_owner && !sequence_exhausted && !awaiting_active_link &&
      !ledger_fault && !session->event_overflowed() && !session->control_result_overflowed() &&
      session->phase() == ps::Phase::Active && session->handle() && session->boot_id() &&
      session->session_id() && recovery_stop_id && session->stop_request_id() == recovery_stop_id &&
      session->stop_status() == ps::StopStatus::Stopped && !session->motion_locked() &&
      current && link.boot_id == session->boot_id();
  if (!ready) { recovery_ready_ns = 0; return; }
  if (!recovery_ready_ns) recovery_ready_ns = ns;
}
void Runtime::Impl::capture(const pm::CallResult &r, uint64_t h, uint64_t b, uint32_t sid) {
  if (r.stop_request_id) track_stop(r.stop_request_id, h, b, sid);
  if (motion && motion->snapshot().needs_release && !release_required) latch_release();
  if (r.goal_request_id) {
    Goal g{h, b, sid, r.goal_request_id, r.action_id, r.revision, r.target,
           r.operation, static_cast<uint8_t>(motion->snapshot().direction)};
    track(h, b, sid, r.goal_request_id, static_cast<pw::ControlOperation>(r.operation), g);
  }
}
void Runtime::Impl::drain_results() {
  for (auto it = controls.begin(); it != controls.end();) {
    ps::ControlResult r{};
    if (!session->take_control_result(it->handle, it->id, r)) { ++it; continue; }
    if (callbacks.control_result) callbacks.control_result(r, it->goal);
    if (r.operation == pw::ControlOperation::Open && r.response_received &&
        r.response_status == ps::Status::Accepted && r.handle == session->handle() &&
        r.boot_id == session->boot_id() && r.session_id == session->session_id()) {
      const auto ns = monotonic_ns();
      const bool already_current = last_link_ns && ns >= last_link_ns &&
          ns - last_link_ns <= 500000000ULL && last_link.boot_id == r.boot_id &&
          last_link.active_session == r.session_id && last_link.session_highwater >= r.session_id &&
          last_link.state == 2 && (last_link.flags & 7U) == 7U &&
          !(last_link.flags & 0x18U) && !last_link.fault_class;
      awaiting_active_link = !already_current;
      pending_deadline_ns = open_reference_ns <= std::numeric_limits<uint64_t>::max() - 500000000ULL
          ? open_reference_ns + 500000000ULL : 0;
      suspect_reported = false;
    }
    const bool goal = r.operation == pw::ControlOperation::DriveGoal ||
                      r.operation == pw::ControlOperation::TurnGoal;
    if (goal && it->goal.request && r.response_received &&
        r.response_status == ps::Status::Accepted &&
        r.handle == session->handle() && r.boot_id == session->boot_id() &&
        r.session_id == session->session_id()) {
      if (accepted_goal.request != it->goal.request) goal_result = 0;
      accepted_goal = it->goal;
    }
    const bool stop_done = r.stop_status == ps::StopStatus::Stopped ||
        r.stop_status == ps::StopStatus::Unconfirmed ||
        r.stop_status == ps::StopStatus::TimedOut ||
        r.stop_status == ps::StopStatus::Rejected;
    if (r.response_received && (r.operation != pw::ControlOperation::Stop || stop_done))
      it = controls.erase(it);
    else
      ++it;
  }
  for (auto it = devices.begin(); it != devices.end();) {
    ps::DeviceResult r{};
    if (!session->take_device_result(it->handle, it->type, it->id, r)) { ++it; continue; }
    if (callbacks.device_result) callbacks.device_result(r);
    it = devices.erase(it);
  }
}
void Runtime::Impl::drain_events(uint64_t now_ms) {
  ps::EventNotice n{};
  while (session->take_event(n)) {
    // The sole consumer records/broadcasts before forwarding to Motion.
    if (!callbacks.event) { ledger_fault = true; return; }
    callbacks.event(n);
    const auto &e = n.event;
    if (!n.retired_input && !n.identity_uncertain && e.event >= 1 && e.event <= 4) {
      for (const auto &t : controls) {
        const auto &g = t.goal;
        if (g.request && g.boot == e.boot_id && g.session == e.session_id &&
            g.request == e.request_id && g.action == e.action_id && g.revision == e.revision &&
            motion && motion->snapshot().input_epoch == n.input_epoch) {
          accepted_goal = g;
          break;
        }
      }
      if (accepted_goal.boot == e.boot_id && accepted_goal.session == e.session_id &&
          accepted_goal.request == e.request_id && accepted_goal.action == e.action_id &&
          accepted_goal.revision == e.revision)
        goal_result = e.event;
    }
    if (motion) {
      const auto h = session->handle(), b = session->boot_id();
      const auto sid = session->session_id();
      const auto result = checked([&] { return motion->observe(*session, n, now_ms); });
      capture(result, h, b, sid);
    }
  }
}
void Runtime::Impl::remember_stop(const StopEvidence &entry) noexcept {
  if (entry.stage == StopStage::Response || entry.stage == StopStage::StopEvent) {
    auto &last = last_stop_feedback[entry.stage == StopStage::Response ? 0 : 1];
    if (last.stage == entry.stage && last.boot == entry.boot && last.session == entry.session &&
        last.request == entry.request && last.event_id == entry.event_id &&
        last.frame_seq == entry.frame_seq && last.code == entry.code && last.outcome == entry.outcome)
      return;
    last = entry;
  }
  if (stop_evidence_size == stop_evidence.size()) { ++stop_evidence_dropped; return; }
  stop_evidence[(stop_evidence_head + stop_evidence_size++) % stop_evidence.size()] = entry;
}

void Runtime::Impl::observe_stop_frame(const pw::Frame &frame, uint64_t ns, bool processed) noexcept {
  if (frame.type == pw::Type::Response) {
    pw::Response r{};
    if (pw::unpack(frame, pw::Direction::McuToHost, r) == pw::Error::Ok &&
        r.ref_type == static_cast<uint8_t>(pw::Type::Control) &&
        r.ref_op == static_cast<uint8_t>(pw::ControlOperation::Stop))
      remember_stop({StopStage::Response, 0, r.boot_id, ns, 0, r.session_id, r.reply_id,
                     0, 0, r.ref_seq, r.result, processed});
  } else if (frame.type == pw::Type::Event) {
    pw::Event e{};
    if (pw::unpack(frame, e) == pw::Error::Ok &&
        (e.event == static_cast<uint8_t>(pw::EventKind::Stopped) ||
         e.event == static_cast<uint8_t>(pw::EventKind::StopUnconfirmed)))
      remember_stop({StopStage::StopEvent, 0, e.boot_id, ns, 0, e.session_id, e.request_id,
                     e.event_id, e.stamp_ms, frame.seq, e.event, processed});
  }
}

void Runtime::Impl::flush(uint64_t now_ms) {
  for (int i = 0; i < 64; ++i) {
    ps::Outbound out{};
    const bool ready = checked([&] { return session->poll_outbound(now_ms, out); });
    if (!ready) return;
    pw::Control c{};
    bool is_stop = false;
    if (out.type == pw::Type::Control) {
      pw::Frame f{};
      if (pw::decode_envelope(out.bytes.data(), out.bytes.size(), pw::Direction::HostToMcu, f)
              != pw::Error::Ok || pw::unpack(f, c) != pw::Error::Ok) {
        ledger_fault = true;
      } else {
        const auto op = static_cast<pw::ControlOperation>(c.operation);
        is_stop = op == pw::ControlOperation::Stop;
        if (op != pw::ControlOperation::Heartbeat && op != pw::ControlOperation::Lease)
          track(session->handle(), c.boot_id, c.session_id, c.request_id, op);
      }
    }
    const auto sent = ::sendto(socket, out.bytes.data(), out.bytes.size(), 0,
                               reinterpret_cast<const sockaddr *>(&peer), sizeof(peer));
    const bool ok = sent == static_cast<ssize_t>(out.bytes.size());
    const int saved_errno = errno;
    const auto report_ns = monotonic_ns();
    const auto report_now = report_ns / 1000000ULL;
    const bool reported = checked([&] { return session->report_sent(out.token, ok, report_now); });
    if (is_stop)
      remember_stop({StopStage::UdpSend, session->handle(), c.boot_id, report_ns, 0,
                     c.session_id, c.request_id, 0, 0, out.seq, sent < 0 ? saved_errno : 0, ok});
    if (!reported) ledger_fault = true;
    if (!ok) { error("transport", "UDP send failed; errno=" + std::to_string(saved_errno)); return; }
    now_ms = report_now;
  }
}

void Runtime::Impl::fail_closed(uint64_t now_ms, const std::string &reason) {
  if (terminal_owner) return;
  // STOP takes priority. Send at most the offered STOP; never send a heartbeat
  // after invalidating this owner, and never claim its outcome is confirmed.
  if (session->phase() == ps::Phase::Active && session->handle()) {
    uint32_t id = 0;
    (void)checked([&] { return session->stop(session->handle(), now_ms, id); });
    ps::Outbound out{};
    if (checked([&] { return session->poll_outbound(now_ms, out); })) {
      pw::Frame frame{}; pw::Control control{};
      const bool is_stop = out.type == pw::Type::Control &&
          pw::decode_envelope(out.bytes.data(), out.bytes.size(), pw::Direction::HostToMcu, frame)
              == pw::Error::Ok && pw::unpack(frame, control) == pw::Error::Ok &&
          control.operation == static_cast<uint8_t>(pw::ControlOperation::Stop);
      ssize_t sent_bytes = -1;
      if (is_stop)
        sent_bytes = ::sendto(socket, out.bytes.data(), out.bytes.size(), 0,
                             reinterpret_cast<const sockaddr *>(&peer), sizeof(peer));
      const int saved_errno = errno;
      const bool sent = sent_bytes == static_cast<ssize_t>(out.bytes.size());
      const uint64_t report_ns = monotonic_ns();
      const uint64_t report_now = report_ns / 1000000ULL;
      (void)checked([&] { return session->report_sent(out.token, sent, report_now); });
      if (is_stop)
        remember_stop({StopStage::UdpSend, session->handle(), control.boot_id, report_ns, 0,
                       control.session_id, control.request_id, 0, 0, out.seq, sent_bytes < 0 ? saved_errno : 0, sent});
    }
  }
  terminal_owner = true;
  awaiting_active_link = false;
  latch_release(true);
  error("opening_guard_failed", reason + "; STOP is unconfirmed, heartbeat stopped");
}
void Runtime::Impl::pump() {
  if (!alive() || terminal_owner) return;
  if (!callbacks.event || !callbacks.control_result || !callbacks.device_result ||
      !callbacks.telemetry || !callbacks.error)
    throw std::runtime_error("owner callbacks are required before polling");
  for (int i = 0; i < 64; ++i) {
    std::array<uint8_t, pw::kMaxDatagramBytes> bytes{};
    sockaddr_in src{}; socklen_t len = sizeof(src);
    const auto n = ::recvfrom(socket, bytes.data(), bytes.size(), MSG_DONTWAIT | MSG_TRUNC,
                              reinterpret_cast<sockaddr *>(&src), &len);
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      if (errno == EINTR) continue;
      error("transport", "UDP receive failed; errno=" + std::to_string(errno)); break;
    }
    if (n > static_cast<ssize_t>(bytes.size()) || src.sin_family != AF_INET) continue;
    const uint64_t ns = monotonic_ns(), now_ms = ns / 1000000ULL;
    if (awaiting_active_link && (!pending_deadline_ns || ns >= pending_deadline_ns)) {
      fail_closed(now_ms, "current session LINK deadline expired"); return;
    }
    const auto *ip = reinterpret_cast<const uint8_t *>(&src.sin_addr.s_addr);
    const ps::Endpoint ep{{ip[0], ip[1], ip[2], ip[3]}, ntohs(src.sin_port)};
    // During OPEN confirmation a benign idle LINK may have been generated
    // before the accepted OPEN, or may represent a real rollback. Until a
    // current, healthy LINK is observed, both interpretations remain locked.
    pw::Frame candidate{};
    pw::LinkState candidate_link{};
    const auto *expected_ip = reinterpret_cast<const uint8_t *>(&peer.sin_addr.s_addr);
    const bool peer_match = ep == ps::Endpoint{{expected_ip[0], expected_ip[1],
        expected_ip[2], expected_ip[3]}, ntohs(peer.sin_port)};
    const bool decoded = peer_match &&
        pw::decode_envelope(bytes.data(), static_cast<std::size_t>(n),
                            pw::Direction::McuToHost, candidate) == pw::Error::Ok;
    const bool is_link = decoded && candidate.type == pw::Type::LinkState &&
        pw::unpack(candidate, candidate_link) == pw::Error::Ok;
    const bool wait = awaiting_active_link && session->phase() == ps::Phase::Active;
    const bool same_boot = is_link && candidate_link.boot_id == session->boot_id();
    const bool suspect_idle = wait && same_boot &&
        candidate_link.session_highwater < session->session_id() &&
        candidate_link.active_session == 0 && candidate_link.state == 1 &&
        (candidate_link.flags & 7U) == 7U && !(candidate_link.flags & 0x18U) &&
        !candidate_link.fault_class;
    if (suspect_idle) {
      if (!suspect_reported) {
        error("suspect_open_link", "not used as health: boot=" + std::to_string(candidate_link.boot_id) +
              " session_highwater=" + std::to_string(candidate_link.session_highwater) +
              " stamp_ms=" + std::to_string(candidate_link.stamp_ms) +
              " seq=" + std::to_string(candidate.seq) +
              " flags=" + std::to_string(static_cast<unsigned>(candidate_link.flags)));
        suspect_reported = true;
      }
      continue;
    }
    const uint32_t pending_session = session->session_id();
    const bool current_link = wait && same_boot && candidate_link.active_session == pending_session &&
        candidate_link.session_highwater >= pending_session && candidate_link.state == 2 &&
        (candidate_link.flags & 7U) == 7U && !(candidate_link.flags & 0x18U) &&
        !candidate_link.fault_class;
    if (wait && is_link && !current_link) {
      fail_closed(now_ms, "LINK conflict: boot=" + std::to_string(candidate_link.boot_id) +
          " highwater=" + std::to_string(candidate_link.session_highwater) +
          " active=" + std::to_string(candidate_link.active_session) +
          " stamp_ms=" + std::to_string(candidate_link.stamp_ms) +
          " seq=" + std::to_string(candidate.seq) +
          " state=" + std::to_string(static_cast<unsigned>(candidate_link.state)) +
          " flags=" + std::to_string(static_cast<unsigned>(candidate_link.flags)) +
          " fault=" + std::to_string(static_cast<unsigned>(candidate_link.fault_class)));
      return;
    }
    const bool processed = checked([&] {
      return session->receive(ep, bytes.data(), static_cast<std::size_t>(n), now_ms);
    });
    if (decoded) observe_stop_frame(candidate, ns, processed);
    if (current_link && processed && session->phase() == ps::Phase::Active &&
        session->session_id() == pending_session)
      awaiting_active_link = false;
    if (processed) {
      pw::Frame frame{};
      if (pw::decode_envelope(bytes.data(), static_cast<std::size_t>(n),
                              pw::Direction::McuToHost, frame) == pw::Error::Ok) {
        if (frame.type == pw::Type::LinkState) {
          pw::LinkState l{};
          if (pw::unpack(frame, l) == pw::Error::Ok) { last_link = l; last_link_ns = ns; }
        }
        if (frame.type == pw::Type::ActionState) { last_action_ns = ns; last_action_ms = now_ms; }
        if (frame.type != pw::Type::Event && frame.type != pw::Type::Response)
          callbacks.telemetry(frame, ns);
      }
    }
    drain_events(now_ms); drain_results(); flush(now_ms);
  }
  const uint64_t ns = monotonic_ns(), now_ms = ns / 1000000ULL;
  if (awaiting_active_link && (!pending_deadline_ns || ns >= pending_deadline_ns)) {
    fail_closed(now_ms, "current session LINK deadline expired"); return;
  }
  checked_void([&] { session->tick(now_ms); });
  if (motion) {
    const auto h = session->handle(), b = session->boot_id();
    const auto sid = session->session_id();
    const auto result = checked([&] { return motion->tick(*session, now_ms); });
    capture(result, h, b, sid);
  }
  drain_events(now_ms); drain_results();
  if (session->phase() != ps::Phase::Active) awaiting_active_link = false;
  update_recovery(ns);
  if ((ledger_fault || session->event_overflowed() || session->control_result_overflowed()) &&
      !fault_reported) {
    fault_reported = true;
    error("evidence", "bounded ledger overflow; motion locked and STOP requested");
    if (session->phase() == ps::Phase::Active && session->handle()) {
      uint32_t id = 0;
      (void)checked([&] { return session->stop(session->handle(), now_ms, id); });
    }
  }
  flush(now_ms);
}
State Runtime::Impl::state() const {
  State out{};
  if (!alive()) return out;
  out.phase = terminal_owner ? ps::Phase::Lost : session->phase();
  out.owner_invalidated = terminal_owner; out.stop_status = session->stop_status();
  out.release_status = session->release_status();
  out.awaiting_active_link = awaiting_active_link && out.phase == ps::Phase::Active;
  out.release_required = release_required;
  out.release_stop_pending = release_required && !recovery_ready_ns;
  out.sequence_exhausted = sequence_exhausted;
  out.stop_request_id = session->stop_request_id();
  out.motion_locked = terminal_owner || session->motion_locked() || out.awaiting_active_link ||
                      release_required || (motion && (motion->snapshot().needs_release ||
                                                       motion->snapshot().phase == pm::Phase::Fault));
  out.evidence_fault = ledger_fault || session->event_overflowed() || session->control_result_overflowed();
  if (session->handle()) {
    out.handle = session->handle(); out.boot = session->boot_id(); out.session = session->session_id();
  } else if (out.phase == ps::Phase::Lost || out.phase == ps::Phase::NoLink) {
    out.handle = last_handle; out.boot = last_boot; out.session = last_session;
  } else {
    out.handle = 0; out.boot = session->boot_id(); out.session = 0;
  }
  out.action_rx_ns = last_action_ns; out.action_rx_ms = last_action_ms;
  const auto now = monotonic_ns();
  out.have_link = !terminal_owner && out.phase != ps::Phase::Lost && out.phase != ps::Phase::NoLink &&
                  !out.awaiting_active_link && last_link_ns && now >= last_link_ns &&
                  now - last_link_ns <= 500000000ULL && last_link.boot_id == out.boot;
  if (out.have_link) { out.link = last_link; out.link_rx_ns = last_link_ns; }
  out.last_link = last_link;
  out.last_link_rx_ns = last_link_ns;
  if (out.have_link) out.link_withheld_reason = "";
  else if (terminal_owner) out.link_withheld_reason = "owner_invalidated";
  else if (!last_link_ns) out.link_withheld_reason = "link_not_observed";
  else if (last_link.boot_id != out.boot) out.link_withheld_reason = "link_boot_mismatch";
  else if (now < last_link_ns) out.link_withheld_reason = "link_clock_mismatch";
  else if (now - last_link_ns > 500000000ULL) out.link_withheld_reason = "link_stale";
  else if (out.awaiting_active_link) out.link_withheld_reason = "awaiting_current_session_link";
  else if (out.phase == ps::Phase::Lost) out.link_withheld_reason = "owner_session_lost";
  else if (out.phase == ps::Phase::NoLink) out.link_withheld_reason = "owner_no_link";
  if (motion) { out.have_motion = true; out.motion = motion->snapshot(); }
  out.accepted_goal = accepted_goal; out.goal_result = goal_result;
  return out;
}

Runtime::Runtime(const Config &c) : impl_(std::make_unique<Impl>(c)) {}
Runtime::~Runtime() = default;
void Runtime::set_callbacks(Callbacks c) {
  if (!impl_->alive()) return;
  impl_->callbacks = std::move(c);
}
Acquire Runtime::acquire(uint64_t wf) {
  auto &x = *impl_;
  if (!x.alive() || x.terminal_owner || (wf != kManualWorkflow && wf != kCameraWorkflow) ||
      x.ledger_fault || x.session->control_result_overflowed() || x.session->event_overflowed())
    return {ps::Submit::Unauthorized, 0, 0, 0};
  const auto now = monotonic_ns() / 1000000ULL;
  x.open_reference_ns = x.last_link_ns;
  const auto a = x.checked([&] { return x.session->acquire(wf, now); });
  if (a.code != ps::Submit::Ok) return {a.code, 0, 0, 0};
  x.workflow = wf; x.motion = std::make_unique<pm::Motion>();
  x.accepted_goal = {}; x.goal_result = 0; x.highest_input_seq = 0; x.saw_stop = false;
  x.awaiting_active_link = false; x.suspect_reported = false;
  x.release_required = false; x.recovery_stop_id = 0; x.recovery_ready_ns = 0; x.sequence_exhausted = false;
  x.last_handle = a.handle; x.last_boot = x.session->boot_id(); x.last_session = x.session->session_id();
  x.flush(now);
  return {a.code, a.handle, x.last_boot, x.last_session};
}
ps::Submit Runtime::release(uint64_t handle, uint64_t wf) {
  auto &x = *impl_;
  if (!x.alive() || x.terminal_owner || !handle || handle != x.session->handle() || wf != x.workflow)
    return ps::Submit::Unauthorized;
  const auto now = monotonic_ns() / 1000000ULL;
  const auto prior_stop_id = x.session->stop_request_id();
  const auto boot = x.session->boot_id();
  const auto sid = x.session->session_id();
  const auto result = x.checked([&] { return x.session->release(handle, now); });
  const auto stop_id = x.session->stop_request_id();
  if (stop_id && stop_id != prior_stop_id)
    x.remember_stop({StopStage::ReleaseQueued, handle, boot, evidence_time(), 0, sid, stop_id});
  x.flush(now); return result;
}
DeviceSubmit Runtime::submit_camera(uint64_t h, uint64_t boot, uint32_t sid,
                                    const std::vector<uint8_t> &body) {
  auto &x = *impl_;
  if (!x.alive() || x.terminal_owner || x.workflow != kCameraWorkflow || !h || h != x.session->handle() ||
      boot != x.session->boot_id() || sid != x.session->session_id())
    return {ps::Submit::Unauthorized, 0};
  if (body.size() != 4 || (body[0] != 1 && body[0] != 2) || body[1] || body[2] || body[3])
    return {ps::Submit::Invalid, 0};
  if (x.devices.size() >= 4 || x.ledger_fault) return {ps::Submit::Busy, 0};
  uint32_t id = 0;
  const auto now = monotonic_ns() / 1000000ULL;
  const auto result = x.checked([&] { return x.session->submit_device(h, pw::Type::Camera, body, now, id); });
  if (result == ps::Submit::Ok && id) x.devices.push_back({h, pw::Type::Camera, id});
  x.flush(now); return {result, id};
}
void Runtime::input(uint64_t h, uint64_t sequence, uint8_t direction,
                    uint16_t valid_ms, uint64_t issued_ns) {
  auto &x = *impl_;
  if (x.alive() && direction == 0) {
    const bool matches = h && h == x.session->handle();
    x.remember_stop({StopStage::IntentReceived, h, matches ? x.session->boot_id() : 0,
                     evidence_time(), sequence, matches ? x.session->session_id() : 0});
  }
  if (!x.alive() || x.terminal_owner || !x.motion || !h || h != x.session->handle() ||
      x.session->phase() != ps::Phase::Active) return;
  const uint64_t ns = monotonic_ns(), now = ns / 1000000ULL;
  if (x.motion->snapshot().needs_release && !x.release_required) x.latch_release();
  x.update_recovery(ns);
  const bool stop = direction == 0;
  const uint64_t previous = x.highest_input_seq;
  const bool fresh = sequence && sequence > previous;
  const bool gap = fresh && sequence != previous + 1;
  if (fresh) x.highest_input_seq = sequence;
  const bool was_exhausted = x.sequence_exhausted;
  if (fresh && sequence == std::numeric_limits<uint64_t>::max()) x.sequence_exhausted = true;
  const bool sequence_fault = gap || (!stop && !fresh) || (!was_exhausted && x.sequence_exhausted);
  const auto report_rejection = [&](const char *reason, uint32_t stop_id) {
    if (x.callbacks.input_rejected)
      x.callbacks.input_rejected({h, x.session->boot_id(), sequence, issued_ns, ns,
                                  x.session->session_id(), stop_id, valid_ms, reason});
  };
  if (sequence_fault) {
    const bool first_rejection = !stop && !x.release_required;
    if (!x.release_required)
      x.error("input_sequence", "gap, replay or exhaustion: previous=" + std::to_string(previous) +
              " received=" + std::to_string(sequence) + "; STOP and fresh release required");
    x.latch_release(true);
    // Route stream faults through Motion's fault gate as invalid input. This
    // records the matching STOP even if a prior fault was already stopped;
    // previously stopped evidence cannot authorize a newly detected fault.
    const auto boot = x.session->boot_id(); const auto sid = x.session->session_id();
    const auto safe = x.checked([&] { return x.motion->input(*x.session, h, sequence, 255, 0, now); },
                                stop ? sequence : 0);
    x.capture(safe, h, boot, sid);
    if (first_rejection) report_rejection("input_sequence", safe.stop_request_id);
    const auto tick = x.checked([&] { return x.motion->tick(*x.session, now); }, stop ? sequence : 0);
    x.capture(tick, h, boot, sid);
    x.drain_events(now); x.drain_results();
    const auto finish_ns = monotonic_ns();
    x.update_recovery(finish_ns); x.flush(finish_ns / 1000000ULL);
    return;
  }
  if (!stop && x.sequence_exhausted) return;
  if (!stop && x.awaiting_active_link) { x.latch_release(); return; }
  if (!stop && x.release_required) return;
  if (!stop && (x.ledger_fault || x.session->control_result_overflowed() || x.session->event_overflowed()))
    return;
  const auto bind_stop_intent = [&] {
    // Report the transaction observed for a zero-authorization STOP, including
    // the case where the existing owner deadline already started it.
    if (!stop || !fresh || gap || valid_ms || issued_ns || x.sequence_exhausted) return;
    const auto status = x.session->stop_status();
    const auto request_id = x.session->stop_request_id();
    if (request_id && (status == ps::StopStatus::Pending || status == ps::StopStatus::Accepted ||
                       status == ps::StopStatus::Stopped)) {
      x.remember_stop({StopStage::IntentBound, h, x.session->boot_id(), evidence_time(),
                       sequence, x.session->session_id(), request_id});
    }
  };
  const auto movement = pf::check(direction, issued_ns, valid_ms, ns);
  const auto release = pf::release_evidence(issued_ns, valid_ms, ns);
  const bool release_ok = stop && x.release_required && fresh && !gap && !x.sequence_exhausted &&
      x.recovery_ready_ns && issued_ns > x.recovery_ready_ns && release.ok;
  if (stop && x.saw_stop && x.motion->snapshot().phase == pm::Phase::Idle &&
      !x.motion->snapshot().needs_release && x.session->stop_status() == ps::StopStatus::Stopped &&
      !x.session->motion_locked()) {
    if (!x.release_required) {
      bind_stop_intent();
      return;
    }
    if (release_ok) {
      x.release_required = false; x.recovery_stop_id = 0; x.recovery_ready_ns = 0; return;
    }
    // Deduplicate only the STOP belonging to this still-latched fault. If
    // the last STOP predates the fault, request a new STOP instead.
    if (x.recovery_stop_id && x.recovery_stop_id == x.session->stop_request_id()) {
      bind_stop_intent();
      return;
    }
  }
  const auto boot = x.session->boot_id(); const auto sid = x.session->session_id();
  const auto result = x.checked([&] {
    return x.motion->input(*x.session, h, sequence, stop ? 0 : (movement.ok ? direction : 255),
                           stop ? (release_ok ? release.remaining_ms : 0)
                                : (movement.ok ? movement.remaining_ms : 0), now);
  }, stop ? sequence : 0);
  x.capture(result, h, boot, sid);
  if (!stop && !result.accepted)
    report_rejection(movement.ok ? x.motion->snapshot().reason : movement.reason, result.stop_request_id);
  if (release_ok && result.accepted && x.session->stop_request_id() == x.recovery_stop_id &&
      x.session->stop_status() == ps::StopStatus::Stopped && !x.session->motion_locked() &&
      x.motion->snapshot().phase == pm::Phase::Idle && !x.motion->snapshot().needs_release) {
    x.release_required = false; x.recovery_stop_id = 0; x.recovery_ready_ns = 0;
  }
  const auto tick = x.checked([&] { return x.motion->tick(*x.session, now); }, stop ? sequence : 0);
  x.capture(tick, h, boot, sid);
  bind_stop_intent();
  x.drain_events(now); x.drain_results();
  const auto finish_ns = monotonic_ns();
  x.update_recovery(finish_ns); x.flush(finish_ns / 1000000ULL);
}
void Runtime::pump() { impl_->pump(); }
State Runtime::state() const { return impl_->state(); }
bool Runtime::take_stop_evidence(StopEvidence &entry) noexcept {
  auto &x = *impl_;
  if (!x.stop_evidence_size) return false;
  entry = x.stop_evidence[x.stop_evidence_head];
  x.stop_evidence_head = (x.stop_evidence_head + 1) % x.stop_evidence.size();
  --x.stop_evidence_size;
  return true;
}
uint64_t Runtime::dropped_stop_evidence() const noexcept { return impl_->stop_evidence_dropped; }
}
