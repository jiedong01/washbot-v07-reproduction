#include "washbot_base_driver/p6_session.hpp"
#include "washbot_base_driver/protocol6_spray.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <utility>

namespace washbot_base_driver::p6_session {
namespace spray = washbot_base_driver::protocol6_spray;
namespace {
constexpr std::size_t kDevices = 4;
constexpr std::size_t kAcks = 16;
constexpr std::size_t kEvents = 16;
constexpr std::size_t kEventWindow = 64;
constexpr std::size_t kControls = 32;
constexpr uint64_t kRetryMs = 100;
constexpr uint64_t kHeartbeatTimeoutMs = 1000;

bool terminal(Status status) {
  return status != Status::Queued && status != Status::Sent;
}
bool newer16(uint16_t n, uint16_t previous) {
  const auto d = static_cast<uint16_t>(n - previous);
  return d != 0 && d < 0x8000u;
}
bool newer32(uint32_t n, uint32_t previous) {
  const auto d = static_cast<uint32_t>(n - previous);
  return d != 0 && d < 0x80000000u;
}
bool not_before32(uint32_t n, uint32_t previous) {
  return static_cast<uint32_t>(n - previous) < 0x80000000u;
}
bool event_equal(const wire::Event &a, const wire::Event &b) {
  return a.boot_id == b.boot_id && a.session_id == b.session_id &&
    a.event_id == b.event_id && a.request_id == b.request_id &&
    a.action_id == b.action_id && a.revision == b.revision &&
    a.stamp_ms == b.stamp_ms && a.event == b.event &&
    a.reason == b.reason && a.reserved == b.reserved;
}
void append_le(std::vector<uint8_t> &v, uint64_t n, unsigned count) {
  for (unsigned i=0; i<count; ++i) v.push_back(static_cast<uint8_t>(n >> (8*i)));
}
uint64_t get_le(const std::vector<uint8_t> &v, std::size_t off, unsigned count) {
  uint64_t n=0;
  for (unsigned i=0; i<count; ++i) n |= uint64_t(v[off+i]) << (8*i);
  return n;
}
}

struct Session::Impl {
  struct Tx {
    bool used{}, sent{}, attempted{};
    wire::Frame frame{};
    uint32_t id{};
    uint64_t created{}, last_attempt{}, reference_received{}, originating_handle{}, motion_epoch{};
    Status status{Status::Queued};
    uint8_t result{};
    uint32_t start_stamp{};
  };
  struct Ack { uint64_t boot{}; uint32_t session{}, event{}; uint16_t ref_seq{}; };
  struct Seen { bool present{}; wire::Event value{}; };
  template<class T> struct Stream {
    bool ordered{}, available{};
    uint16_t seq{};
    uint32_t stamp{};
    T sample{};
  };
  struct StopRecord {
    uint64_t boot{}, handle{};
    uint32_t session{}, request{}, start_stamp{};
    StopStatus status{StopStatus::None};
    bool sent{}, recovery_started{};
  };
  struct ControlRecord {
    bool used{}, sent{}, delivered{};
    ControlResult value{};
  };
  enum class Offer { None, Stop, Ack, Heartbeat, Close, Open, Goal, Lease, Device };
  struct Prepared {
    Offer kind{Offer::None};
    std::size_t index{};
    uint64_t token{};
    wire::Frame frame{};
  };

  Config cfg;
  std::array<Rule,8> rules{};
  std::array<uint32_t,3> request_floors{};
  bool config_valid{}, clock_set{}, have_link{}, have_link_order{}, have_boot{}, retired_full{};
  uint64_t clock_ms{}, boot{}, next_handle{}, owner{}, workflow{}, activated_at{}, last_heartbeat{};
  bool heartbeat_sent{}, lock{true}, link_blocked{true}, release_requested{}, goal_terminal{}, used_spray{};
  bool control_exhausted{}, exhaustion_stop_issued{}, input_exhausted{}, goal_event_done{}, notice_overflow{};
  bool control_overflow{}, recovery_pending{};
  bool reached_ack_sent{};
  uint64_t reached_boot{};
  uint32_t reached_session{}, reached_event_id{}, reached_stamp{};
  uint64_t input_epoch{1};
  uint32_t session{}, session_floor{}, accepted_highwater{}, control_id{}, spray_id{}, camera_id{}, last_action{};
  uint16_t link_seq{};
  wire::LinkState link{};
  uint64_t link_received{};
  Phase phase{Phase::NoLink};
  StopStatus stop_status{StopStatus::None};
  ReleaseStatus release_status{ReleaseStatus::None};
  uint32_t stop_id{};
  std::array<uint16_t,256> seq{};
  Tx opening{}, goal{}, accepted_goal{}, previous_accepted_goal{}, stopping{}, closing{}, heartbeat{}, lease{};
  std::array<ControlRecord,kControls> controls{};
  std::array<Tx,kDevices> devices{};
  std::array<Ack,kAcks> acks{};
  std::size_t ack_count{};
  std::array<EventNotice,kEvents> events{};
  std::size_t event_count{};
  std::array<Seen,kEventWindow> seen{};
  uint32_t max_event{};
  std::array<StopRecord,16> stop_records{};
  std::size_t stop_next{};
  std::array<uint32_t,16> known_sessions{};
  std::size_t known_count{}, known_next{};
  std::array<uint64_t,16> retired_boots{};
  std::size_t retired_count{};
  Prepared prepared{};
  uint64_t next_token{};
  Stream<OdomFeedback> odom{};
  Stream<ImuFeedback> imu{};
  Stream<ActionFeedback> action{};
  Stream<DeviceFeedback> spray_state{}, camera_state{};

  template<class T> bool advance_stream(Stream<T> &stream,uint16_t seq_in,uint32_t stamp_in) {
    if (stream.ordered) {
      if (!newer16(seq_in,stream.seq)) return false;
      if (!newer32(stamp_in,stream.stamp)) {
        // A new frame sequence carrying an old/same MCU sample is not a new
        // physical observation; don't retain a potentially healthier value.
        stream.available=false;
        return false;
      }
    }
    stream.ordered=true; stream.seq=seq_in; stream.stamp=stamp_in; return true;
  }
  void clear_samples() {
    odom.available=false; imu.available=false; action.available=false;
    spray_state.available=false; camera_state.available=false;
  }
  void reset_stream_order() {
    odom={}; imu={}; action={}; spray_state={}; camera_state={};
  }
  template<class T> bool read_stream(Stream<T> &stream,uint64_t now,uint64_t max_age,T &out) {
    if (!check_time(now) || !have_link || max_age>cfg.link_age_ms ||
        !stream.available || now-stream.sample.received_steady_ms>max_age) return false;
    out=stream.sample; return true;
  }

  explicit Impl(const Config &c, const std::array<Rule,8> &r,
      const std::array<uint32_t,3> &floors={}) : cfg(c), rules(r), request_floors(floors) {
    next_handle=c.handle_seed; session_floor=c.session_seed;
    config_valid = c.handle_seed!=0 && c.handle_limit>c.handle_seed &&
      c.session_limit>c.session_seed &&
      c.mcu.port != 0 && c.mcu.address != std::array<uint8_t,4>{} &&
      c.heartbeat_ms > 0 && c.heartbeat_ms <= 200 && c.link_age_ms > 0 &&
      c.link_age_ms <= 500 && c.reply_timeout_ms >= 100 &&
      c.reply_timeout_ms <= 10000 && c.stop_timeout_ms > 0 && c.stop_timeout_ms <= 30000;
  }
  bool advance(uint64_t now) {
    if (!config_valid) return false;
    if (clock_set && now < clock_ms) {
      invalidate();
      have_link=false; phase=Phase::Lost; return false;
    }
    clock_set=true; clock_ms=now; return true;
  }
  void retire_input() {
    reached_ack_sent=false; reached_boot=0; reached_session=0; reached_event_id=0; reached_stamp=0;
    if (input_epoch==std::numeric_limits<uint64_t>::max()) {
      input_exhausted=true; lock=true;
    } else ++input_epoch;
    lease.used=false; goal_terminal=true;
    if (goal.used && !terminal(goal.status)) { goal.status=Status::Invalidated; control_status(goal,goal.status); }
    if (prepared.kind==Offer::Goal || prepared.kind==Offer::Lease) prepared={};
  }
  ControlRecord *control_record(uint64_t b,uint32_t sid,uint32_t id) {
    for (auto &r:controls)
      if (r.used && r.value.boot_id==b && r.value.session_id==sid && r.value.request_id==id) return &r;
    return nullptr;
  }
  ControlRecord *control_record(const Tx &tx) {
    if (!tx.used || tx.frame.type!=wire::Type::Control || tx.frame.payload.size()<16) return nullptr;
    return control_record(get_le(tx.frame.payload,0,8),static_cast<uint32_t>(get_le(tx.frame.payload,8,4)),tx.id);
  }
  void control_status(const Tx &tx,Status status,StopStatus stop=StopStatus::None) {
    if (auto *r=control_record(tx)) {
      r->value.status=status;
      if (stop!=StopStatus::None) r->value.stop_status=stop;
      r->delivered=false;
    }
  }
  bool reserve_control(const Tx &tx,wire::ControlOperation op) {
    for (auto &r:controls) if (!r.used) {
      r={}; r.used=true;
      r.value.handle=owner; r.value.boot_id=boot; r.value.session_id=session;
      r.value.request_id=tx.id; r.value.operation=op; r.value.ref_seq=tx.frame.seq;
      r.value.status=Status::Queued;
      if (op==wire::ControlOperation::Stop) r.value.stop_status=StopStatus::Pending;
      return true;
    }
    // Never suppress the physical STOP request merely because evidence is full.
    control_overflow=true; lock=true;
    return false;
  }
  void remember_session(uint32_t s) {
    if (!s) return;
    for (std::size_t i=0;i<known_count;++i) if (known_sessions[i]==s) return;
    if (known_count<known_sessions.size()) known_sessions[known_count++]=s;
    else { known_sessions[known_next]=s; known_next=(known_next+1)%known_sessions.size(); }
  }
  bool session_known(uint32_t s) const {
    if (s && (s==session || s<=accepted_highwater)) return true;
    for (std::size_t i=0;i<known_count;++i) if (known_sessions[i]==s) return true;
    return false;
  }
  void invalidate() {
    retire_input();
    remember_session(session);
    clear_samples();
    for (auto &d:devices) if (d.used && !terminal(d.status)) d.status=Status::Invalidated;
    if (goal.used && !terminal(goal.status)) goal.status=Status::Invalidated;
    if (opening.used && !terminal(opening.status)) { opening.status=Status::Invalidated; control_status(opening,opening.status); }
    if (goal.used && goal.status==Status::Invalidated) control_status(goal,goal.status);
    if (stopping.used && (stop_status==StopStatus::Pending || stop_status==StopStatus::Accepted))
      control_status(stopping,Status::Invalidated,StopStatus::TimedOut);
    if (closing.used && !terminal(closing.status)) { closing.status=Status::Invalidated; control_status(closing,closing.status); }
    recovery_pending=false;
    goal_terminal=true; lock=true; link_blocked=true; owner=0; workflow=0; session=0;
    opening.used=false; heartbeat.used=false; lease.used=false;
    stopping.used=false; closing.used=false;
    prepared={};
    if (release_requested && release_status!=ReleaseStatus::Complete)
      release_status=ReleaseStatus::Unknown;
    if (stop_status==StopStatus::Pending || stop_status==StopStatus::Accepted)
      stop_status=StopStatus::TimedOut;
    phase=Phase::Lost;
  }
  void tick_internal(uint64_t now) {
    if (have_link && now-link_received > cfg.link_age_ms) {
      have_link=false;
      if (owner) invalidate(); else phase=Phase::Lost;
    }
    if (owner && (phase==Phase::Active || phase==Phase::Closing) &&
        now-(heartbeat_sent ? last_heartbeat : activated_at) >= kHeartbeatTimeoutMs) {
      invalidate();
    }
    if (opening.used && !terminal(opening.status) && now-opening.created >= cfg.reply_timeout_ms) {
      opening.status=Status::TimedOut; control_status(opening,opening.status); invalidate();
    }
    if (goal.used && !terminal(goal.status) && now-goal.created >= cfg.reply_timeout_ms) {
      goal.status=Status::TimedOut; control_status(goal,goal.status); goal_terminal=true; lock=true; lease.used=false;
      if (owner && phase==Phase::Active && stop_status!=StopStatus::Pending &&
          stop_status!=StopStatus::Accepted) (void)start_stop(now);
    }
    if (stopping.used && (stop_status==StopStatus::Pending || stop_status==StopStatus::Accepted) &&
        now-stopping.created >= cfg.stop_timeout_ms) {
      stop_status=StopStatus::TimedOut; stopping.status=Status::TimedOut;
      lock=true; if (release_requested) release_status=ReleaseStatus::Unknown;
      if (auto *r=find_stop(boot,session,stop_id)) r->status=stop_status;
      control_status(stopping,Status::TimedOut,stop_status);
    }
    if (closing.used && !terminal(closing.status) && now-closing.created >= cfg.reply_timeout_ms) {
      closing.status=Status::TimedOut; control_status(closing,closing.status); lock=true; release_status=ReleaseStatus::Unknown;
      phase=Phase::Active;
    }
    bool device_failed=false;
    for (auto &d:devices)
      if (d.used && !terminal(d.status) && now-d.created >= cfg.reply_timeout_ms) {
        d.status=Status::TimedOut; device_failed=true;
      }
    if (device_failed && owner && phase==Phase::Active) {
      lock=true; lease.used=false; goal_terminal=true;
      if (stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted) (void)start_stop(now);
    }
    if (lease.used && now-lease.reference_received>cfg.link_age_ms) {
      lease.used=false; lock=true; goal_terminal=true;
    }
    if (goal.used && !goal.sent && !terminal(goal.status) &&
        now-goal.reference_received>cfg.link_age_ms) {
      goal.status=Status::TimedOut; control_status(goal,goal.status); goal_terminal=true; lock=true;
      if (accepted_goal.used && owner && phase==Phase::Active &&
          stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted) (void)start_stop(now);
    }
  }
  bool check_time(uint64_t now) {
    if (!advance(now)) return false;
    tick_internal(now); return true;
  }
  uint16_t next_seq(wire::Type t) {
    auto &s=seq[static_cast<uint8_t>(t)]; s=static_cast<uint16_t>(s+1u); return s;
  }
  uint32_t next_request(wire::Type t, bool safety=false) {
    uint32_t *p = t==wire::Type::Control ? &control_id :
      t==wire::Type::Spray ? &spray_id : t==wire::Type::Camera ? &camera_id : nullptr;
    if (!p || *p==std::numeric_limits<uint32_t>::max()) return 0;
    if (t==wire::Type::Control && !safety && *p>=std::numeric_limits<uint32_t>::max()-2u) {
      lock=true; return 0;
    }
    return ++*p;
  }
  bool make_control(Tx &tx, wire::ControlOperation op, uint64_t now,
      uint32_t action=0,uint32_t revision=0,int32_t target=0,uint16_t valid=0,uint32_t ref=0) {
    const bool safety=op==wire::ControlOperation::Stop || op==wire::ControlOperation::Close;
    auto id=next_request(wire::Type::Control,safety); if (!id) return false;
    wire::Control c; c.boot_id=boot; c.session_id=session; c.request_id=id;
    c.operation=static_cast<uint8_t>(op); c.action_id=action; c.revision=revision;
    c.target=target; c.valid_ms=valid; c.mcu_time_ref_ms=ref;
    wire::Frame frame;
    if (wire::pack(c,next_seq(wire::Type::Control),frame)!=wire::Error::Ok) return false;
    tx={}; tx.used=true; tx.frame=std::move(frame); tx.id=id; tx.created=now;
    tx.start_stamp=have_link ? link.stamp_ms : 0;
    tx.reference_received=link_received;
    tx.originating_handle=owner;
    if (op!=wire::ControlOperation::Heartbeat && op!=wire::ControlOperation::Lease &&
        !reserve_control(tx,op) && op!=wire::ControlOperation::Stop) {
      tx.used=false; return false;
    }
    return true;
  }
  bool due(const Tx &tx,uint64_t now) const {
    return tx.used && !terminal(tx.status) &&
      (!tx.attempted || now-tx.last_attempt>=kRetryMs);
  }
  bool authorized(uint64_t wf,wire::Type t) const {
    for (const auto &r:rules) if (r.workflow==wf && r.type==t) return true;
    return false;
  }
  bool active(uint64_t h) const {
    return h && h==owner && phase==Phase::Active;
  }
  bool linked_session(uint64_t now) const {
    return have_link && now-link_received<=cfg.link_age_ms && link.boot_id==boot &&
      phase==Phase::Active && link.active_session==session &&
      (link.state==2 || link.state==3) && !(link.flags&0x10) && link.fault_class==0;
  }
  bool current_link(uint64_t now) const {
    // A moving chassis legitimately clears bit 0 (stopped). OPEN still
    // requires that bit, while active motion requires the two reference bits.
    return linked_session(now) && link.state==2 && (link.flags&6)==6 && !(link.flags&0x08);
  }
  StopRecord *find_stop(uint64_t b,uint32_t sid,uint32_t request) {
    for (auto &r:stop_records)
      if (request && r.boot==b && r.session==sid && r.request==request) return &r;
    return nullptr;
  }
  bool start_stop(uint64_t now) {
    if (stop_status==StopStatus::Pending || stop_status==StopStatus::Accepted) return false;
    lock=true; retire_input();
    if (!make_control(stopping,wire::ControlOperation::Stop,now)) return false;
    for (auto &r:stop_records)
      if (r.boot==boot && r.session==session &&
          (r.status==StopStatus::TimedOut || r.status==StopStatus::Unconfirmed))
        r.recovery_started=true;
    recovery_pending=false;
    stop_id=stopping.id; stop_status=StopStatus::Pending; lock=true;
    lease.used=false; heartbeat.used=false;
    if (goal.used && !terminal(goal.status)) goal.status=Status::Invalidated;
    goal_terminal=true;
    stop_records[stop_next]={boot,owner,session,stop_id,stopping.start_stamp,StopStatus::Pending,false,false};
    stop_next=(stop_next+1)%stop_records.size();
    if (prepared.kind!=Offer::None) prepared={};
    return true;
  }
  void try_recovery(uint64_t now) {
    if (recovery_pending && owner && phase==Phase::Active && linked_session(now) &&
        stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted && start_stop(now)) {
      if (release_requested) release_status=ReleaseStatus::Stopping;
    }
  }
  void fail_exhaustion(uint64_t now,bool control) {
    lock=true; lease.used=false; goal_terminal=true;
    if (control) {
      control_exhausted=true;
      if (exhaustion_stop_issued) return;
      exhaustion_stop_issued=true;
    }
    if (owner && phase==Phase::Active &&
        stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted)
      (void)start_stop(now);
  }
  void enqueue_ack(const wire::Event &e,uint16_t ref_seq) {
    for (std::size_t i=0;i<ack_count;++i) {
      if (acks[i].boot==e.boot_id && acks[i].session==e.session_id && acks[i].event==e.event_id) {
        acks[i].ref_seq=ref_seq; return;
      }
    }
    if (ack_count==kAcks) {
      for (std::size_t i=1;i<ack_count;++i) acks[i-1]=acks[i];
      --ack_count;
    }
    acks[ack_count++]={e.boot_id,e.session_id,e.event_id,ref_seq};
  }
  int classify_event(const wire::Event &e) const {
    // 1=new; 0=verified duplicate; 2=outside the bounded window; -1=conflict.
    if (max_event && e.event_id<=max_event && max_event-e.event_id>=kEventWindow) return 2;
    const auto index=static_cast<std::size_t>(e.event_id%kEventWindow);
    if (seen[index].present && seen[index].value.event_id==e.event_id)
      return event_equal(seen[index].value,e) ? 0 : -1;
    return 1;
  }
  bool push_notice(const wire::Event &e,uint64_t now,uint64_t event_epoch,bool retired,bool uncertain,
                   const char *stop_match_rejection) {
    if (event_count==events.size()) {
      notice_overflow=true; retire_input(); lock=true;
      // No seen-window advance or ACK: MCU may retry when the owner drains.
      if (owner && phase==Phase::Active && stop_status!=StopStatus::Pending &&
          stop_status!=StopStatus::Accepted) (void)start_stop(now);
      return false;
    }
    events[event_count++]={e,now,event_epoch,retired,uncertain,stop_match_rejection};
    return true;
  }
  bool handle_event(const wire::Frame &frame,uint64_t now) {
    wire::Event e;
    if (wire::unpack(frame,e)!=wire::Error::Ok || !have_boot || e.boot_id!=boot ||
        !session_known(e.session_id)) return false;
    const int classification=classify_event(e);
    if (classification<0) { lock=true; retire_input(); return false; }
    if (classification==0) { enqueue_ack(e,frame.seq); return true; }
    const bool current=owner && e.session_id==session;
    auto matches_goal=[&](const Tx &candidate) {
      if (!candidate.used || !candidate.sent || e.request_id!=candidate.id ||
          !not_before32(e.stamp_ms,candidate.start_stamp)) return false;
      wire::Control c;
      return wire::unpack(candidate.frame,c)==wire::Error::Ok &&
        e.boot_id==c.boot_id && e.session_id==c.session_id &&
        e.action_id==c.action_id && e.revision==c.revision;
    };
    const Tx *matched_goal=nullptr;
    if (e.event<=4) {
      if (matches_goal(goal)) matched_goal=&goal;
      else if (matches_goal(accepted_goal)) matched_goal=&accepted_goal;
      else if (matches_goal(previous_accepted_goal)) matched_goal=&previous_accepted_goal;
    }
    wire::Control live_goal;
    const bool same_input_action=matched_goal && goal.used &&
      wire::unpack(goal.frame,live_goal)==wire::Error::Ok &&
      live_goal.boot_id==e.boot_id && live_goal.session_id==e.session_id &&
      live_goal.action_id==e.action_id && goal.motion_epoch==input_epoch &&
      matched_goal->motion_epoch==input_epoch;
    StopRecord *record=e.event>4 ? find_stop(e.boot_id,e.session_id,e.request_id) : nullptr;
    const bool matched_stop=record && record->sent && e.request_id==stop_id &&
      not_before32(e.stamp_ms,record->start_stamp) &&
      (record->status==StopStatus::Pending || record->status==StopStatus::Accepted);
    // Too old to distinguish a first observation from a replay: expose it as
    // uncertain historical evidence, never use it to advance a transaction.
    const bool uncertain=classification==2;
    const bool retired=!current || uncertain || (e.event<=4 ? (goal_terminal || !same_input_action) : !matched_stop);
    const uint64_t event_epoch=e.event<=4 ? (matched_goal ? matched_goal->motion_epoch : 0) : input_epoch;
    const char *stop_match_rejection=nullptr;
    if (e.event>4 && retired) {
      if (!current) stop_match_rejection="different_session";
      else if (uncertain) stop_match_rejection="outside_event_dedup_window";
      else if (!record) stop_match_rejection="unknown_stop_request";
      else if (!record->sent) stop_match_rejection="stop_not_sent";
      else if (e.request_id!=stop_id) stop_match_rejection="different_request_id";
      else if (!not_before32(e.stamp_ms,record->start_stamp))
        stop_match_rejection="mcu_stamp_before_stop_reference";
      else stop_match_rejection="stop_transaction_not_pending";
    }
    if (!push_notice(e,now,event_epoch,retired,uncertain,stop_match_rejection)) return false;
    if (!uncertain) {
      if (e.event_id>max_event) max_event=e.event_id;
      seen[static_cast<std::size_t>(e.event_id%kEventWindow)]={true,e};
    }
    enqueue_ack(e,frame.seq);
    if (!current || uncertain) return true;
    if (e.event<=4) {
      // Historical events must not terminate a newer action, even when the
      // old transaction is retained for matching and acknowledgement.
      if (retired) return true;
      if (goal_event_done) return true;
      const bool was_retired=goal_terminal;
      const bool competing_revision=goal.used && goal.id!=e.request_id;
      goal_event_done=true; goal_terminal=true; lease.used=false;
      if (!was_retired && goal.id==e.request_id) {
        goal.status=Status::Accepted; control_status(goal,goal.status);
      }
      if (prepared.kind==Offer::Goal || prepared.kind==Offer::Lease) prepared={};
      if (!was_retired) {
        const bool natural_reached=e.event==1 && !competing_revision &&
          !lock && !link_blocked && !input_exhausted && !notice_overflow && !control_overflow;
        if (natural_reached) {
          reached_boot=e.boot_id; reached_session=e.session_id;
          reached_event_id=e.event_id; reached_stamp=e.stamp_ms; reached_ack_sent=false;
        } else retire_input();
        if (goal.used && goal.status==Status::Invalidated) control_status(goal,goal.status);
        if (e.event!=1 || competing_revision) lock=true;
        if (competing_revision && owner && phase==Phase::Active &&
            stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted) (void)start_stop(now);
      }
      return true;
    }
    if (!record || !record->sent || !not_before32(e.stamp_ms,record->start_stamp)) return true;
    if (e.request_id==stop_id &&
        (record->status==StopStatus::Pending || record->status==StopStatus::Accepted)) {
      record->status=e.event==5 ? StopStatus::Stopped : StopStatus::Unconfirmed;
      stop_status=record->status; stopping.status=Status::Accepted;
      control_status(stopping,Status::Accepted,stop_status);
      if (e.event==5) {
        if (release_requested) {
          if (make_control(closing,wire::ControlOperation::Close,now)) {
            phase=Phase::Closing; release_status=ReleaseStatus::Closing;
          } else release_status=ReleaseStatus::Unknown;
        } else lock=control_exhausted || input_exhausted || notice_overflow || control_overflow;
      } else {
        lock=true; if (release_requested) release_status=ReleaseStatus::Unknown;
      }
      return true;
    }
    if (e.event==5 && (record->status==StopStatus::TimedOut || record->status==StopStatus::Unconfirmed) &&
        !record->recovery_started) {
      recovery_pending=true;
      try_recovery(now);
    }
    return true;
  }
  bool handle_response(const wire::Frame &frame,uint64_t now) {
    wire::Response r;
    if (wire::unpack(frame,wire::Direction::McuToHost,r)!=wire::Error::Ok) return false;
    const auto response_status=r.result==0 ? Status::Accepted : r.result<=11 ? Status::Rejected : Status::UnknownResult;
    if (r.ref_type==static_cast<uint8_t>(wire::Type::Control)) {
      auto *record=control_record(r.boot_id,r.session_id,r.reply_id);
      if (!record || !record->sent || record->value.ref_seq!=r.ref_seq ||
          static_cast<uint8_t>(record->value.operation)!=r.ref_op || record->value.response_received) return false;
      record->value.response_received=true; record->value.result=r.result;
      record->value.response_status=response_status; record->delivered=false;
      // A late response is evidence only. It cannot restore a lost session or
      // replace the independently established STOP/GOAL terminal fact.
      if (!owner || r.boot_id!=boot || r.session_id!=session || record->value.handle!=owner) return true;
      const auto op=record->value.operation;
      Tx *tx=nullptr;
      if (opening.used && opening.id==r.reply_id) tx=&opening;
      else if (goal.used && goal.id==r.reply_id) tx=&goal;
      else if (stopping.used && stopping.id==r.reply_id) tx=&stopping;
      else if (closing.used && closing.id==r.reply_id) tx=&closing;
      if (!tx || !tx->sent || terminal(tx->status) ||
          ((op==wire::ControlOperation::DriveGoal || op==wire::ControlOperation::TurnGoal) && goal_terminal)) return true;
      tx->result=r.result; tx->status=response_status; record->value.status=response_status;
      if (op==wire::ControlOperation::Open) {
        if (r.result==0) {
          phase=Phase::Active; activated_at=now; heartbeat_sent=false; lock=false;
          accepted_highwater=std::max(accepted_highwater,session);
          stop_status=StopStatus::None;
        } else {
          remember_session(session); owner=0; workflow=0; session=0; opening.used=false; lock=true;
          phase=have_link && link.active_session==0 ? Phase::Ready : Phase::Lost;
        }
      } else if (op==wire::ControlOperation::DriveGoal || op==wire::ControlOperation::TurnGoal) {
        if (r.result==0) { previous_accepted_goal=accepted_goal; accepted_goal=*tx; }
        else {
          goal_terminal=true; lease.used=false; lock=true;
          if (stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted) (void)start_stop(now);
        }
      } else if (op==wire::ControlOperation::Stop) {
        if (r.result==0) {
          stop_status=StopStatus::Accepted; record->value.stop_status=stop_status;
          if (auto *st=find_stop(boot,session,stop_id)) st->status=stop_status;
          tx->status=Status::Sent;  // separate STOPPED remains required
        } else {
          stop_status=StopStatus::Rejected; record->value.stop_status=stop_status; lock=true;
          if (auto *st=find_stop(boot,session,stop_id)) st->status=stop_status;
          if (release_requested) release_status=ReleaseStatus::Unknown;
        }
      } else if (op==wire::ControlOperation::Close) {
        if (r.result==0) {
          remember_session(session); clear_samples();
          for (auto &d:devices) if (d.used && !terminal(d.status)) d.status=Status::Invalidated;
          owner=0; workflow=0; session=0; heartbeat.used=false; lease.used=false; lock=true;
          phase=Phase::Lost; release_status=ReleaseStatus::Complete; release_requested=false;
        } else {
          lock=true; phase=Phase::Active; release_status=ReleaseStatus::Unknown;
        }
      }
      if (r.result==static_cast<uint8_t>(wire::ResponseResult::McuFault)) invalidate();
      return true;
    }
    if (!owner || r.boot_id!=boot || r.session_id!=session) return false;
    for (auto &d:devices) {
      if (!d.used || !d.sent || terminal(d.status) || d.id!=r.reply_id ||
          static_cast<uint8_t>(d.frame.type)!=r.ref_type || d.frame.seq!=r.ref_seq || r.ref_op!=0) continue;
      d.result=r.result; d.status=response_status;
      if (r.result==static_cast<uint8_t>(wire::ResponseResult::McuFault)) invalidate();
      else if (r.result!=0) {
        lock=true; lease.used=false; goal_terminal=true;
        if (owner && phase==Phase::Active && stop_status!=StopStatus::Pending &&
            stop_status!=StopStatus::Accepted) (void)start_stop(now);
      }
      return true;
    }
    return false;
  }
  bool accept_link(const wire::Frame &frame,uint64_t now) {
    wire::LinkState value;
    if (wire::unpack(frame,value)!=wire::Error::Ok ||
        value.active_session>value.session_highwater ||
        (value.state==1 && value.active_session!=0) ||
        (value.state==2 && value.active_session==0)) return false;
    if (have_boot && value.boot_id!=boot) {
      for (std::size_t i=0;i<retired_count;++i) if (retired_boots[i]==value.boot_id) return false;
      if (retired_count==retired_boots.size()) {
        retired_full=true; invalidate(); have_link=false; return false;
      }
      retired_boots[retired_count++]=boot;
      invalidate(); have_link=false; have_link_order=false; accepted_highwater=0;
      known_count=0; known_next=0; max_event=0; seen={}; ack_count=0; stop_records={};
      seq={}; reset_stream_order(); control_id=spray_id=camera_id=0; stop_status=StopStatus::None;
    }
    if (retired_full) return false;
    if (have_boot && value.boot_id==boot && have_link_order) {
      if (!newer16(frame.seq,link_seq) || !newer32(value.stamp_ms,link.stamp_ms)) return false;
      if (value.session_highwater<link.session_highwater) {
        invalidate(); have_link=false; return false;
      }
    }
    boot=value.boot_id; have_boot=true; link=value; link_seq=frame.seq;
    link_received=now; have_link=true; have_link_order=true;
    bool was_blocked=link_blocked;
    link_blocked=(value.state==3 || (value.flags&0x08) || (value.flags&6)!=6);
    const bool revoke_sent_goal=owner && phase==Phase::Active && !was_blocked && link_blocked &&
      !goal_terminal && ((goal.used && goal.sent) || (accepted_goal.used && accepted_goal.sent));
    if (owner && !was_blocked && link_blocked) retire_input();
    accepted_highwater=std::max(accepted_highwater,value.session_highwater);
    session_floor=std::max(session_floor,value.session_highwater);
    if ((value.flags&0x10) || value.fault_class!=0) {
      if (owner) invalidate();
      phase=Phase::Lost; return true;
    }
    if (owner && phase==Phase::Opening) {
      if (value.active_session!=0 && value.active_session!=session) invalidate();
    } else if (owner && (phase==Phase::Active || phase==Phase::Closing)) {
      // A CLOSE may have taken effect before its RESPONSE arrives.
      if ((phase==Phase::Active && (value.active_session!=session ||
           (value.state!=2 && value.state!=3))) ||
          (phase==Phase::Closing && value.active_session!=0 && value.active_session!=session)) invalidate();
      if (link_blocked) {
        goal_terminal=true; lease.used=false;
        if (goal.used && !terminal(goal.status)) goal.status=Status::Invalidated;
        if (prepared.kind==Offer::Goal || prepared.kind==Offer::Lease) prepared={};
        if (revoke_sent_goal && owner && phase==Phase::Active &&
            stop_status!=StopStatus::Pending && stop_status!=StopStatus::Accepted)
          (void)start_stop(now);
      }
    } else if (value.state==1 && value.active_session==0 && (value.flags&7)==7 && !(value.flags&8)) {
      phase=Phase::Ready;
    } else {
      phase=Phase::Lost;
    }
    try_recovery(now);
    return true;
  }
  bool handle_device_state(const wire::Frame &frame,uint64_t now) {
    if (!have_boot || !have_link || now-link_received>cfg.link_age_ms) return false;
    const auto &v=frame.payload;
    if (v.size()!=32) return false;
    const auto frame_boot=get_le(v,0,8);
    const auto stamp=static_cast<uint32_t>(get_le(v,8,4));
    const auto frame_session=static_cast<uint32_t>(get_le(v,12,4));
    const auto request=static_cast<uint32_t>(get_le(v,16,4));
    if (frame_boot!=boot || ((frame_session==0)!=(request==0)) ||
        (frame_session && (!owner || frame_session!=session))) return false;
    Stream<DeviceFeedback> *stream=nullptr;
    bool spray_fault=false;
    if (frame.type==wire::Type::Spray) {
      spray::State state;
      if (spray::unpack_state(frame,state)!=wire::Error::Ok) return false;
      spray_fault=used_spray && state.fault==1;
      stream=&spray_state;
    } else if (frame.type==wire::Type::Camera) {
      if (v[26]>2 || v[27]>2 || v[28]>3 || (v[29]&0xf8) || v[30] || v[31]) return false;
      stream=&camera_state;
    } else return false;
    if (!advance_stream(*stream,frame.seq,stamp)) return false;
    DeviceFeedback sample; sample.type=frame.type;
    std::copy(v.begin(),v.end(),sample.payload.begin());
    sample.frame_seq=frame.seq; sample.mcu_stamp_ms=stamp; sample.received_steady_ms=now;
    stream->sample=sample; stream->available=true;
    if (spray_fault) invalidate();
    return true;  // A state snapshot never completes a device request.
  }
  bool handle_telemetry(const wire::Frame &frame,uint64_t now) {
    if (!have_boot || !have_link || now-link_received>cfg.link_age_ms) return false;
    if (frame.type==wire::Type::Odom) {
      wire::Odom value;
      if (wire::unpack(frame,value)!=wire::Error::Ok || value.boot_id!=boot) return false;
      if (odom.ordered && !newer16(frame.seq,odom.seq)) return false;
      if (owner && phase==Phase::Active && (value.valid_flags&3)!=3) { invalidate(); return true; }
      const bool epoch_changed=odom.ordered && odom.sample.value.continuity_epoch!=value.continuity_epoch;
      if (!advance_stream(odom,frame.seq,value.sample_ms)) return false;
      if (owner && phase==Phase::Active && epoch_changed) { invalidate(); return true; }
      odom.sample={value,frame.seq,now}; odom.available=true; return true;
    }
    if (frame.type==wire::Type::Imu) {
      wire::Imu value;
      if (wire::unpack(frame,value)!=wire::Error::Ok || value.boot_id!=boot) return false;
      if (imu.ordered && !newer16(frame.seq,imu.seq)) return false;
      if (owner && phase==Phase::Active && ((value.flags&0x4a)!=0x4a || (value.flags&0x20))) {
        invalidate(); return true;
      }
      const bool epoch_changed=imu.ordered && imu.sample.value.reference_epoch!=value.reference_epoch;
      if (!advance_stream(imu,frame.seq,value.state_ms)) return false;
      if (owner && phase==Phase::Active && epoch_changed) { invalidate(); return true; }
      imu.sample={value,frame.seq,now}; imu.available=true; return true;
    }
    if (frame.type==wire::Type::ActionState) {
      wire::ActionState value;
      if (wire::unpack(frame,value)!=wire::Error::Ok || value.boot_id!=boot ||
          !owner || value.session_id!=session ||
          (phase!=Phase::Active && phase!=Phase::Closing) ||
          !advance_stream(action,frame.seq,value.state_ms)) return false;
      if ((value.phase_flags&7)==4) { if (!lock) retire_input(); lock=true; }
      action.sample={value,frame.seq,now,owner}; action.available=true; return true;
    }
    return false;
  }
  bool make_offer(Offer kind,Tx &tx,std::size_t index,Outbound &out) {
    if (next_token==std::numeric_limits<uint64_t>::max()) { invalidate(); return false; }
    std::vector<uint8_t> data;
    if (wire::encode_envelope(tx.frame,wire::Direction::HostToMcu,data)!=wire::Error::Ok) return false;
    prepared={kind,index,++next_token,tx.frame};
    out={prepared.token,tx.frame.type,tx.id,tx.frame.seq,std::move(data)};
    return true;
  }
  bool make_ack_offer(Outbound &out) {
    wire::Response r; r.boot_id=acks[0].boot; r.session_id=acks[0].session;
    r.reply_id=acks[0].event; r.ref_seq=acks[0].ref_seq; r.ref_type=0x22;
    wire::Frame frame;
    if (wire::pack(r,next_seq(wire::Type::Response),wire::Direction::HostToMcu,frame)!=wire::Error::Ok)
      return false;
    Tx tx; tx.used=true; tx.frame=std::move(frame); tx.id=r.reply_id;
    return make_offer(Offer::Ack,tx,0,out);
  }
};

static std::array<Rule,8> production_rules(const Config &c) {
  std::array<Rule,8> rules{};
  for (std::size_t i=0;i<rules.size();++i)
    if (c.camera_workflows[i]) rules[i]={c.camera_workflows[i],wire::Type::Camera};
  return rules;
}
Session::Session(const Config &c) : impl_(new Impl(c,production_rules(c))) {}
#ifdef WASHBOT_P6_SESSION_TEST_HOOKS
Session::Session(const Config &c,const std::array<Rule,8> &r) : impl_(new Impl(c,r)) {}
Session::Session(const Config &c,const std::array<Rule,8> &r,const std::array<uint32_t,3> &floors)
  : impl_(new Impl(c,r,floors)) {}
#endif
Session::~Session() = default;
Session::Session(Session &&) noexcept = default;
Session &Session::operator=(Session &&) noexcept = default;

AcquireResult Session::acquire(uint64_t wf,uint64_t now) {
  auto &x=*impl_;
  if (!x.check_time(now) || !wf) return {Submit::Invalid,0};
  if (x.owner) return {Submit::Busy,0};
  if (x.phase!=Phase::Ready || !x.have_link || x.link.active_session ||
      x.link.state!=1 || (x.link.flags&7)!=7 || (x.link.flags&0x18) || x.link.fault_class)
    return {Submit::NotReady,0};
  if (x.input_exhausted || x.session_floor>=x.cfg.session_limit ||
      x.next_handle>=x.cfg.handle_limit) return {Submit::Exhausted,0};
  x.session=++x.session_floor; x.owner=++x.next_handle; x.workflow=wf;
  x.control_id=x.request_floors[0]; x.spray_id=x.request_floors[1]; x.camera_id=x.request_floors[2];
  x.last_action=0; x.used_spray=false; x.control_exhausted=false; x.exhaustion_stop_issued=false; x.goal_event_done=false;
  x.release_requested=false; x.release_status=ReleaseStatus::None;
  x.stop_status=StopStatus::None; x.stop_id=0; x.lock=true; x.goal_terminal=false;
  x.goal={}; x.accepted_goal={}; x.previous_accepted_goal={}; x.stopping={}; x.closing={}; x.heartbeat={}; x.lease={};
  if (!x.make_control(x.opening,wire::ControlOperation::Open,now)) {
    x.invalidate(); return {Submit::Exhausted,0};
  }
  x.phase=Phase::Opening;
  return {Submit::Ok,x.owner};
}
Submit Session::submit_goal(uint64_t h,wire::ControlOperation op,uint32_t action,
    uint32_t revision,int32_t target,uint16_t valid,uint64_t input_epoch,uint64_t now,uint32_t &id) {
  auto &x=*impl_; if (!x.check_time(now)) return Submit::Invalid;
  if (!x.active(h) || x.lock || x.input_exhausted || x.notice_overflow || x.control_overflow || input_epoch!=x.input_epoch ||
      !x.current_link(now)) return Submit::NotReady;
  if ((op!=wire::ControlOperation::DriveGoal && op!=wire::ControlOperation::TurnGoal) ||
      !action || !revision || !target || valid<50 || valid>300) return Submit::Invalid;
  if (action>x.last_action) {
    // Starting a new action requires current stopped evidence; active
    // revisions and LEASE do not, because the chassis may be moving.
    if (!(x.link.flags&1)) return Submit::NotReady;
    // Equal MCU millisecond stamps do not prove the LINK was generated
    // after REACHED, regardless of packet arrival order. Require a strictly
    // newer same-boot stamp using the wrap-aware half-range comparison.
    if (x.reached_event_id && (!x.reached_ack_sent || !newer32(x.link.stamp_ms,x.reached_stamp)))
      return Submit::NotReady;
    if (x.reached_event_id && x.goal.used && x.goal.motion_epoch==input_epoch) {
      wire::Control previous;
      if (wire::unpack(x.goal.frame,previous)!=wire::Error::Ok ||
          previous.operation!=static_cast<uint8_t>(op) || ((previous.target<0)!=(target<0)))
        return Submit::Invalid;
    }
  }
  if (action<x.last_action || (action>x.last_action && revision!=1) ||
      (action==x.last_action && (x.goal_terminal || !x.goal.used))) return Submit::Invalid;
  if (x.goal.used && !x.goal_terminal) {
    if (!terminal(x.goal.status)) return Submit::Busy;
    wire::Control previous; if (wire::unpack(x.goal.frame,previous)!=wire::Error::Ok ||
        previous.action_id!=action || revision<=previous.revision ||
        previous.operation!=static_cast<uint8_t>(op) ||
        ((previous.target<0)!=(target<0))) return Submit::Invalid;
  }
  if (!x.make_control(x.goal,op,now,action,revision,target,valid,x.link.stamp_ms)) {
    x.fail_exhaustion(now,true); return Submit::Exhausted;
  }
  x.goal.motion_epoch=input_epoch;
  x.reached_boot=0; x.reached_session=0; x.reached_event_id=0; x.reached_stamp=0; x.reached_ack_sent=false;
  x.goal_terminal=false; x.goal_event_done=false; x.last_action=action; id=x.goal.id; return Submit::Ok;
}
Submit Session::submit_lease(uint64_t h,uint32_t action,uint16_t valid,uint64_t input_epoch,uint64_t now,uint32_t &id) {
  auto &x=*impl_; if (!x.check_time(now)) return Submit::Invalid;
  if (!x.active(h) || x.lock || x.input_exhausted || x.notice_overflow || x.control_overflow || input_epoch!=x.input_epoch ||
      !x.current_link(now) || x.goal_terminal) return Submit::NotReady;
  if (!action || valid<50 || valid>300) return Submit::Invalid;
  wire::Control current;
  if (!x.goal.used || x.goal.originating_handle!=h || x.goal.motion_epoch!=input_epoch ||
      wire::unpack(x.goal.frame,current)!=wire::Error::Ok || current.boot_id!=x.boot ||
      current.session_id!=x.session || current.action_id!=x.last_action ||
      x.goal.status==Status::Rejected || x.goal.status==Status::UnknownResult ||
      x.goal.status==Status::TimedOut || x.goal.status==Status::Invalidated) return Submit::NotReady;
  // The submitted action must be the current one, never a retained terminal
  // action. A sent first GOAL may be leased before its response; an unsent
  // revision may instead use a previously accepted goal of the same action.
  if (action!=current.action_id) return Submit::Invalid;
  bool leaseable=x.goal.sent;
  if (!leaseable && x.accepted_goal.used && x.accepted_goal.sent &&
      x.accepted_goal.status==Status::Accepted && x.accepted_goal.originating_handle==h &&
      x.accepted_goal.motion_epoch==input_epoch) {
    wire::Control accepted;
    leaseable=wire::unpack(x.accepted_goal.frame,accepted)==wire::Error::Ok &&
      accepted.boot_id==current.boot_id && accepted.session_id==current.session_id &&
      accepted.action_id==current.action_id && accepted.operation==current.operation &&
      ((accepted.target<0)==(current.target<0));
  }
  if (!leaseable) return Submit::NotReady;
  if (x.lease.used) return Submit::Busy;
  if (!x.make_control(x.lease,wire::ControlOperation::Lease,now,action,0,0,valid,x.link.stamp_ms)) {
    x.fail_exhaustion(now,true); return Submit::Exhausted;
  }
  id=x.lease.id; return Submit::Ok;
}
Submit Session::stop(uint64_t h,uint64_t now,uint32_t &id) {
  auto &x=*impl_; if (!x.check_time(now)) return Submit::Invalid;
  if (!x.active(h)) return Submit::NotReady;
  if (x.stop_status==StopStatus::Pending || x.stop_status==StopStatus::Accepted) return Submit::Busy;
  if (!x.start_stop(now)) return Submit::Exhausted;
  id=x.stop_id; return Submit::Ok;
}
Submit Session::release(uint64_t h,uint64_t now) {
  auto &x=*impl_; if (!x.check_time(now)) return Submit::Invalid;
  if (!x.active(h)) return Submit::NotReady;
  if (x.release_requested) return Submit::Busy;
  x.release_requested=true; x.release_status=ReleaseStatus::Stopping;
  if (x.stop_status==StopStatus::Pending || x.stop_status==StopStatus::Accepted) return Submit::Ok;
  if (!x.start_stop(now)) { x.release_status=ReleaseStatus::Unknown; return Submit::Exhausted; }
  return Submit::Ok;
}
Submit Session::submit_device(uint64_t h,wire::Type type,const std::vector<uint8_t> &body,
    uint64_t now,uint32_t &id) {
  auto &x=*impl_; if (!x.check_time(now)) return Submit::Invalid;
  if (!x.active(h) || !x.current_link(now) || x.release_requested) return Submit::NotReady;
  if (type!=wire::Type::Spray && type!=wire::Type::Camera) return Submit::Invalid;
  if (!x.authorized(x.workflow,type)) return Submit::Unauthorized;
  if (type==wire::Type::Spray) {
    if (body.size()!=8) return Submit::Invalid;
    std::array<uint8_t,8> raw{}; std::copy(body.begin(),body.end(),raw.begin());
    spray::CommandBody decoded;
    if (spray::decode_body(raw,decoded)!=wire::Error::Ok) return Submit::Invalid;
  } else if (body.size()!=4 || (body[0]!=1 && body[0]!=2) || body[1] || body[2] || body[3]) {
    return Submit::Invalid;
  }
  auto it=std::find_if(x.devices.begin(),x.devices.end(),[](const Impl::Tx &d){return !d.used;});
  if (it==x.devices.end()) return Submit::Busy;
  uint32_t request=x.next_request(type);
  if (!request) { x.fail_exhaustion(now,false); return Submit::Exhausted; }
  wire::Frame frame; frame.type=type; frame.seq=x.next_seq(type);
  append_le(frame.payload,x.boot,8); append_le(frame.payload,x.session,4); append_le(frame.payload,request,4);
  frame.payload.insert(frame.payload.end(),body.begin(),body.end());
  *it={}; it->used=true; it->frame=std::move(frame); it->id=request; it->created=now;
  it->originating_handle=h;
  if (type==wire::Type::Spray) x.used_spray=true;
  id=request; return Submit::Ok;
}
bool Session::receive(const Endpoint &source,const uint8_t *data,std::size_t size,uint64_t now) {
  auto &x=*impl_; if (!x.check_time(now) || !(source==x.cfg.mcu) || !data ||
      size>wire::kMaxDatagramBytes) return false;
  wire::Frame frame;
  if (wire::decode_envelope(data,size,wire::Direction::McuToHost,frame)!=wire::Error::Ok) return false;
  if (frame.type==wire::Type::Spray || frame.type==wire::Type::Camera)
    return x.handle_device_state(frame,now);
  if (wire::validate_payload(frame,wire::Direction::McuToHost)!=wire::Error::Ok) return false;
  if (frame.type==wire::Type::LinkState) return x.accept_link(frame,now);
  if (frame.type==wire::Type::Response) return x.handle_response(frame,now);
  if (frame.type==wire::Type::Event) return x.handle_event(frame,now);
  return x.handle_telemetry(frame,now);
}
bool Session::poll_outbound(uint64_t now,Outbound &out) {
  auto &x=*impl_; if (!x.check_time(now) || x.prepared.kind!=Impl::Offer::None) return false;
  if (x.due(x.stopping,now) && (x.stop_status==StopStatus::Pending || x.stop_status==StopStatus::Accepted))
    return x.make_offer(Impl::Offer::Stop,x.stopping,0,out);
  if (x.owner && (x.phase==Phase::Active || x.phase==Phase::Closing)) {
    if (!x.heartbeat.used && (!x.heartbeat_sent || now-x.last_heartbeat>=x.cfg.heartbeat_ms) &&
        !x.make_control(x.heartbeat,wire::ControlOperation::Heartbeat,now)) {
      x.fail_exhaustion(now,true);
      if (x.due(x.stopping,now) &&
          (x.stop_status==StopStatus::Pending || x.stop_status==StopStatus::Accepted))
        return x.make_offer(Impl::Offer::Stop,x.stopping,0,out);
    }
    if (x.due(x.heartbeat,now)) return x.make_offer(Impl::Offer::Heartbeat,x.heartbeat,0,out);
  }
  if (x.ack_count) return x.make_ack_offer(out);
  if (x.due(x.closing,now)) return x.make_offer(Impl::Offer::Close,x.closing,0,out);
  if (x.due(x.opening,now)) return x.make_offer(Impl::Offer::Open,x.opening,0,out);
  if (x.due(x.goal,now) && !x.goal_terminal && !x.lock)
    return x.make_offer(Impl::Offer::Goal,x.goal,0,out);
  if (x.due(x.lease,now) && !x.lock && x.current_link(now))
    return x.make_offer(Impl::Offer::Lease,x.lease,0,out);
  if (x.phase==Phase::Active && !x.release_requested &&
      x.stop_status!=StopStatus::Pending && x.stop_status!=StopStatus::Accepted) {
    for (std::size_t i=0;i<x.devices.size();++i)
      if (x.due(x.devices[i],now)) return x.make_offer(Impl::Offer::Device,x.devices[i],i,out);
  }
  return false;
}
bool Session::report_sent(uint64_t token,bool success,uint64_t now) {
  auto &x=*impl_; if (!x.check_time(now) || !token || x.prepared.token!=token) return false;
  auto offer=x.prepared; x.prepared={};
  if (offer.kind==Impl::Offer::Ack) {
    if (success && x.ack_count) {
      if (x.acks[0].boot==x.reached_boot && x.acks[0].session==x.reached_session &&
          x.acks[0].event==x.reached_event_id) x.reached_ack_sent=true;
      for (std::size_t i=1;i<x.ack_count;++i) x.acks[i-1]=x.acks[i];
      --x.ack_count;
    }
    return true;
  }
  Impl::Tx *tx=nullptr;
  switch (offer.kind) {
    case Impl::Offer::Stop: tx=&x.stopping; break;
    case Impl::Offer::Heartbeat: tx=&x.heartbeat; break;
    case Impl::Offer::Close: tx=&x.closing; break;
    case Impl::Offer::Open: tx=&x.opening; break;
    case Impl::Offer::Goal: tx=&x.goal; break;
    case Impl::Offer::Lease: tx=&x.lease; break;
    case Impl::Offer::Device: tx=&x.devices[offer.index]; break;
    default: return false;
  }
  if (!tx->used || tx->frame.seq!=offer.frame.seq || tx->frame.payload!=offer.frame.payload) return false;
  tx->last_attempt=now; tx->attempted=true;
  if (success) {
    tx->sent=true; tx->status=Status::Sent;
    if (auto *record=x.control_record(*tx)) { record->sent=true; record->value.status=Status::Sent; }
    if (offer.kind==Impl::Offer::Stop)
      if (auto *record=x.find_stop(x.boot,x.session,tx->id)) record->sent=true;
    if (offer.kind==Impl::Offer::Heartbeat) {
      x.last_heartbeat=now; x.heartbeat_sent=true; tx->used=false;
    } else if (offer.kind==Impl::Offer::Lease) tx->used=false;
  }
  return true;
}
void Session::tick(uint64_t now) { (void)impl_->check_time(now); }
bool Session::link_reference(uint64_t now,LinkReference &out) {
  auto &x=*impl_; if (!x.check_time(now) || !x.have_link) return false;
  if (x.owner && x.phase==Phase::Active && !x.current_link(now)) return false;
  out={x.boot,x.link.stamp_ms,x.link_received}; return true;
}
bool Session::take_device_result(uint64_t handle,wire::Type type,uint32_t id,DeviceResult &out) {
  auto &x=*impl_;
  for (auto &d:x.devices) {
    if (d.used && handle && d.originating_handle==handle && d.frame.type==type && d.id==id && terminal(d.status)) {
      out={type,id,d.status,d.result,d.frame.seq,d.originating_handle,
        get_le(d.frame.payload,0,8),static_cast<uint32_t>(get_le(d.frame.payload,8,4))}; d={}; return true;
    }
  }
  return false;
}
bool Session::take_control_result(uint64_t handle,uint32_t id,ControlResult &out) {
  auto &x=*impl_;
  if (!handle || !id) return false;
  for (auto &r:x.controls) {
    if (!r.used || r.value.handle!=handle || r.value.request_id!=id || r.delivered) continue;
    const auto st=r.value.stop_status;
    const bool stop_done=st==StopStatus::Stopped || st==StopStatus::Unconfirmed ||
      st==StopStatus::TimedOut || st==StopStatus::Rejected;
    if (!r.value.response_received && !terminal(r.value.status) && !stop_done) return false;
    out=r.value; r.delivered=true;
    if (r.value.response_received && (r.value.operation!=wire::ControlOperation::Stop || stop_done)) r={};
    return true;
  }
  return false;
}
bool Session::control_result_overflowed() const { return impl_->control_overflow; }
bool Session::take_event(EventNotice &out) {
  auto &x=*impl_; if (!x.event_count) return false;
  out=x.events[0]; for (std::size_t i=1;i<x.event_count;++i) x.events[i-1]=x.events[i];
  --x.event_count; return true;
}
bool Session::latest_link(uint64_t now,uint64_t age,LinkFeedback &out) {
  auto &x=*impl_;
  if (!x.check_time(now) || !x.have_link || age>x.cfg.link_age_ms || now-x.link_received>age)
    return false;
  out={x.link,x.link_seq,x.link_received}; return true;
}
bool Session::latest_odom(uint64_t now,uint64_t age,OdomFeedback &out) {
  return impl_->read_stream(impl_->odom,now,age,out);
}
bool Session::latest_imu(uint64_t now,uint64_t age,ImuFeedback &out) {
  return impl_->read_stream(impl_->imu,now,age,out);
}
bool Session::latest_action(uint64_t handle,uint64_t now,uint64_t age,ActionFeedback &out) {
  auto &x=*impl_;
  if (!handle || handle!=x.owner || (x.phase!=Phase::Active && x.phase!=Phase::Closing)) return false;
  if (!x.read_stream(x.action,now,age,out)) return false;
  return out.handle==handle && out.value.boot_id==x.boot && out.value.session_id==x.session;
}
bool Session::latest_device(wire::Type type,uint64_t now,uint64_t age,DeviceFeedback &out) {
  if (type==wire::Type::Spray) return impl_->read_stream(impl_->spray_state,now,age,out);
  if (type==wire::Type::Camera) return impl_->read_stream(impl_->camera_state,now,age,out);
  return false;
}
Phase Session::phase() const { return impl_->phase; }
uint64_t Session::handle() const { return impl_->owner; }
uint32_t Session::session_id() const { return impl_->session; }
uint64_t Session::boot_id() const { return impl_->boot; }
StopStatus Session::stop_status() const { return impl_->stop_status; }
uint32_t Session::stop_request_id() const { return impl_->stop_id; }
ReleaseStatus Session::release_status() const { return impl_->release_status; }
bool Session::motion_locked() const { return impl_->lock || impl_->link_blocked || impl_->input_exhausted || impl_->notice_overflow || impl_->control_overflow; }
uint64_t Session::input_epoch() const { return impl_->input_epoch; }
bool Session::event_overflowed() const { return impl_->notice_overflow; }
Status Session::goal_status() const { return impl_->goal.status; }
}  // namespace washbot_base_driver::p6_session

