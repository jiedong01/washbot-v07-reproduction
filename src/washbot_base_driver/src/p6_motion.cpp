#include "washbot_base_driver/p6_motion.hpp"

#include <limits>

namespace washbot_base_driver::p6_motion {
namespace wire = washbot_base_driver::protocol6_rc1;
namespace {
bool is_motion(Direction d) {
  return d == Direction::Forward || d == Direction::Reverse ||
      d == Direction::Left || d == Direction::Right;
}
bool positive(Direction d) { return d == Direction::Forward || d == Direction::Left; }
wire::ControlOperation operation(Direction d) {
  return d == Direction::Forward || d == Direction::Reverse ?
      wire::ControlOperation::DriveGoal : wire::ControlOperation::TurnGoal;
}
bool expired(uint64_t now, uint64_t deadline) { return now >= deadline; }
bool add_time(uint64_t now, uint64_t duration, uint64_t &out) {
  if (duration > std::numeric_limits<uint64_t>::max() - now) return false;
  out = now + duration; return true;
}
}

Motion::Motion(const Config &config) : config_(config) {
  if (!valid_config()) { state_.phase=Phase::Fault; state_.needs_release=true; state_.reason="invalid_config"; }
}
bool Motion::valid_config() const {
  return config_.lease_valid_ms >= 50 && config_.lease_valid_ms <= 300 &&
      config_.lease_interval_ms > 0 && config_.lease_interval_ms < config_.lease_valid_ms &&
      config_.progress_age_ms > 0 && config_.progress_age_ms <= 500 &&
      config_.progress_grace_ms >= config_.progress_age_ms &&
      config_.progress_grace_ms <= 1000 && config_.stop_timeout_ms > 0 &&
      config_.stop_timeout_ms <= 30000 && config_.lead_mm > 0 &&
      config_.lead_mm <= 500 && config_.lead_mrad > 0 && config_.lead_mrad <= 500 &&
      config_.revision_step > 0 && config_.revision_step <= config_.lead_mm &&
      config_.revision_step <= config_.lead_mrad;
}
bool Motion::bind(session::Session &s, uint64_t handle, uint64_t now) {
  if (!valid_config() || !handle) return false;
  if (s.phase()!=session::Phase::Active || s.handle()!=handle || !s.boot_id() || !s.session_id()) {
    if (state_.handle && state_.handle==handle) {
      state_.phase=Phase::Fault; state_.needs_release=true; state_.reason="session_invalidated";
      desired_=Direction::Stop; state_.progress_valid=false;
      fault_release_gate_=true; stop_evidence_disqualified_=true;
    }
    return false;
  }
  if (clock_set_ && now<clock_ms_) { fault(s,clock_ms_,"clock_regressed"); return false; }
  clock_set_=true; clock_ms_=now;
  if (!state_.handle) {
    state_.handle=handle; state_.boot_id=s.boot_id(); state_.session_id=s.session_id();
    state_.input_epoch=s.input_epoch();
  }
  if (state_.handle!=handle || state_.boot_id!=s.boot_id() || state_.session_id!=s.session_id()) {
    state_.phase=Phase::Fault; state_.needs_release=true; state_.reason="session_changed";
    desired_=Direction::Stop; state_.progress_valid=false;
    fault_release_gate_=true; stop_evidence_disqualified_=true; return false;
  }
  return true;
}
void Motion::request_stop(session::Session &s, uint64_t now, bool is_fault, const char *reason) {
  state_.progress_valid=false;
  state_.reason=reason;
  if (is_fault) {
    // Every fault, including one arriving during an ordinary STOP, requires
    // fresh release after this STOP is confirmed before any new press.
    fault_release_gate_=true; state_.needs_release=true; halt_after_stop_=true;
    desired_=Direction::Stop;
  }
  if (state_.phase==Phase::Stopping) return;
  if (!state_.handle || s.phase()!=session::Phase::Active || s.handle()!=state_.handle ||
      s.boot_id()!=state_.boot_id || s.session_id()!=state_.session_id) {
    state_.phase=Phase::Fault; state_.needs_release=true; desired_=Direction::Stop;
    fault_release_gate_=true; stop_evidence_disqualified_=true; return;
  }
  uint32_t id=0;
  auto result=s.stop(state_.handle,now,id);
  if (result!=session::Submit::Ok || !id) {
    // A different owner's pending STOP cannot stand in for this transaction.
    state_.phase=Phase::Fault; state_.needs_release=true; desired_=Direction::Stop;
    state_.reason="stop_not_submitted"; fault_release_gate_=true;
    stop_evidence_disqualified_=true; return;
  }
  stop_evidence_disqualified_=false; state_.stop_request_id=id; state_.input_epoch=s.input_epoch();
  state_.phase=Phase::Stopping; state_.direction=Direction::Stop; stop_since_ms_=now;
}
void Motion::fault(session::Session &s, uint64_t now, const char *reason) {
  request_stop(s,now,true,reason);
}
bool Motion::input_impl(session::Session &s, uint64_t handle, uint64_t sequence,
    uint8_t raw, uint16_t valid_ms, uint64_t now) {
  if (!bind(s,handle,now)) return false;
  const bool fresh=sequence && sequence>last_sequence_;
  if (raw==static_cast<uint8_t>(Direction::Stop)) {
    desired_=Direction::Stop;
    if (fresh) last_sequence_=sequence;
    if (fault_release_gate_) {
      // A release while a fault STOP is still pending cannot authorize a new
      // press. It is usable only after this transaction was confirmed in time.
      const bool within_deadline=state_.phase!=Phase::Stopping ||
          now-stop_since_ms_<config_.stop_timeout_ms;
      const bool confirmed=state_.stop_request_id && !stop_evidence_disqualified_ && within_deadline &&
          s.stop_request_id()==state_.stop_request_id && s.stop_status()==session::StopStatus::Stopped &&
          !s.motion_locked();
      const bool release_evidence=valid_ms>0;
      if (fresh && confirmed && release_evidence) {
        state_.needs_release=false; halt_after_stop_=false; fault_release_gate_=false;
        state_.phase=Phase::Idle; state_.direction=Direction::Stop; state_.reason="stopped";
        return true;
      }
      // A matching, already stopped transaction is safe to deduplicate. An
      // unqualified STOP remains a stop request, never release authorization.
      if (!confirmed && state_.phase!=Phase::Stopping)
        request_stop(s,now,true,"fault_recovery_stop_requested");
      return false;
    }
    if (fresh && !state_.needs_release) halt_after_stop_=false;
    if (state_.phase==Phase::Fault && state_.stop_request_id &&
        s.stop_request_id()==state_.stop_request_id && s.stop_status()==session::StopStatus::Stopped &&
        !s.motion_locked() && fresh && valid_ms>0) {
      state_.phase=Phase::Idle; state_.reason="stopped"; return true;
    }
    request_stop(s,now,false,"stop_requested");
    return true;
  }
  if (!fresh) {
    // An invalid intent is still a fault even with an old/zero sequence. The
    // owner uses it to interlock and request STOP for a detected stream fault.
    if (raw>static_cast<uint8_t>(Direction::Right)) fault(s,now,"invalid_motion_intent");
    return false;
  }
  // A late new packet cannot refresh an already expired intent, even when the
  // event loop has not run tick() during the gap.
  if (is_motion(desired_) && expired(now,deadline_ms_)) {
    last_sequence_=sequence; desired_=Direction::Stop;
    fault(s,now,"input_expired"); return false;
  }
  last_sequence_=sequence;
  const auto direction=static_cast<Direction>(raw);
  if (!is_motion(direction) || valid_ms==0 ||
      !add_time(now,valid_ms,deadline_ms_)) {
    desired_=Direction::Stop; state_.needs_release=true;
    request_stop(s,now,true,"invalid_motion_intent"); return false;
  }
  if (state_.needs_release || state_.phase==Phase::Fault) return false;
  if (state_.phase==Phase::Running || state_.phase==Phase::Reached) {
    if (direction!=state_.direction) {
      desired_=direction; request_stop(s,now,false,"direction_change"); return true;
    }
  }
  desired_=direction;
  return true;
}
void Motion::observe_impl(session::Session &s, const session::EventNotice &notice, uint64_t now) {
  if (!state_.handle || !bind(s,state_.handle,now)) return;
  const auto &e=notice.event;
  if (notice.retired_input || notice.identity_uncertain || e.boot_id!=state_.boot_id ||
      e.session_id!=state_.session_id || notice.input_epoch!=state_.input_epoch ||
      e.action_id!=state_.action_id || state_.phase!=Phase::Running) return;
  if (e.event<1 || e.event>4) return;
  // An event from an earlier revision while a newer one is in flight is not
  // completion of that newer command. Session simultaneously interlocks it.
  if (e.request_id!=state_.request_id || e.revision!=state_.revision) {
    fault(s,now,"event_revision_conflict"); return;
  }
  state_.progress_valid=false;
  if (e.event==static_cast<uint8_t>(wire::EventKind::GoalReached) && !s.motion_locked()) {
    state_.phase=Phase::Reached; state_.reason="reached_waiting_ack_and_stopped";
  } else {
    fault(s,now,"action_terminal_failure");
  }
}
void Motion::start_goal(session::Session &s, uint64_t now) {
  if (!is_motion(desired_) || expired(now,deadline_ms_) || state_.needs_release) return;
  if (action_counter_==std::numeric_limits<uint32_t>::max()) { fault(s,now,"action_id_exhausted"); return; }
  if (s.motion_locked()) {
    if (state_.phase==Phase::Reached) return;
    fault(s,now,"session_motion_locked"); return;
  }
  const int32_t lead=operation(desired_)==wire::ControlOperation::DriveGoal ? config_.lead_mm : config_.lead_mrad;
  const int32_t target=positive(desired_)?lead:-lead;
  uint32_t id=0;
  auto r=s.submit_goal(state_.handle,operation(desired_),action_counter_+1,1,target,
      config_.lease_valid_ms,s.input_epoch(),now,id);
  if (r==session::Submit::NotReady || r==session::Submit::Busy) return;
  if (r!=session::Submit::Ok || !id) { fault(s,now,"goal_not_submitted"); return; }
  ++action_counter_; state_.action_id=action_counter_; state_.revision=1; state_.request_id=id;
  capture_goal(id,state_.action_id,state_.revision,target,operation(desired_));
  state_.target=target; state_.progress=0; state_.progress_valid=false;
  state_.direction=desired_; state_.input_epoch=s.input_epoch(); state_.phase=Phase::Running;
  state_.reason="goal_queued"; goal_since_ms_=now; lease_due_ms_=now;
  odom_epoch_=0; imu_epoch_=0;
}
bool Motion::progress(session::Session &s, uint64_t now) {
  session::ActionFeedback sample;
  if (!s.latest_action(state_.handle,now,config_.progress_age_ms,sample)) return false;
  const auto &a=sample.value;
  const uint32_t age=a.state_ms-a.progress_ms;
  if (a.boot_id!=state_.boot_id || a.session_id!=state_.session_id ||
      a.action_id!=state_.action_id || a.revision!=state_.revision ||
      a.goal_request_id!=state_.request_id || a.operation!=static_cast<uint8_t>(operation(state_.direction)) ||
      a.target!=state_.target || (a.phase_flags&7u)!=1u || (a.phase_flags&0x18u)!=0x18u ||
      age>=0x80000000u || age>config_.progress_age_ms || !a.odom_epoch || !a.imu_reference_epoch)
    return false;
  session::LinkReference link{};
  if (!s.link_reference(now,link) || link.boot_id!=state_.boot_id) return false;
  const uint32_t link_age=link.stamp_ms-a.progress_ms;
  // A newer same-boot LINK supplies a lower bound on MCU progress age. An
  // older LINK is possible at the lower LINK rate and cannot bound this age.
  // Exactly half a wrap has no unambiguous ordering, so do not use it.
  if (link_age==0x80000000u || (link_age<0x80000000u && link_age>config_.progress_age_ms))
    return false;
  if ((odom_epoch_ && odom_epoch_!=a.odom_epoch) || (imu_epoch_ && imu_epoch_!=a.imu_reference_epoch)) {
    fault(s,now,"reference_epoch_changed"); return false;
  }
  odom_epoch_=a.odom_epoch; imu_epoch_=a.imu_reference_epoch;
  state_.progress=a.progress; state_.mcu_progress_ms=a.progress_ms;
  state_.host_rx_steady_ms=sample.received_steady_ms; state_.progress_valid=true; return true;
}
void Motion::tick_impl(session::Session &s, uint64_t now) {
  if (!state_.handle || !bind(s,state_.handle,now)) return;
  s.tick(now);
  if (s.phase()!=session::Phase::Active || s.handle()!=state_.handle ||
      s.boot_id()!=state_.boot_id || s.session_id()!=state_.session_id) {
    state_.phase=Phase::Fault; state_.needs_release=true; desired_=Direction::Stop;
    state_.progress_valid=false; state_.reason="session_invalidated";
    fault_release_gate_=true; stop_evidence_disqualified_=true; return;
  }
  if (is_motion(desired_) && expired(now,deadline_ms_)) {
    desired_=Direction::Stop; state_.needs_release=true;
    fault(s,now,"input_expired");
  }
  if (state_.phase==Phase::Stopping) {
    if (s.stop_request_id()!=state_.stop_request_id) {
      state_.phase=Phase::Fault; state_.needs_release=true; desired_=Direction::Stop;
      state_.reason="stop_identity_changed"; fault_release_gate_=true;
      stop_evidence_disqualified_=true; return;
    }
    auto st=s.stop_status();
    if (st==session::StopStatus::Unconfirmed || st==session::StopStatus::TimedOut ||
        st==session::StopStatus::Rejected || now-stop_since_ms_>=config_.stop_timeout_ms) {
      state_.phase=Phase::Fault; state_.needs_release=true; desired_=Direction::Stop;
      state_.reason="stop_unconfirmed"; fault_release_gate_=true;
      stop_evidence_disqualified_=true; return;
    }
    if (st!=session::StopStatus::Stopped || s.motion_locked()) return;
    state_.phase=halt_after_stop_ ? Phase::Fault : Phase::Idle;
    state_.direction=Direction::Stop; state_.reason=halt_after_stop_?"stopped_after_fault":"stopped";
    if (state_.phase==Phase::Fault) return;
  }
  if (state_.phase==Phase::Fault) return;
  if (state_.phase==Phase::Idle || state_.phase==Phase::Reached) { start_goal(s,now); return; }
  if (state_.phase!=Phase::Running) return;
  if (s.input_epoch()!=state_.input_epoch || s.motion_locked()) { fault(s,now,"motion_authority_lost"); return; }
  auto status=s.goal_status();
  if (status==session::Status::Rejected || status==session::Status::UnknownResult ||
      status==session::Status::TimedOut || status==session::Status::Invalidated) {
    fault(s,now,"goal_rejected_or_invalidated"); return;
  }
  state_.progress_valid=false;
  const bool have_progress=progress(s,now);
  if (state_.phase!=Phase::Running) return;
  if (!have_progress && now-goal_since_ms_>=config_.progress_grace_ms) {
    fault(s,now,"progress_missing_or_stale"); return;
  }
  if (now>=lease_due_ms_) {
    uint32_t lease_id=0;
    auto r=s.submit_lease(state_.handle,state_.action_id,config_.lease_valid_ms,state_.input_epoch,now,lease_id);
    if (r==session::Submit::Ok) {
      if (!add_time(now,config_.lease_interval_ms,lease_due_ms_)) { fault(s,now,"clock_exhausted"); return; }
    } else if (r!=session::Submit::Busy && r!=session::Submit::NotReady) {
      fault(s,now,"lease_not_submitted"); return;
    }
  }
  if (!have_progress || status!=session::Status::Accepted) return;
  const int64_t sign=positive(state_.direction)?1:-1;
  const int64_t lead=operation(state_.direction)==wire::ControlOperation::DriveGoal ? config_.lead_mm : config_.lead_mrad;
  const int64_t proposed=static_cast<int64_t>(state_.progress)+sign*lead;
  const int64_t advance=sign*(proposed-static_cast<int64_t>(state_.target));
  if (advance<config_.revision_step) return;
  if (proposed>std::numeric_limits<int32_t>::max() || proposed<std::numeric_limits<int32_t>::min() ||
      state_.revision==std::numeric_limits<uint32_t>::max()) { fault(s,now,"target_or_revision_exhausted"); return; }
  uint32_t id=0;
  auto r=s.submit_goal(state_.handle,operation(state_.direction),state_.action_id,state_.revision+1,
      static_cast<int32_t>(proposed),config_.lease_valid_ms,state_.input_epoch,now,id);
  if (r==session::Submit::Busy || r==session::Submit::NotReady) return;
  if (r!=session::Submit::Ok || !id) { fault(s,now,"revision_not_submitted"); return; }
  ++state_.revision; state_.request_id=id; state_.target=static_cast<int32_t>(proposed);
  capture_goal(id,state_.action_id,state_.revision,state_.target,operation(state_.direction));
  state_.progress_valid=false; state_.reason="revision_queued"; goal_since_ms_=now;
}
void Motion::capture_goal(uint32_t request, uint32_t action, uint32_t revision,
    int32_t target, wire::ControlOperation op) {
  if (call_) { call_->goal_request_id=request; call_->action_id=action;
    call_->revision=revision; call_->target=target; call_->operation=static_cast<uint8_t>(op); }
}
void Motion::capture_stop_change(const session::Session &s, uint32_t before, CallResult &result) {
  if (s.stop_request_id()!=before) result.stop_request_id=s.stop_request_id();
}
CallResult Motion::input(session::Session &s, uint64_t handle, uint64_t sequence,
    uint8_t direction, uint16_t valid_ms, uint64_t now) {
  CallResult result{}; auto before=s.stop_request_id(); call_=&result;
  result.accepted=input_impl(s,handle,sequence,direction,valid_ms,now);
  capture_stop_change(s,before,result); call_=nullptr; return result;
}
CallResult Motion::observe(session::Session &s, const session::EventNotice &notice, uint64_t now) {
  CallResult result{}; auto before=s.stop_request_id(); call_=&result;
  observe_impl(s,notice,now); result.accepted=true;
  capture_stop_change(s,before,result); call_=nullptr; return result;
}
CallResult Motion::tick(session::Session &s, uint64_t now) {
  CallResult result{}; auto before=s.stop_request_id(); call_=&result;
  tick_impl(s,now); result.accepted=true;
  capture_stop_change(s,before,result); call_=nullptr; return result;
}
}  // namespace washbot_base_driver::p6_motion
