#include "washbot_base_driver/p6_motion.hpp"
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace p = washbot_base_driver::p6_session;
namespace m = washbot_base_driver::p6_motion;
namespace w = washbot_base_driver::protocol6_rc1;
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x) + " at " + std::to_string(__LINE__)); } while (0)
static constexpr uint64_t boot = 0x0102030405060708ULL;
static const p::Endpoint peer{{127,0,0,2},32001};
static p::Config cfg(uint64_t stop_timeout=2000) { p::Config c; c.mcu=peer; c.handle_seed=100; c.handle_limit=1000; c.session_limit=1000; c.stop_timeout_ms=stop_timeout; return c; }
struct Fixture {
  p::Session s; m::Motion motion{}; uint64_t handle{}; uint32_t sid{};
  uint16_t linkseq{}, actionseq{}, eventseq{}; uint32_t eventid{};
  uint32_t mcu_offset{100000};
  bool receive(const w::Frame &f,uint64_t now) {
    std::vector<uint8_t> b; CHECK(w::encode_envelope(f,w::Direction::McuToHost,b)==w::Error::Ok);
    return s.receive(peer,b.data(),b.size(),now);
  }
  void link(uint64_t now,bool active=true,uint8_t flags=7) {
    w::LinkState l; l.boot_id=boot; l.stamp_ms=static_cast<uint32_t>(now+mcu_offset);
    l.session_highwater=sid; l.active_session=active?sid:0; l.state=active?2:1; l.flags=flags;
    w::Frame f; CHECK(w::pack(l,++linkseq,f)==w::Error::Ok); CHECK(receive(f,now));
  }
  w::Control control(const p::Outbound &o) {
    w::Frame f; CHECK(w::decode_envelope(o.bytes.data(),o.bytes.size(),w::Direction::HostToMcu,f)==w::Error::Ok);
    w::Control c; CHECK(w::unpack(f,c)==w::Error::Ok); return c;
  }
  p::Outbound next(uint64_t now) { p::Outbound o; CHECK(s.poll_outbound(now,o)); CHECK(s.report_sent(o.token,true,now)); return o; }
  p::Outbound next_op(uint64_t now,uint8_t op) {
    for(int i=0;i<16;++i) { auto o=next(now); if(o.type==w::Type::Control && control(o).operation==op) return o; }
    throw std::runtime_error("requested outbound not found");
  }
  void reply(const p::Outbound &o,uint64_t now,uint8_t result=0) {
    w::Response r; r.boot_id=boot; r.session_id=sid; r.reply_id=o.request_id; r.ref_seq=o.seq;
    r.ref_type=0x20; r.ref_op=control(o).operation; r.result=result;
    w::Frame f; CHECK(w::pack(r,1,w::Direction::McuToHost,f)==w::Error::Ok); CHECK(receive(f,now));
  }
  void event(const w::Control &c,uint8_t kind,uint64_t now,uint32_t req=0) {
    w::Event e; e.boot_id=boot; e.session_id=sid; e.event_id=++eventid;
    e.request_id=req?req:c.request_id; e.action_id=kind<=4?c.action_id:0; e.revision=kind<=4?c.revision:0;
    e.stamp_ms=static_cast<uint32_t>(now+mcu_offset); e.event=kind; e.reason=kind==6?7:0;
    w::Frame f; CHECK(w::pack(e,++eventseq,f)==w::Error::Ok); CHECK(receive(f,now));
    p::EventNotice n; while(s.take_event(n)) motion.observe(s,n,now);
  }
  void progress(const w::Control &c,int32_t value,uint64_t now,uint32_t age=0,uint8_t flags=0x59,uint32_t odom=1,uint16_t imu=1) {
    w::ActionState a; a.boot_id=boot; a.session_id=sid; a.state_ms=now+mcu_offset; a.progress_ms=a.state_ms-age;
    a.action_id=c.action_id; a.revision=c.revision; a.goal_request_id=c.request_id;
    a.target=c.target; a.progress=value; a.odom_epoch=odom; a.imu_reference_epoch=imu; a.lease_remaining_ms=150;
    a.operation=c.operation; a.phase_flags=flags;
    w::Frame f; CHECK(w::pack(a,++actionseq,f)==w::Error::Ok); CHECK(receive(f,now));
  }
  explicit Fixture(uint32_t offset=100000,uint64_t stop_timeout=2000,uint64_t host_base=1000)
      : s(cfg(stop_timeout)), mcu_offset(offset) {
    link(host_base,false); auto a=s.acquire(42,host_base); CHECK(a.code==p::Submit::Ok); handle=a.handle; sid=s.session_id();
    auto o=next(host_base); CHECK(control(o).operation==1); reply(o,host_base+1);
    link(host_base+2); next_op(host_base+3,7);
  }
  p::Outbound start(uint8_t dir) {
    CHECK(motion.input(s,handle,1,dir,300,1010)); motion.tick(s,1010);
    return next_op(1010,dir<=2?2:3);
  }
};
static void directions() {
  for(uint8_t d=1;d<=4;++d) { Fixture f; auto o=f.start(d); auto c=f.control(o);
    CHECK(c.action_id==1 && c.revision==1); CHECK(c.operation==(d<=2?2:3));
    CHECK((c.target>0)==(d==1 || d==3)); CHECK(std::abs(c.target)<=500);
    CHECK(f.motion.snapshot().phase==m::Phase::Running);
  }
}
static void stop_and_change() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  CHECK(f.motion.input(f.s,f.handle,2,3,300,1020)); auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  CHECK(f.motion.snapshot().phase==m::Phase::Stopping);
  f.event(sc,5,1021,sc.request_id+10); f.motion.tick(f.s,1021); CHECK(f.motion.snapshot().phase==m::Phase::Stopping);
  f.event(sc,5,1022); f.link(1023); f.motion.tick(f.s,1023);
  auto turn=f.next_op(1023,3); CHECK(f.control(turn).target>0);
  CHECK(f.motion.input(f.s,f.handle,3,0,0,1024)); CHECK(f.next_op(1024,5).request_id!=0);
}
static void switch_release_cancels() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  CHECK(f.motion.input(f.s,f.handle,2,3,300,1020)); auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  CHECK(f.motion.input(f.s,f.handle,3,0,0,1021)); f.event(sc,5,1022); f.link(1023); f.motion.tick(f.s,1023);
  CHECK(f.motion.snapshot().phase==m::Phase::Idle);
  CHECK(f.motion.snapshot().direction==m::Direction::Stop);
}
static void revision_and_expiry() {
  Fixture f; auto g=f.start(1); auto c=f.control(g); f.reply(g,1011);
  f.progress(c,35,1030); CHECK(f.motion.input(f.s,f.handle,2,1,300,1031)); f.motion.tick(f.s,1031);
  auto rev=f.next_op(1031,2); auto r=f.control(rev);
  CHECK(r.action_id==c.action_id && r.revision==2 && r.target>c.target && r.target-35<=500);
  f.reply(rev,1032); f.link(1200); CHECK(f.motion.input(f.s,f.handle,3,1,300,1200)); f.motion.tick(f.s,1200);
  f.link(1400); CHECK(f.motion.input(f.s,f.handle,4,1,300,1400)); f.motion.tick(f.s,1400);
  CHECK(f.motion.snapshot().phase==m::Phase::Stopping || f.motion.snapshot().phase==m::Phase::Fault);
  CHECK(f.next_op(1400,5).request_id!=0);
}
static void input_timeout_needs_new_press() {
  Fixture f; auto g=f.start(1); f.reply(g,1011); f.link(1311); f.motion.tick(f.s,1311);
  auto stop=f.next_op(1311,5); auto sc=f.control(stop); CHECK(f.motion.snapshot().needs_release);
  CHECK(!f.motion.input(f.s,f.handle,1,1,300,1312));
  CHECK(!f.motion.input(f.s,f.handle,2,1,300,1313));
  f.event(sc,5,1314); f.link(1315); f.motion.tick(f.s,1315);
  // STOP always asks to stop, but a zero-validity STOP is not a fresh
  // release credential for the fault gate, even after matching STOPPED.
  CHECK(!f.motion.input(f.s,f.handle,3,0,0,1316));
  CHECK(f.motion.snapshot().needs_release);
  CHECK(f.motion.input(f.s,f.handle,4,0,250,1317));
  f.motion.tick(f.s,1317);
}
static void invalid_input_and_failure() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  CHECK(!f.motion.input(f.s,f.handle,2,0xff,300,1020)); auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  CHECK(f.motion.snapshot().needs_release); CHECK(!f.motion.input(f.s,f.handle,3,2,300,1021));
  f.event(sc,5,1022); f.link(1023); f.motion.tick(f.s,1023);
  CHECK(f.motion.input(f.s,f.handle,4,0,250,1024));
  Fixture x; auto goal=x.start(2); auto c=x.control(goal); x.reply(goal,1011);
  x.event(c,2,1020); x.motion.tick(x.s,1020);
  CHECK(x.motion.snapshot().phase==m::Phase::Fault || x.motion.snapshot().phase==m::Phase::Stopping);
}
static void reached_requires_ack_and_fresh_stop() {
  Fixture f; auto g=f.start(1); auto c=f.control(g); f.reply(g,1011);
  f.event(c,1,1020); f.motion.tick(f.s,1020); CHECK(f.motion.snapshot().phase==m::Phase::Reached);
  // Drain the EVENT ACK only after verifying it wasn't enough to receive EVENT.
  auto ack=f.next(1020); CHECK(ack.type==w::Type::Response);
  f.link(1021); f.motion.tick(f.s,1021); auto next=f.next_op(1021,2);
  CHECK(f.control(next).action_id==c.action_id+1);
}

static void late_input_does_not_revive() {
  Fixture f; auto g=f.start(1); f.reply(g,1011); f.link(1311);
  CHECK(!f.motion.input(f.s,f.handle,2,1,300,1311));
  CHECK(f.motion.snapshot().needs_release); CHECK(f.next_op(1311,5).request_id!=0);
}
static void unconfirmed_stop_blocks_new_input() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  CHECK(f.motion.input(f.s,f.handle,2,2,300,1020)); auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  f.event(sc,6,1021); f.motion.tick(f.s,1021);
  CHECK(f.motion.snapshot().phase==m::Phase::Fault); CHECK(f.motion.snapshot().needs_release);
  CHECK(!f.motion.input(f.s,f.handle,3,2,300,1022));
}
static void lease_is_separate_from_web_input() {
  Fixture f; auto g=f.start(1); auto c=f.control(g); f.reply(g,1011);
  f.progress(c,0,1090); CHECK(f.motion.input(f.s,f.handle,2,1,300,1090)); f.motion.tick(f.s,1090);
  auto lease=f.next_op(1090,4); CHECK(f.control(lease).action_id==c.action_id);
  CHECK(f.control(lease).valid_ms==200);
}
static void reboot_invalidates_old_handle() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  w::LinkState l; l.boot_id=boot+1; l.stamp_ms=1; l.state=1; l.flags=7;
  w::Frame frame; CHECK(w::pack(l,1,frame)==w::Error::Ok); CHECK(f.receive(frame,1020));
  f.motion.tick(f.s,1020); CHECK(f.motion.snapshot().phase==m::Phase::Fault);
  CHECK(f.motion.snapshot().needs_release);
}


static void each_call_exposes_every_submitted_transaction() {
  Fixture f; auto pressed=f.motion.input(f.s,f.handle,1,1,300,1010);
  CHECK(pressed.accepted && pressed.goal_request_id==0 && pressed.stop_request_id==0);
  auto first=f.motion.tick(f.s,1010);
  CHECK(first.goal_request_id && first.action_id==1 && first.revision==1 && first.target>0 && first.operation==2);
  auto goal=f.next_op(1010,2); CHECK(first.goal_request_id==goal.request_id); auto c=f.control(goal);
  f.reply(goal,1011); f.progress(c,35,1030);
  CHECK(f.motion.input(f.s,f.handle,2,1,300,1031)); auto revision=f.motion.tick(f.s,1031);
  CHECK(revision.goal_request_id && revision.goal_request_id!=first.goal_request_id);
  CHECK(revision.action_id==1 && revision.revision==2 && revision.target>first.target && revision.operation==2);
  auto stopping=f.motion.input(f.s,f.handle,3,0,0,1032);
  CHECK(stopping.accepted && stopping.stop_request_id && !stopping.goal_request_id);
  CHECK(stopping.stop_request_id==f.s.stop_request_id());
}


static void reference_epoch_change_fails_closed() {
  Fixture f; auto g=f.start(1); auto c=f.control(g); f.reply(g,1011);
  f.progress(c,0,1020); f.motion.tick(f.s,1020); CHECK(f.motion.snapshot().progress_valid);
  CHECK(f.motion.snapshot().mcu_progress_ms==101020 && f.motion.snapshot().host_rx_steady_ms==1020);
  f.progress(c,0,1030,0,0x59,2,1); auto result=f.motion.tick(f.s,1030);
  CHECK(result.stop_request_id!=0 && f.motion.snapshot().needs_release);
  CHECK(f.next_op(1030,5).request_id==result.stop_request_id);
}
static void stop_timeout_and_old_receipt_do_not_resume() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  auto request=f.motion.input(f.s,f.handle,2,2,300,1020); CHECK(request.stop_request_id);
  auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  for(uint64_t t=1100;t<=3100;t+=100) { f.link(t); f.motion.tick(f.s,t); }
  CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().needs_release);
  f.event(sc,5,3101); f.motion.tick(f.s,3101);
  CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().needs_release);
  CHECK(!f.motion.input(f.s,f.handle,3,2,300,3102));
}
static void elapsed_wait_does_not_queue_switch() {
  Fixture f; auto g=f.start(1); f.reply(g,1011);
  CHECK(f.motion.input(f.s,f.handle,2,3,100,1020)); auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  f.link(1121); f.motion.tick(f.s,1121); CHECK(f.motion.snapshot().needs_release);
  f.event(sc,5,1122); f.motion.tick(f.s,1122);
  CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().direction==m::Direction::Stop);
}


static void full_control_ledger_reports_automatic_stop() {
  Fixture f; auto current=f.start(1); auto c=f.control(current); f.reply(current,1011);
  bool stopped=false;
  for(uint64_t n=1;n<40 && !stopped;++n) {
    uint64_t t=1011+2*n;
    f.progress(c,static_cast<int32_t>(n*25),t);
    CHECK(f.motion.input(f.s,f.handle,n+1,1,300,t)); auto result=f.motion.tick(f.s,t);
    if(result.stop_request_id) {
      CHECK(!result.goal_request_id); CHECK(f.s.control_result_overflowed());
      CHECK(result.stop_request_id==f.s.stop_request_id()); CHECK(f.motion.snapshot().needs_release);
      stopped=true; break;
    }
    CHECK(result.goal_request_id); current=f.next_op(t,2); c=f.control(current); f.reply(current,t+1);
  }
  CHECK(stopped);
}


// Use actual encoded Session input with independent MCU and host times.
static void action_with_timestamps(Fixture &f,const w::Control &c,uint32_t state_ms,
    uint32_t progress_ms,uint64_t host_ms) {
  w::ActionState a; a.boot_id=boot; a.session_id=f.sid; a.state_ms=state_ms;
  a.progress_ms=progress_ms; a.action_id=c.action_id; a.revision=c.revision;
  a.goal_request_id=c.request_id; a.target=c.target; a.progress=35;
  a.odom_epoch=1; a.imu_reference_epoch=1; a.lease_remaining_ms=150;
  a.operation=c.operation; a.phase_flags=0x59;
  w::Frame frame; CHECK(w::pack(a,++f.actionseq,frame)==w::Error::Ok); CHECK(f.receive(frame,host_ms));
}
static void check_link_progress_age(uint32_t offset,int64_t progress_relative,
    uint32_t state_offset,bool allowed) {
  Fixture f(offset); auto goal=f.start(1); auto c=f.control(goal); f.reply(goal,1011);
  f.link(1200,true,6); CHECK(f.motion.input(f.s,f.handle,2,1,300,1200)); f.motion.tick(f.s,1200);
  f.next_op(1200,4);
  f.link(1280,true,6); CHECK(f.motion.input(f.s,f.handle,3,1,300,1280)); f.motion.tick(f.s,1280);
  f.next_op(1280,4);
  f.link(1400,true,6);
  const uint32_t link_stamp=static_cast<uint32_t>(1400+offset);
  const uint32_t progress_stamp=link_stamp+static_cast<uint32_t>(progress_relative);
  action_with_timestamps(f,c,progress_stamp+state_offset,progress_stamp,1400);
  auto result=f.motion.tick(f.s,1400);
  if(allowed) {
    CHECK(result.goal_request_id && !result.stop_request_id && !f.motion.snapshot().needs_release);
  } else {
    CHECK(!result.goal_request_id && result.stop_request_id && f.motion.snapshot().needs_release);
    CHECK(!f.motion.snapshot().progress_valid);
  }
}
static void progress_age_uses_same_boot_latest_link() {
  check_link_progress_age(100000,0,0,true);       // Equal is not provably late.
  check_link_progress_age(100000,-200,0,true);    // Exactly at configured limit.
  check_link_progress_age(100000,-201,0,false);   // One millisecond beyond.
  check_link_progress_age(100000,1,0,true);       // 10 Hz LINK can lag action.
  check_link_progress_age(100000,1,200,true);     // ACTION age at the limit.
  check_link_progress_age(100000,1,201,false);    // ACTION state/progress age remains bounded.
  check_link_progress_age(100000,-2147483648LL,0,false); // Half range is ambiguous.
  constexpr uint32_t wrap_offset=0xffffff00u-1000u;
  check_link_progress_age(wrap_offset,-200,0,true); // LINK newer across uint32 wrap.
  check_link_progress_age(wrap_offset,-201,0,false);
  check_link_progress_age(wrap_offset,1,0,true);
  constexpr uint32_t link_before_wrap=0xfffffff0u-1400u;
  check_link_progress_age(link_before_wrap,32,0,true); // Progress crossed wrap after LINK.
}
static void fault_stop_requires_post_confirmation_release_and_press() {
  Fixture f; auto first=f.start(1); f.reply(first,1011); f.link(1311,true,6);
  auto expiry=f.motion.tick(f.s,1311); CHECK(expiry.stop_request_id && f.motion.snapshot().needs_release);
  auto stop=f.next_op(1311,5); auto sc=f.control(stop);
  CHECK(!f.motion.input(f.s,f.handle,2,0,250,1312).accepted);
  CHECK(!f.motion.input(f.s,f.handle,3,1,300,1313).accepted);
  CHECK(f.motion.snapshot().needs_release);
  f.event(sc,5,1314); f.link(1315); auto pending=f.motion.tick(f.s,1315);
  CHECK(!pending.goal_request_id && f.motion.snapshot().needs_release && f.motion.snapshot().phase==m::Phase::Fault);
  CHECK(!f.motion.input(f.s,f.handle,4,1,300,1316).accepted);
  CHECK(f.motion.input(f.s,f.handle,5,0,250,1317).accepted);
  CHECK(f.motion.input(f.s,f.handle,6,1,300,1318).accepted);
  auto resumed=f.motion.tick(f.s,1318); CHECK(resumed.goal_request_id && resumed.action_id==2);
}
static void release_after_confirmed_stop_before_tick_is_usable() {
  Fixture f; auto first=f.start(1); f.reply(first,1011); f.link(1311,true,6);
  CHECK(f.motion.tick(f.s,1311).stop_request_id); auto stop=f.next_op(1311,5); auto sc=f.control(stop);
  f.event(sc,5,1312); f.link(1313);
  CHECK(f.motion.input(f.s,f.handle,2,0,250,1313).accepted);
  CHECK(f.motion.input(f.s,f.handle,3,1,300,1314).accepted);
  CHECK(f.motion.tick(f.s,1314).goal_request_id);
}
static void legal_conflict_stop_release_repress_remains_supported() {
  // The UI owns conflict detection and sends legal STOP; after all release,
  // it permits a new press which may wait for the matching STOPPED.
  Fixture f; auto first=f.start(1); f.reply(first,1011);
  CHECK(f.motion.input(f.s,f.handle,2,0,0,1020).accepted); auto stop=f.next_op(1020,5);
  CHECK(f.motion.input(f.s,f.handle,3,0,0,1021).accepted);
  CHECK(f.motion.input(f.s,f.handle,4,1,300,1022).accepted);
  f.event(f.control(stop),5,1023); f.link(1024);
  CHECK(f.motion.tick(f.s,1024).goal_request_id);
}


static void unconfirmed_stop_requires_new_transaction_then_release() {
  Fixture f; auto first=f.start(1); f.reply(first,1011);
  CHECK(f.motion.input(f.s,f.handle,2,2,300,1020)); auto stop=f.next_op(1020,5);
  f.event(f.control(stop),6,1021); f.motion.tick(f.s,1021);
  CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().needs_release);
  auto recovery=f.motion.input(f.s,f.handle,3,0,0,1022);
  CHECK(!recovery.accepted && recovery.stop_request_id && recovery.stop_request_id!=stop.request_id);
  auto retry=f.next_op(1022,5); CHECK(retry.request_id==recovery.stop_request_id);
  CHECK(!f.motion.input(f.s,f.handle,4,1,300,1023).accepted);
  f.event(f.control(retry),5,1024); f.link(1025); f.motion.tick(f.s,1025);
  CHECK(!f.motion.input(f.s,f.handle,5,1,300,1026).accepted);
  CHECK(f.motion.input(f.s,f.handle,6,0,250,1027).accepted);
  CHECK(f.motion.input(f.s,f.handle,7,1,300,1028).accepted);
  CHECK(f.motion.tick(f.s,1028).goal_request_id);
}


static void other_boot_action_is_not_progress() {
  Fixture f; auto g=f.start(1); auto c=f.control(g); f.reply(g,1011);
  f.link(1200,true,6); CHECK(f.motion.input(f.s,f.handle,2,1,300,1200)); f.motion.tick(f.s,1200); f.next_op(1200,4);
  f.link(1280,true,6); CHECK(f.motion.input(f.s,f.handle,3,1,300,1280)); f.motion.tick(f.s,1280); f.next_op(1280,4);
  f.link(1400,true,6);
  w::ActionState a; a.boot_id=boot+1; a.session_id=f.sid; a.state_ms=101400; a.progress_ms=101400;
  a.action_id=c.action_id; a.revision=c.revision; a.goal_request_id=c.request_id;
  a.target=c.target; a.progress=35; a.odom_epoch=1; a.imu_reference_epoch=1;
  a.lease_remaining_ms=150; a.operation=c.operation; a.phase_flags=0x59;
  w::Frame frame; CHECK(w::pack(a,++f.actionseq,frame)==w::Error::Ok); CHECK(!f.receive(frame,1400));
  auto result=f.motion.tick(f.s,1400);
  CHECK(result.stop_request_id && !result.goal_request_id && !f.motion.snapshot().progress_valid);
}
static void old_stopped_after_motion_timeout_needs_fresh_stop() {
  Fixture f(100000,30000); auto g=f.start(1); f.reply(g,1011);
  CHECK(f.motion.input(f.s,f.handle,2,2,300,1020)); auto stop=f.next_op(1020,5); auto sc=f.control(stop);
  for(uint64_t t=1100;t<=3020;t+=100) {
    f.link(t); f.motion.tick(f.s,t);
    for(int n=0;n<10;++n) { p::Outbound o; if(!f.s.poll_outbound(t,o)) break; CHECK(f.s.report_sent(o.token,true,t)); }
  }
  // Motion's 2 s wait has expired even though the Session wait is configured longer.
  f.link(3020); f.motion.tick(f.s,3020);
  CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().needs_release);
  f.event(sc,5,3021); CHECK(f.s.stop_status()==p::StopStatus::Stopped);
  auto recover=f.motion.input(f.s,f.handle,3,0,0,3022);
  CHECK(!recover.accepted && recover.stop_request_id && recover.stop_request_id!=sc.request_id);
  auto fresh=f.next_op(3022,5); CHECK(fresh.request_id==recover.stop_request_id);
  f.event(f.control(fresh),5,3023); f.link(3024); f.motion.tick(f.s,3024);
  CHECK(!f.motion.input(f.s,f.handle,4,1,300,3025).accepted);
  CHECK(f.motion.input(f.s,f.handle,5,0,250,3026).accepted);
  CHECK(f.motion.input(f.s,f.handle,6,1,300,3027).accepted);
  CHECK(f.motion.tick(f.s,3027).goal_request_id);
}


static void host_input_validity_is_independent_of_the_wire_lease() {
  for (uint16_t valid_ms : {1, 300, 301, 2000, 65535}) {
    Fixture f;
    auto first = f.start(1);
    f.reply(first, 1011);
    auto renewal = f.motion.input(f.s, f.handle, 2, 1, valid_ms, 1020);
    CHECK(renewal.accepted && !renewal.stop_request_id && !f.motion.snapshot().needs_release);
  }
}

static void invalid_motion_input_requires_post_stop_release() {
  struct Case { uint8_t direction; uint16_t valid; };
  for (const Case invalid: {Case{1,0},Case{0xff,300}}) {
    Fixture f; auto first=f.start(1); f.reply(first,1011);
    auto bad=f.motion.input(f.s,f.handle,2,invalid.direction,invalid.valid,1020);
    CHECK(!bad.accepted && bad.stop_request_id && f.motion.snapshot().needs_release);
    auto stop=f.next_op(1020,5); CHECK(stop.request_id==bad.stop_request_id);
    CHECK(!f.motion.input(f.s,f.handle,3,0,0,1021).accepted);
    CHECK(!f.motion.input(f.s,f.handle,4,1,300,1022).accepted);
    CHECK(f.motion.snapshot().needs_release);
    f.event(f.control(stop),5,1023); f.link(1024);
    CHECK(!f.motion.tick(f.s,1024).goal_request_id);
    CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().needs_release);
    CHECK(!f.motion.input(f.s,f.handle,5,1,300,1025).accepted);
    CHECK(f.motion.input(f.s,f.handle,6,0,250,1026).accepted);
    CHECK(f.motion.input(f.s,f.handle,7,1,300,1027).accepted);
    CHECK(f.motion.tick(f.s,1027).goal_request_id);
  }
}
static void invalid_during_normal_stopping_latches_fault() {
  Fixture f; auto first=f.start(1); f.reply(first,1011);
  auto turn=f.motion.input(f.s,f.handle,2,3,300,1020); CHECK(turn.stop_request_id);
  auto stop=f.next_op(1020,5); CHECK(stop.request_id==turn.stop_request_id);
  auto bad=f.motion.input(f.s,f.handle,3,1,0,1021);
  CHECK(!bad.accepted && !bad.stop_request_id && f.motion.snapshot().needs_release);
  CHECK(!f.motion.input(f.s,f.handle,4,0,0,1022).accepted);
  CHECK(!f.motion.input(f.s,f.handle,5,3,300,1023).accepted);
  f.event(f.control(stop),5,1024); f.link(1025);
  CHECK(!f.motion.tick(f.s,1025).goal_request_id);
  CHECK(f.motion.snapshot().phase==m::Phase::Fault && f.motion.snapshot().needs_release);
  CHECK(f.motion.input(f.s,f.handle,6,0,250,1026).accepted);
  CHECK(f.motion.input(f.s,f.handle,7,3,300,1027).accepted);
  CHECK(f.motion.tick(f.s,1027).goal_request_id);
}
static void input_deadline_overflow_latches_fault() {
  const uint64_t base=std::numeric_limits<uint64_t>::max()-100;
  Fixture f(100000,2000,base);
  auto bad=f.motion.input(f.s,f.handle,1,1,300,base+10);
  CHECK(!bad.accepted && bad.stop_request_id && f.motion.snapshot().needs_release);
  auto stop=f.next_op(base+10,5);
  CHECK(!f.motion.input(f.s,f.handle,2,0,0,base+11).accepted);
  CHECK(!f.motion.input(f.s,f.handle,3,1,50,base+12).accepted);
  f.event(f.control(stop),5,base+13); f.link(base+14);
  CHECK(!f.motion.tick(f.s,base+14).goal_request_id && f.motion.snapshot().needs_release);
  CHECK(f.motion.input(f.s,f.handle,4,0,250,base+15).accepted);
  CHECK(f.motion.input(f.s,f.handle,5,1,50,base+16).accepted);
  CHECK(f.motion.tick(f.s,base+16).goal_request_id);
}

int main() {
  try { directions(); stop_and_change(); switch_release_cancels(); revision_and_expiry();
    input_timeout_needs_new_press(); invalid_input_and_failure(); reached_requires_ack_and_fresh_stop();
    late_input_does_not_revive(); unconfirmed_stop_blocks_new_input(); lease_is_separate_from_web_input(); reboot_invalidates_old_handle(); each_call_exposes_every_submitted_transaction();
    reference_epoch_change_fails_closed(); stop_timeout_and_old_receipt_do_not_resume(); elapsed_wait_does_not_queue_switch(); full_control_ledger_reports_automatic_stop();
    progress_age_uses_same_boot_latest_link(); fault_stop_requires_post_confirmation_release_and_press();
    release_after_confirmed_stop_before_tick_is_usable(); legal_conflict_stop_release_repress_remains_supported();
    unconfirmed_stop_requires_new_transaction_then_release();
    other_boot_action_is_not_progress(); old_stopped_after_motion_timeout_needs_fresh_stop();
    host_input_validity_is_independent_of_the_wire_lease();
    invalid_motion_input_requires_post_stop_release(); invalid_during_normal_stopping_latches_fault();
    input_deadline_overflow_latches_fault();
    std::cout << "p6 motion core tests passed\n"; return 0;
  } catch(const std::exception &e) { std::cerr << e.what() << '\n'; return 1; }
}
