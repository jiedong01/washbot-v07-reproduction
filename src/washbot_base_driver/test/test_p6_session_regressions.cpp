#define main session_original_unit_main
#include "test_p6_session.cpp"
#undef main

static p::Outbound drain_until(p::Session &s,uint64_t now,uint8_t type,uint8_t op=0) {
  for(int n=0;n<20;n++){
    auto o=send(s,now);
    if(static_cast<uint8_t>(o.type)==type && (type!=0x20 || control(o).operation==op)) return o;
  }
  throw std::runtime_error("expected outbound not found");
}
static bool reproduce(const std::string &first_case,bool ack_before_event,bool check_late_old) {
  p::Session s(config()); auto h1=open(s); emit_all(s,1003);
  uint64_t t=1004; uint32_t old_id=0;
  CHECK(s.stop(h1.handle,t,old_id)==p::Submit::Ok);
  auto first=drain_until(s,t,0x20,5); CHECK(first.request_id==old_id);
  uint32_t first_last_event=1;
  if(first_case=="stopped") {
    CHECK(event(s,h1.session,1,old_id,0,0,5,++t));
    CHECK(s.stop_status()==p::StopStatus::Stopped);
    emit_all(s,t);
  } else if(first_case=="timedout") {
    t+=301; s.tick(t); CHECK(s.stop_status()==p::StopStatus::TimedOut);
  } else if(first_case=="unconfirmed") {
    CHECK(event(s,h1.session,1,old_id,0,0,6,++t));
    CHECK(s.stop_status()==p::StopStatus::Unconfirmed);
    emit_all(s,t);
  } else throw std::runtime_error("invalid case");
  // Normal release issues a new stop; the older STOP record remains in the same boot.
  CHECK(s.release(h1.handle,++t)==p::Submit::Ok);
  auto release_stop=drain_until(s,t,0x20,5); auto release_id=release_stop.request_id;
  CHECK(release_id!=old_id);
  first_last_event=2;
  CHECK(event(s,h1.session,first_last_event,release_id,0,0,5,++t,2));
  CHECK(s.stop_status()==p::StopStatus::Stopped && s.release_status()==p::ReleaseStatus::Closing);
  auto close=drain_until(s,t,0x20,6);
  CHECK(reply(s,close,boot,h1.session,0,++t));
  CHECK(s.release_status()==p::ReleaseStatus::Complete && s.handle()==0);
  CHECK(link(s,3,123600,h1.session,0,++t));
  auto h2=s.acquire(42,++t); CHECK(h2.code==p::Submit::Ok && h2.handle!=h1.handle);
  auto opening=drain_until(s,t,0x20,1); auto open_control=control(opening);
  CHECK(open_control.session_id==h1.session+1 && open_control.request_id==1);
  CHECK(reply(s,opening,boot,open_control.session_id,0,++t));
  CHECK(link(s,4,123700,open_control.session_id,open_control.session_id,++t));
  // Explicit heartbeat sets control request allocation as in first session.
  drain_until(s,++t,0x20,7);
  uint32_t current_id=0; CHECK(s.stop(h2.handle,++t,current_id)==p::Submit::Ok);
  auto current=drain_until(s,t,0x20,5); CHECK(current_id==old_id && current.request_id==old_id);
  if(check_late_old) {
    // A delayed prior-session event must be acknowledged, but cannot change current STOP.
    CHECK(event(s,h1.session,1,old_id,0,0,5,++t,3,boot,123500));
    CHECK(s.stop_status()==p::StopStatus::Pending);
    auto old_ack=drain_until(s,t,0x21); (void)old_ack;
  }
  if(ack_before_event) {
    CHECK(reply(s,current,boot,open_control.session_id,0,++t));
    CHECK(s.stop_status()==p::StopStatus::Accepted);
  }
  const auto this_event=first_last_event+2;
  CHECK(event(s,open_control.session_id,this_event,current_id,0,0,5,++t,4,boot,123700));
  bool accepted=(s.stop_status()==p::StopStatus::Stopped);
  std::cout<<"first="<<first_case<<" ack_first="<<ack_before_event<<" old_late="<<check_late_old
           <<" old_request="<<old_id<<" new_request="<<current_id
           <<" stop="<<(accepted?"STOPPED":"NOT_STOPPED")<<"\n";
  CHECK(accepted);
  if (!ack_before_event) CHECK(reply(s,current,boot,open_control.session_id,0,++t));
  p::ControlResult cr{}; CHECK(s.take_control_result(h2.handle,current_id,cr));
  CHECK(cr.boot_id==boot && cr.session_id==open_control.session_id && cr.request_id==current_id);
  CHECK(cr.stop_status==p::StopStatus::Stopped && cr.response_received && cr.result==0);
  CHECK(!s.take_control_result(h1.handle,current_id,cr) || cr.session_id==h1.session);
  return accepted;
}

static bool reproduce_old_pending_after_loss() {
  p::Session s(config()); auto h1=open(s); emit_all(s,1003);
  uint32_t old_id=0; CHECK(s.stop(h1.handle,1004,old_id)==p::Submit::Ok);
  auto first=drain_until(s,1004,0x20,5); CHECK(first.request_id==old_id);
  // Loss of host heartbeat/session with first STOP still pending, same MCU boot.
  s.tick(2005); CHECK(s.handle()==0 && s.stop_status()==p::StopStatus::TimedOut);
  CHECK(link(s,3,124600,h1.session,0,2006));
  auto h2=s.acquire(42,2007); CHECK(h2.code==p::Submit::Ok);
  auto open2=drain_until(s,2007,0x20,1); auto oc=control(open2);
  CHECK(reply(s,open2,boot,oc.session_id,0,2008));
  CHECK(link(s,4,124700,oc.session_id,oc.session_id,2009));
  drain_until(s,2010,0x20,7);
  uint32_t current_id=0; CHECK(s.stop(h2.handle,2011,current_id)==p::Submit::Ok);
  auto stop2=drain_until(s,2011,0x20,5); CHECK(current_id==old_id && stop2.request_id==old_id);
  // Old session event retransmission is ACKed yet must not establish new stop.
  CHECK(event(s,h1.session,1,old_id,0,0,6,2012,1,boot,124000));
  CHECK(s.stop_status()==p::StopStatus::Pending);
  drain_until(s,2012,0x21);
  CHECK(event(s,oc.session_id,2,current_id,0,0,5,2013,2,boot,124700));
  bool accepted=s.stop_status()==p::StopStatus::Stopped;
  std::cout<<"first=pending old_late=1 old_session="<<h1.session<<" current_session="<<oc.session_id
           <<" request="<<current_id<<" stop="<<(accepted?"STOPPED":"NOT_STOPPED")<<"\n";
  return accepted;
}

static void test_session_reservations() {
  auto bad=config(); bad.session_limit=bad.session_seed; p::Session invalid(bad);
  CHECK(!invalid.receive(peer,golden_link,sizeof(golden_link),1000));
  auto a_cfg=config(); a_cfg.session_seed=0; a_cfg.session_limit=10;
  auto b_cfg=config(); b_cfg.session_seed=10; b_cfg.session_limit=20; b_cfg.handle_seed+=1000; b_cfg.handle_limit+=1000;
  p::Session a(a_cfg),b(b_cfg); CHECK(a.receive(peer,golden_link,sizeof(golden_link),1000));
  CHECK(b.receive(peer,golden_link,sizeof(golden_link),1000));
  auto ah=a.acquire(42,1000), bh=b.acquire(42,1000); CHECK(ah.code==p::Submit::Ok && bh.code==p::Submit::Ok);
  auto ao=send(a,1000), bo=send(b,1000); CHECK(control(ao).session_id==1 && control(bo).session_id==11 && ao.bytes!=bo.bytes);
  CHECK(reply(a,ao,boot,1,2,1001)); auto ah2=a.acquire(42,1002); CHECK(ah2.code==p::Submit::Ok);
  auto ao2=send(a,1002); CHECK(control(ao2).session_id==2); CHECK(reply(a,ao2,boot,2,2,1003));
  CHECK(link(a,1,10,0,0,1004,boot+1)); auto ah3=a.acquire(42,1004); CHECK(ah3.code==p::Submit::Ok);
  CHECK(control(send(a,1004)).session_id==3); // boot change must not reset reservation progress
  p::Session accepted(config()); auto previous=open(accepted);
  CHECK(link(accepted,1,10,0,0,1004,boot+1)); auto after=accepted.acquire(42,1004);
  CHECK(after.code==p::Submit::Ok && after.handle!=previous.handle && control(send(accepted,1004)).session_id==2);
  auto exhausted_cfg=config(); exhausted_cfg.session_limit=3; p::Session beyond(exhausted_cfg);
  CHECK(link(beyond,1,10,4,0,1000)); CHECK(beyond.acquire(42,1000).code==p::Submit::Exhausted);
  auto c=config(); c.session_limit=3; p::Session high(c); CHECK(link(high,1,10,2,0,2000));
  auto h=high.acquire(42,2000); CHECK(h.code==p::Submit::Ok); auto o=send(high,2000); CHECK(control(o).session_id==3);
  CHECK(reply(high,o,boot,3,2,2001)); CHECK(high.acquire(42,2002).code==p::Submit::Exhausted);
  c=config(); c.session_seed=std::numeric_limits<uint32_t>::max()-1; c.session_limit=std::numeric_limits<uint32_t>::max();
  p::Session limit(c); CHECK(link(limit,1,10,0,0,3000)); auto last=limit.acquire(42,3000); CHECK(last.code==p::Submit::Ok);
  o=send(limit,3000); CHECK(control(o).session_id==std::numeric_limits<uint32_t>::max());
  CHECK(reply(limit,o,boot,control(o).session_id,2,3001)); CHECK(limit.acquire(42,3002).code==p::Submit::Exhausted);
}
static void test_revisions_and_leases() {
  for (bool transmit:{false,true}) {
    p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t old=0,next=0,lease=0;
    auto epoch=s.input_epoch(); CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,old)==p::Submit::Ok);
    auto first=send(s,1004); CHECK(reply(s,first,boot,h.session,0,1005));
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,2,200,200,epoch,1006,next)==p::Submit::Ok);
    CHECK(s.submit_lease(h.handle,1,200,epoch,1006,lease)==p::Submit::Ok);
    p::Outbound revision{}; CHECK(s.poll_outbound(1006,revision)); CHECK(control(revision).revision==2);
    CHECK(s.report_sent(revision.token,transmit,1006));
    CHECK(event(s,h.session,1,old,1,1,1,1007));
    p::EventNotice notice{}; CHECK(s.take_event(notice)); CHECK(notice.event.request_id==old && !notice.retired_input);
    CHECK(s.motion_locked() && s.input_epoch()!=epoch);
    CHECK(s.submit_lease(h.handle,1,200,epoch,1007,lease)==p::Submit::NotReady);
    auto stop=send(s,1007); CHECK(control(stop).operation==5);
    if (transmit) {
      CHECK(reply(s,revision,boot,h.session,5,1008)); p::ControlResult cr{};
      CHECK(s.take_control_result(h.handle,next,cr) && cr.result==5 && cr.response_status==p::Status::Rejected);
      CHECK(s.motion_locked() && s.stop_status()==p::StopStatus::Pending);
    }
  }
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t g=0,l=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,g)==p::Submit::Ok);
  auto first=send(s,1004); CHECK(reply(s,first,boot,h.session,0,1005));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,2,200,200,s.input_epoch(),1006,g)==p::Submit::Ok);
  p::Outbound offered{}; CHECK(s.poll_outbound(1006,offered)); CHECK(s.report_sent(offered.token,false,1006));
  CHECK(s.submit_lease(h.handle,1,200,s.input_epoch(),1007,l)==p::Submit::Ok);
  auto lease_out=send(s,1007); CHECK(control(lease_out).operation==4);
}
static void test_previous_terminal_after_revision_response() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
  auto epoch=s.input_epoch(); CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,id)==p::Submit::Ok);
  auto first=send(s,1004); CHECK(reply(s,first,boot,h.session,0,1005));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,2,200,200,epoch,1006,id)==p::Submit::Ok);
  auto second=send(s,1006); CHECK(reply(s,second,boot,h.session,0,1007));
  CHECK(event(s,h.session,1,first.request_id,1,1,1,1008));
  CHECK(s.motion_locked() && s.input_epoch()!=epoch && s.stop_status()==p::StopStatus::Pending);
  CHECK(control(send(s,1008)).operation==5);
}
static void test_control_results_and_late_response() {
  p::Session rejected(config()); CHECK(rejected.receive(peer,golden_link,sizeof(golden_link),1000));
  auto a=rejected.acquire(42,1000); auto open_out=send(rejected,1000); CHECK(reply(rejected,open_out,boot,1,99,1001));
  p::ControlResult c{}; CHECK(rejected.take_control_result(a.handle,open_out.request_id,c));
  CHECK(c.response_received && c.result==99 && c.response_status==p::Status::UnknownResult && c.handle==a.handle && c.session_id==1 && c.ref_seq==open_out.seq);
  CHECK(rejected.handle()==0 && !rejected.take_control_result(a.handle,open_out.request_id,c));
  p::Session s(config()); auto h=open(s); emit_all(s,1003);
  CHECK(s.release(h.handle,1004)==p::Submit::Ok); auto st=send(s,1004);
  CHECK(event(s,h.session,1,st.request_id,0,0,5,1005));
  CHECK(s.take_control_result(h.handle,st.request_id,c) && !c.response_received && c.stop_status==p::StopStatus::Stopped);
  auto ack=send(s,1005); CHECK(ack.type==w::Type::Response); auto close=send(s,1005); CHECK(control(close).operation==6);
  CHECK(reply(s,close,boot,h.session,0,1006) && s.handle()==0);
  CHECK(reply(s,st,boot,h.session,99,1007));
  CHECK(s.take_control_result(h.handle,st.request_id,c));
  CHECK(c.response_received && c.result==99 && c.response_status==p::Status::UnknownResult && c.stop_status==p::StopStatus::Stopped);
  CHECK(!reply(s,st,boot,h.session,0,1008) && s.handle()==0 && s.motion_locked());
  p::EventNotice e{}; CHECK(s.take_event(e) && e.event.request_id==st.request_id);
  CHECK(s.take_control_result(h.handle,close.request_id,c) && c.operation==w::ControlOperation::Close && c.result==0);
}
static void test_late_stop_recovery() {
  for (uint64_t timeout:{uint64_t(300),uint64_t(2000)}) {
    auto cfg=config(); cfg.stop_timeout_ms=timeout; p::Session s(cfg);
    CHECK(s.receive(peer,golden_link,sizeof(golden_link),1000)); auto h=s.acquire(42,1000); auto op=send(s,1000);
    CHECK(reply(s,op,boot,1,0,1001)); uint32_t id=0; CHECK(s.stop(h.handle,1002,id)==p::Submit::Ok); auto old=send(s,1002);
    uint16_t seq=1; uint64_t t=1002;
    if (timeout==2000) {
      while (t+200<1002+timeout) { t+=200; CHECK(link(s,++seq,static_cast<uint32_t>(123400+t-1000),1,1,t)); emit_all(s,t); }
    }
    t=1002+timeout; s.tick(t); CHECK(s.stop_status()==p::StopStatus::TimedOut);
    CHECK(event(s,1,1,id,0,0,5,t+1,1,boot,static_cast<uint32_t>(123400+t-1000)));
    p::EventNotice e{}; CHECK(s.take_event(e) && e.event.request_id==id && e.retired_input);
    CHECK(s.motion_locked());
    if (timeout==300) { CHECK(s.stop_status()==p::StopStatus::TimedOut); CHECK(link(s,2,123800,1,1,t+2)); }
    auto new_stop=drain_until(s,t+2,0x20,5); CHECK(new_stop.request_id!=old.request_id);
    CHECK(s.stop_status()==p::StopStatus::Pending && s.motion_locked());
    CHECK(event(s,1,2,new_stop.request_id,0,0,5,t+3,2,boot,static_cast<uint32_t>(123900+t-1002)));
    CHECK(s.stop_status()==p::StopStatus::Stopped);
  }
}
static void test_reference_and_link_guard() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t g=0,l=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,g)==p::Submit::Ok);
  auto goal=send(s,1004); CHECK(reply(s,goal,boot,h.session,0,1005)); auto epoch=s.input_epoch();
  CHECK(link(s,3,123600,h.session,h.session,1006,boot,5)); p::LinkReference ref{};
  CHECK(!s.link_reference(1006,ref) && s.motion_locked() && s.input_epoch()!=epoch);
  CHECK(s.submit_lease(h.handle,1,200,epoch,1006,l)==p::Submit::NotReady);
  for (bool is_imu:{false,true}) {
    p::Session t(config()); auto ht=open(t); emit_all(t,1003); auto before=t.input_epoch(); w::Frame f{};
    if (is_imu) {
      w::Imu v{}; v.boot_id=boot; v.state_ms=123510; v.reference_epoch=1; v.flags=0x4f;
      CHECK(w::pack(v,1,f)==w::Error::Ok && receive(t,f,1004)); v.reference_epoch=2; v.state_ms++;
      CHECK(w::pack(v,2,f)==w::Error::Ok && receive(t,f,1005));
    } else {
      w::Odom v{}; v.boot_id=boot; v.sample_ms=123510; v.continuity_epoch=1; v.valid_flags=3;
      CHECK(w::pack(v,1,f)==w::Error::Ok && receive(t,f,1004)); v.continuity_epoch=2; v.sample_ms++;
      CHECK(w::pack(v,2,f)==w::Error::Ok && receive(t,f,1005));
    }
    CHECK(t.handle()==0 && t.motion_locked() && t.input_epoch()!=before);
    CHECK(t.submit_lease(ht.handle,1,200,before,1006,l)==p::Submit::NotReady);
  }
}
static void test_old_session_event_after_loss() {
 p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
 CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,id)==p::Submit::Ok);
 auto g=send(s,1004); CHECK(reply(s,g,boot,h.session,0,1005)); CHECK(link(s,3,123600,h.session,0,1006));
 CHECK(s.handle()==0); CHECK(event(s,h.session,1,id,1,1,3,1007,1,boot,123600));
 auto ack=send(s,1007); CHECK(ack.type==w::Type::Response); p::EventNotice e{};
 CHECK(s.take_event(e) && e.retired_input && e.event.request_id==id && s.handle()==0 && s.motion_locked());
}
static void test_acknowledged_notice_survives_invalidation() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
  CHECK(s.stop(h.handle,1004,id)==p::Submit::Ok); send(s,1004);
  CHECK(event(s,h.session,1,id,0,0,5,1005)); auto ack=send(s,1005); CHECK(ack.type==w::Type::Response);
  CHECK(link(s,3,123600,h.session,0,1006) && s.handle()==0 && s.motion_locked());
  p::EventNotice n{}; CHECK(s.take_event(n) && n.event.request_id==id && n.event.event==5);
}
static void test_blocked_with_unsent_revision() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
  auto epoch=s.input_epoch(); CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,id)==p::Submit::Ok);
  auto old=send(s,1004); CHECK(reply(s,old,boot,h.session,0,1005));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,2,200,200,epoch,1006,id)==p::Submit::Ok);
  w::LinkState l{}; l.boot_id=boot; l.stamp_ms=123600; l.session_highwater=h.session; l.active_session=h.session; l.state=3; l.flags=15;
  w::Frame f{}; CHECK(w::pack(l,3,f)==w::Error::Ok && receive(s,f,1007));
  CHECK(s.motion_locked() && s.input_epoch()!=epoch && s.stop_status()==p::StopStatus::Pending);
  CHECK(control(send(s,1007)).operation==5);
}
static void test_all_control_rejections() {
  for (uint8_t code:{uint8_t(2),uint8_t(6),uint8_t(99)}) {
    const auto expected=code<=11 ? p::Status::Rejected : p::Status::UnknownResult;
    {
      p::Session s(config()); CHECK(s.receive(peer,golden_link,sizeof(golden_link),1000)); auto h=s.acquire(42,1000);
      auto o=send(s,1000); CHECK(reply(s,o,boot,1,code,1001)); p::ControlResult r{};
      CHECK(s.take_control_result(h.handle,o.request_id,r) && r.result==code && r.response_status==expected);
      CHECK(r.operation==w::ControlOperation::Open && r.handle==h.handle && r.boot_id==boot && r.session_id==1 && r.ref_seq==o.seq);
    }
    {
      p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
      CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,id)==p::Submit::Ok);
      auto o=send(s,1004); CHECK(reply(s,o,boot,h.session,code,1005)); p::ControlResult r{};
      CHECK(s.take_control_result(h.handle,id,r) && r.result==code && r.response_status==expected && r.operation==w::ControlOperation::DriveGoal);
      CHECK(s.motion_locked() && s.stop_status()==p::StopStatus::Pending);
    }
    {
      p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
      CHECK(s.stop(h.handle,1004,id)==p::Submit::Ok); auto o=send(s,1004); CHECK(reply(s,o,boot,h.session,code,1005));
      p::ControlResult r{}; CHECK(s.take_control_result(h.handle,id,r) && r.result==code && r.response_status==expected);
      CHECK(r.operation==w::ControlOperation::Stop && r.stop_status==p::StopStatus::Rejected && s.motion_locked());
    }
    {
      p::Session s(config()); auto h=open(s); emit_all(s,1003); CHECK(s.release(h.handle,1004)==p::Submit::Ok);
      auto st=send(s,1004); CHECK(reply(s,st,boot,h.session,0,1005)); p::ControlResult r{};
      CHECK(s.take_control_result(h.handle,st.request_id,r) && r.stop_status==p::StopStatus::Accepted);
      CHECK(event(s,h.session,1,st.request_id,0,0,5,1006));
      CHECK(s.take_control_result(h.handle,st.request_id,r) && r.stop_status==p::StopStatus::Stopped && r.response_received);
      CHECK(send(s,1006).type==w::Type::Response); auto o=send(s,1006); CHECK(control(o).operation==6);
      CHECK(reply(s,o,boot,h.session,code,1007));
      CHECK(s.take_control_result(h.handle,o.request_id,r) && r.result==code && r.response_status==expected && r.operation==w::ControlOperation::Close);
      CHECK(s.release_status()==p::ReleaseStatus::Unknown && s.motion_locked());
    }
  }
}
static void test_moving_link_and_open_readiness() {
  p::Session idle(config());
  CHECK(link(idle,1,123400,0,0,1000,boot,6));
  CHECK(idle.acquire(42,1000).code==p::Submit::NotReady);
  CHECK(link(idle,2,123500,0,0,1001,boot,7));
  CHECK(idle.acquire(42,1001).code==p::Submit::Ok);

  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t goal=0,lease=0;
  const auto epoch=s.input_epoch();
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,goal)==p::Submit::Ok);
  auto out=send(s,1004); CHECK(reply(s,out,boot,h.session,0,1005));
  CHECK(link(s,3,123600,h.session,h.session,1006,boot,6));
  p::LinkReference ref{}; CHECK(s.link_reference(1006,ref));
  CHECK(!s.motion_locked() && s.input_epoch()==epoch && s.stop_status()==p::StopStatus::None);
  CHECK(s.submit_lease(h.handle,1,200,epoch,1007,lease)==p::Submit::Ok);
  CHECK(control(send(s,1007)).operation==4);
  for (uint8_t missing:{uint8_t(3),uint8_t(5)}) {
    p::Session t(config()); auto ht=open(t); emit_all(t,1003); uint32_t id=0;
    const auto before=t.input_epoch();
    CHECK(t.submit_goal(ht.handle,w::ControlOperation::DriveGoal,1,1,100,200,before,1004,id)==p::Submit::Ok);
    auto g=send(t,1004); CHECK(reply(t,g,boot,ht.session,0,1005));
    CHECK(link(t,3,123600,ht.session,ht.session,1006,boot,missing));
    CHECK(t.motion_locked() && t.input_epoch()!=before && t.stop_status()==p::StopStatus::Pending);
    CHECK(t.submit_lease(ht.handle,1,200,before,1006,id)==p::Submit::NotReady);
    CHECK(control(send(t,1006)).operation==5);
  }
  p::Session fault(config()); auto hf=open(fault); const auto before=fault.input_epoch();
  CHECK(link(fault,3,123600,hf.session,hf.session,1004,boot,0x16));
  CHECK(fault.handle()==0 && fault.motion_locked() && fault.input_epoch()!=before);
}
static void test_natural_reached_keeps_only_the_original_press() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t first=0,second=0;
  const auto press_epoch=s.input_epoch();
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,press_epoch,1004,first)==p::Submit::Ok);
  auto g=send(s,1004); CHECK(reply(s,g,boot,h.session,0,1005));
  CHECK(event(s,h.session,1,first,1,1,1,1006,1,boot,123650)); p::EventNotice n{};
  CHECK(s.take_event(n) && !n.retired_input && n.input_epoch==press_epoch);
  CHECK(s.input_epoch()==press_epoch && !s.motion_locked());
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,press_epoch,1006,second)==p::Submit::NotReady);
  p::Outbound ack{}; CHECK(s.poll_outbound(1006,ack) && ack.type==w::Type::Response);
  CHECK(s.report_sent(ack.token,false,1006));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,press_epoch,1006,second)==p::Submit::NotReady);
  ack=send(s,1006); CHECK(ack.type==w::Type::Response);
  CHECK(link(s,3,123600,h.session,h.session,1007,boot,6));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,press_epoch,1007,second)==p::Submit::NotReady);
  CHECK(link(s,4,123620,h.session,h.session,1008,boot,7));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,press_epoch,1008,second)==p::Submit::NotReady);
  CHECK(link(s,5,123700,h.session,h.session,1008,boot,7));
  p::Outbound none{}; CHECK(!s.poll_outbound(1008,none)); // core does not auto-submit
  CHECK(s.submit_goal(h.handle,w::ControlOperation::TurnGoal,2,1,100,200,press_epoch,1008,second)==p::Submit::Invalid);
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,-100,200,press_epoch,1008,second)==p::Submit::Invalid);
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,press_epoch,1008,second)==p::Submit::Ok);
  auto continuation=send(s,1008); CHECK(continuation.request_id==second && control(continuation).action_id==2);
  CHECK(reply(s,continuation,boot,h.session,0,1009));

  uint32_t stop=0; CHECK(s.stop(h.handle,1010,stop)==p::Submit::Ok); send(s,1010);
  CHECK(s.input_epoch()!=press_epoch && s.motion_locked());
  CHECK(event(s,h.session,2,stop,0,0,5,1011,2,boot,123800));
  CHECK(s.stop_status()==p::StopStatus::Stopped);
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,3,1,100,200,press_epoch,1012,second)==p::Submit::NotReady);
  CHECK(s.submit_lease(h.handle,2,200,press_epoch,1012,second)==p::Submit::NotReady);
}
static void test_old_cancel_cannot_retire_new_action() {
  for (bool goal_reply_first:{false,true}) for (bool stop_reply_first:{false,true})
    for (bool new_goal_sent:{false,true}) {
      p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t first=0,stop=0,second=0;
      const auto old_epoch=s.input_epoch();
      CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,old_epoch,1004,first)==p::Submit::Ok);
      auto g1=send(s,1004); if (goal_reply_first) CHECK(reply(s,g1,boot,h.session,0,1005));
      CHECK(s.stop(h.handle,1006,stop)==p::Submit::Ok); auto st=send(s,1006);
      if (stop_reply_first) CHECK(reply(s,st,boot,h.session,0,1006));
      CHECK(event(s,h.session,1,stop,0,0,5,1007));
      p::EventNotice n{}; CHECK(s.take_event(n) && n.event.event==5);
      CHECK(send(s,1007).type==w::Type::Response);
      const auto new_epoch=s.input_epoch(); CHECK(new_epoch!=old_epoch); // synthetic new press
      CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,old_epoch,1008,second)==p::Submit::NotReady);
      CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,new_epoch,1008,second)==p::Submit::Ok);
      p::Outbound g2{}; if (new_goal_sent) g2=send(s,1008);
      CHECK(event(s,h.session,2,first,1,1,4,1009));
      CHECK(s.take_event(n) && n.retired_input && n.event.request_id==first);
      CHECK(n.input_epoch==(goal_reply_first ? old_epoch : 0));
      CHECK(s.input_epoch()==new_epoch && !s.motion_locked() && s.stop_status()==p::StopStatus::Stopped);
      CHECK(s.goal_status()==(new_goal_sent ? p::Status::Sent : p::Status::Queued));
      if (!goal_reply_first) CHECK(reply(s,g1,boot,h.session,0,1009));
      if (!stop_reply_first) CHECK(reply(s,st,boot,h.session,0,1009));
      CHECK(send(s,1009).type==w::Type::Response); // ACK old CANCELLED first
      if (!new_goal_sent) g2=send(s,1010);
      CHECK(g2.request_id==second && control(g2).action_id==2);
      CHECK(reply(s,g2,boot,h.session,0,1011));
      uint32_t lease=0; CHECK(s.submit_lease(h.handle,2,200,new_epoch,1012,lease)==p::Submit::Ok);
      CHECK(control(send(s,1012)).operation==4);
      CHECK(event(s,h.session,2,first,1,1,4,1013,3));
      CHECK(!s.take_event(n) && s.input_epoch()==new_epoch && !s.motion_locked());
    }
}
static void test_reached_does_not_revive_revoked_input() {
  for (int cause=0;cause<3;++cause) {
    p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t goal=0,id=0;
    const auto epoch=s.input_epoch();
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,goal)==p::Submit::Ok);
    auto g=send(s,1004); CHECK(reply(s,g,boot,h.session,0,1005));
    CHECK(event(s,h.session,1,goal,1,1,1,1006)); CHECK(send(s,1006).type==w::Type::Response);
    if (cause==0) {
      // Simulate the future owner receiving release/focus loss/conflict/expiry.
      // This test does not implement a web-input timer.
      CHECK(s.stop(h.handle,1007,id)==p::Submit::Ok); send(s,1007);
      CHECK(event(s,h.session,2,id,0,0,5,1008)); CHECK(s.stop_status()==p::StopStatus::Stopped);
    } else if (cause==1) {
      w::LinkState l{}; l.boot_id=boot; l.stamp_ms=123600; l.session_highwater=h.session;
      l.active_session=h.session; l.state=3; l.flags=15; w::Frame f{};
      CHECK(w::pack(l,3,f)==w::Error::Ok && receive(s,f,1007));
      CHECK(link(s,4,123700,h.session,h.session,1008));
    } else {
      s.tick(1603); CHECK(s.handle()==0);
    }
    CHECK(s.input_epoch()!=epoch);
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,cause==2 ? 1603 : 1009,id)==p::Submit::NotReady);
    CHECK(s.submit_lease(h.handle,1,200,epoch,cause==2 ? 1603 : 1009,id)==p::Submit::NotReady);
  }
}
static void test_new_action_lease_binding() {
  for (bool after_stop:{false,true}) {
    p::Session s(config()); auto h=open(s); emit_all(s,1003);
    uint32_t old_goal=0,stop_id=0,new_goal=0,lease_id=0;
    const auto old_epoch=s.input_epoch();
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,old_epoch,1004,old_goal)==p::Submit::Ok);
    auto first=send(s,1004); CHECK(reply(s,first,boot,h.session,0,1005));
    if (after_stop) {
      CHECK(s.stop(h.handle,1006,stop_id)==p::Submit::Ok); send(s,1006);
      CHECK(event(s,h.session,1,stop_id,0,0,5,1007));
      p::EventNotice stopped{}; CHECK(s.take_event(stopped) && stopped.event.event==5);
      CHECK(send(s,1007).type==w::Type::Response);
    } else {
      CHECK(event(s,h.session,1,old_goal,1,1,1,1007));
      p::EventNotice reached{}; CHECK(s.take_event(reached) && !reached.retired_input);
      CHECK(send(s,1007).type==w::Type::Response);
    }
    CHECK(link(s,3,123600,h.session,h.session,1008));
    const auto epoch=s.input_epoch(); CHECK(after_stop ? epoch!=old_epoch : epoch==old_epoch);
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,1009,new_goal)==p::Submit::Ok);
    CHECK(s.submit_lease(h.handle,2,200,epoch,1009,lease_id)==p::Submit::NotReady);
    CHECK(s.submit_lease(h.handle,1,200,epoch,1009,lease_id)==p::Submit::Invalid);
    p::Outbound queued{}; CHECK(s.poll_outbound(1010,queued) && control(queued).action_id==2);
    CHECK(s.report_sent(queued.token,false,1010));
    CHECK(s.submit_lease(h.handle,2,200,epoch,1011,lease_id)==p::Submit::NotReady);
    CHECK(s.submit_lease(h.handle,1,200,epoch,1011,lease_id)==p::Submit::Invalid);
    p::Outbound no_old{}; CHECK(!s.poll_outbound(1011,no_old));
    p::Outbound resent{}; bool found=false;
    for(int n=0;n<4;++n) {
      CHECK(s.poll_outbound(1110,resent));
      if (control(resent).operation==2) { CHECK(s.report_sent(resent.token,true,1110)); found=true; break; }
      CHECK(control(resent).operation==7 && s.report_sent(resent.token,true,1110));
    }
    CHECK(found && control(resent).action_id==2 && resent.request_id==new_goal);
    CHECK(s.submit_lease(h.handle,1,200,epoch,1111,lease_id)==p::Submit::Invalid);
    CHECK(s.submit_lease(h.handle,2,200,epoch,1111,lease_id)==p::Submit::Ok);
    auto lease=send(s,1111); CHECK(control(lease).operation==4 && control(lease).action_id==2);
    if (after_stop) {
      CHECK(event(s,h.session,2,old_goal,1,1,4,1112,2));
      p::EventNotice old{}; CHECK(s.take_event(old) && old.retired_input && old.input_epoch==old_epoch);
      CHECK(s.input_epoch()==epoch && !s.motion_locked());
      CHECK(send(s,1112).type==w::Type::Response);
      CHECK(s.submit_lease(h.handle,2,200,epoch,1113,lease_id)==p::Submit::Ok);
      CHECK(control(send(s,1113)).action_id==2);
    }
    CHECK(reply(s,resent,boot,h.session,0,1114));
    CHECK(s.submit_lease(h.handle,2,200,epoch,1115,lease_id)==p::Submit::Ok);
    CHECK(control(send(s,1115)).action_id==2);
  }
}
static void test_same_action_unsent_revision_still_leases() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0,lease=0;
  const auto epoch=s.input_epoch();
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,id)==p::Submit::Ok);
  auto first=send(s,1004); CHECK(reply(s,first,boot,h.session,0,1005));
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,2,200,200,epoch,1006,id)==p::Submit::Ok);
  CHECK(s.submit_lease(h.handle,1,200,epoch,1006,lease)==p::Submit::Ok);
  p::Outbound revision{}; CHECK(s.poll_outbound(1006,revision) && control(revision).revision==2);
  CHECK(s.report_sent(revision.token,false,1006));
  auto before=send(s,1007); CHECK(control(before).operation==4 && control(before).action_id==1);
  CHECK(s.submit_lease(h.handle,1,200,epoch,1008,lease)==p::Submit::Ok);
  CHECK(control(send(s,1008)).action_id==1);
}
static void test_new_action_rejected_or_timed_out_stops_lease() {
  for (bool timed_out:{false,true}) {
    auto cfg=config(); cfg.reply_timeout_ms=100; p::Session s(cfg); auto h=open(s); emit_all(s,1003);
    uint32_t first_id=0,second_id=0,lease_id=0; const auto epoch=s.input_epoch();
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,first_id)==p::Submit::Ok);
    auto first=send(s,1004); CHECK(reply(s,first,boot,h.session,0,1005));
    CHECK(event(s,h.session,1,first_id,1,1,1,1006)); CHECK(send(s,1006).type==w::Type::Response);
    CHECK(link(s,3,123600,h.session,h.session,1007));
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,1008,second_id)==p::Submit::Ok);
    auto second=send(s,1008);
    if (timed_out) s.tick(1108); else CHECK(reply(s,second,boot,h.session,3,1009));
    const auto now=timed_out?1108u:1009u;
    CHECK(s.motion_locked() && s.input_epoch()!=epoch && s.stop_status()==p::StopStatus::Pending);
    CHECK(s.submit_lease(h.handle,2,200,epoch,now,lease_id)==p::Submit::NotReady);
    CHECK(control(send(s,now)).operation==5);
    p::ControlResult r{}; CHECK(s.take_control_result(h.handle,second_id,r));
    CHECK(timed_out ? r.status==p::Status::TimedOut : r.response_status==p::Status::Rejected);
  }
}
static void test_control_ledger_pressure() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); const auto epoch=s.input_epoch();
  std::vector<uint32_t> ids{1};
  for (uint32_t revision=1;revision<=31;++revision) {
    uint32_t id=0; const auto t=1003+revision;
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,revision,100+revision,200,epoch,t,id)==p::Submit::Ok);
    auto g=send(s,t); CHECK(g.request_id==id && reply(s,g,boot,h.session,0,t)); ids.push_back(id);
  }
  uint32_t lease=0; CHECK(s.submit_lease(h.handle,1,200,epoch,1035,lease)==p::Submit::Ok);
  p::Outbound prepared{}; CHECK(s.poll_outbound(1035,prepared)); CHECK(control(prepared).operation==4);
  uint32_t stop=0; CHECK(s.stop(h.handle,1036,stop)==p::Submit::Ok);
  CHECK(s.control_result_overflowed() && s.motion_locked() && !s.report_sent(prepared.token,true,1036));
  auto out=send(s,1036); CHECK(control(out).operation==5 && out.request_id==stop);
  CHECK(!reply(s,out,boot,h.session,0,1037)); // explicitly reported ledger overflow
  CHECK(event(s,h.session,1,stop,0,0,5,1038));
  CHECK(s.stop_status()==p::StopStatus::Stopped && s.motion_locked());
  p::ControlResult result{}; for(auto id:ids) CHECK(s.take_control_result(h.handle,id,result));
  CHECK(s.submit_lease(h.handle,1,200,epoch,1039,lease)==p::Submit::NotReady);
}

// A LINK stamped in the same millisecond as REACHED cannot establish
// post-event stopped evidence, regardless of packet arrival order.
static void test_reached_requires_strictly_newer_link() {
  for(bool link_before_event:{false,true}) {
    p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t first=0,second=0;
    const auto epoch=s.input_epoch();
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,first)==p::Submit::Ok);
    auto goal=send(s,1004); CHECK(reply(s,goal,boot,h.session,0,1005));
    if(link_before_event) CHECK(link(s,3,123650,h.session,h.session,1006));
    CHECK(event(s,h.session,1,first,1,1,1,1006,1,boot,123650));
    if(!link_before_event) CHECK(link(s,3,123650,h.session,h.session,1006));
    p::EventNotice notice{}; CHECK(s.take_event(notice) && !notice.retired_input);
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,1006,second)==p::Submit::NotReady);
    auto ack=send(s,1006); CHECK(ack.type==w::Type::Response);
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,1006,second)==p::Submit::NotReady);
    CHECK(link(s,4,123651,h.session,h.session,1007));
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,1007,second)==p::Submit::Ok);
  }
  // Both event and post-event LINK are in the same boot; the half-range
  // comparison must accept a genuinely newer timestamp across uint32 wrap.
  p::Session s(config());
  CHECK(link(s,1,0xffffffd0u,0,0,1000));
  auto acquired=s.acquire(42,1000); CHECK(acquired.code==p::Submit::Ok);
  auto opening=send(s,1000); auto sid=control(opening).session_id;
  CHECK(reply(s,opening,boot,sid,0,1001)); CHECK(link(s,2,0xffffffe0u,sid,sid,1002));
  emit_all(s,1003); uint32_t first=0,second=0; auto epoch=s.input_epoch();
  CHECK(s.submit_goal(acquired.handle,w::ControlOperation::TurnGoal,1,1,100,200,epoch,1004,first)==p::Submit::Ok);
  auto goal=send(s,1004); CHECK(reply(s,goal,boot,sid,0,1005));
  CHECK(event(s,sid,1,first,1,1,1,1006,1,boot,0xfffffff0u));
  CHECK(link(s,3,0xffffffefu,sid,sid,1006));
  p::EventNotice notice{}; CHECK(s.take_event(notice) && !notice.retired_input);
  auto ack=send(s,1006); CHECK(ack.type==w::Type::Response);
  CHECK(s.submit_goal(acquired.handle,w::ControlOperation::TurnGoal,2,1,100,200,epoch,1006,second)==p::Submit::NotReady);
  CHECK(link(s,4,0xfffffff0u,sid,sid,1007));
  CHECK(s.submit_goal(acquired.handle,w::ControlOperation::TurnGoal,2,1,100,200,epoch,1007,second)==p::Submit::NotReady);
  CHECK(link(s,5,0x00000005u,sid,sid,1008));
  CHECK(s.submit_goal(acquired.handle,w::ControlOperation::TurnGoal,2,1,100,200,epoch,1008,second)==p::Submit::Ok);
}

static void test_stale_stop_reports_exact_diagnostic_rejection() {
  p::Session s(config()); auto active=open(s); emit_all(s,1003);
  uint32_t id=0; CHECK(s.stop(active.handle,1004,id)==p::Submit::Ok);
  drain_until(s,1004,0x20,5);
  p::LinkReference link_reference{};
  CHECK(s.link_reference(1004,link_reference));
  const auto reference=link_reference.stamp_ms;
  CHECK(event(s,active.session,1,id,0,0,5,1005,1,boot,reference-1));
  p::EventNotice notice{};
  CHECK(s.take_event(notice) && notice.retired_input);
  CHECK(notice.stop_match_rejection &&
        std::string(notice.stop_match_rejection)=="mcu_stamp_before_stop_reference");
  CHECK(s.stop_status()==p::StopStatus::Pending);
  CHECK(event(s,active.session,2,id,0,0,5,1006,2,boot,reference));
  CHECK(s.take_event(notice) && !notice.retired_input && !notice.stop_match_rejection);
  CHECK(s.stop_status()==p::StopStatus::Stopped);
}

int main() { try {
  test_stale_stop_reports_exact_diagnostic_rejection();
  CHECK(reproduce("stopped",false,false)); CHECK(reproduce("stopped",true,false));
  CHECK(reproduce("timedout",false,false)); CHECK(reproduce("unconfirmed",false,false));
  CHECK(reproduce("stopped",false,true)); CHECK(reproduce_old_pending_after_loss());
  test_session_reservations(); test_revisions_and_leases(); test_previous_terminal_after_revision_response(); test_control_results_and_late_response();
  test_late_stop_recovery(); test_reference_and_link_guard(); test_old_session_event_after_loss(); test_acknowledged_notice_survives_invalidation(); test_blocked_with_unsent_revision(); test_all_control_rejections(); test_moving_link_and_open_readiness(); test_natural_reached_keeps_only_the_original_press(); test_reached_requires_strictly_newer_link(); test_old_cancel_cannot_retire_new_action(); test_reached_does_not_revive_revoked_input(); test_new_action_lease_binding(); test_same_action_unsent_revision_still_leases(); test_new_action_rejected_or_timed_out_stops_lease(); test_control_ledger_pressure();
  std::cout<<"SESSION REGRESSIONS PASS\n"; return 0;
 } catch(const std::exception &e) { std::cerr<<"SESSION REGRESSIONS FAIL "<<e.what()<<"\n"; return 1; } }
