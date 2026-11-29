#define main session_unit_main_for_store
#include "test_p6_session.cpp"
#undef main
extern "C" {
#include "event_store.h"
#include "stop_transaction.h"
}
#include <set>

struct McuStore {
  EventStore_t store{}; EventSlot_t slots[10]{}; StopTransaction_t stop{}; ControlOrder_t order{};
  McuStore() { CHECK(EventStore_Init(&store,boot,slots,8,2,60000)); StopTransaction_Init(&stop); CHECK(ControlOrder_Init(&order,1)); }
  unsigned occupied() const { unsigned n=0; for (auto &s:slots) n+=s.phase!=EVENT_SLOT_FREE; return n; }
  ControlEvent_t stopped(uint32_t session,uint32_t request,uint32_t time) {
    CHECK(StopTransaction_Start(&stop,&order,&store,session,request,time,500)==STOP_ACCEPTED);
    CHECK(StopTransaction_Update(&stop,&store,time+100,1));
    for (auto &s:slots) if(s.phase==EVENT_SLOT_PUBLISHED && s.value.request_id==request) return s.value;
    throw std::runtime_error("missing synthetic stop event");
  }
  ControlEvent_t action(uint32_t session,uint32_t request,uint32_t stamp) {
    ControlEvent_t v{}; v.session_id=session; v.event_id=EventStore_Reserve(&store,session,EVENT_RESOURCE_ACTION);
    CHECK(v.event_id); v.request_id=request; v.action_id=request; v.revision=1; v.stamp_ms=stamp; v.event=3;
    CHECK(EventStore_Publish(&store,&v)); return v;
  }
  bool deliver(p::Session &s,const ControlEvent_t &v,uint64_t now,uint16_t seq=1) {
    return event(s,v.session_id,v.event_id,v.request_id,v.action_id,v.revision,v.event,now,seq,boot,v.stamp_ms);
  }
  void ack(p::Session &s,const ControlEvent_t &v,uint64_t now) {
    for(int k=0;k<20;++k) {
      auto o=send(s,now); if(o.type!=w::Type::Response) continue;
      auto f=hostframe(o); w::Response r{}; CHECK(w::unpack(f,w::Direction::HostToMcu,r)==w::Error::Ok);
      CHECK(r.boot_id==boot && r.session_id==v.session_id && r.reply_id==v.event_id && r.ref_type==0x22);
      CHECK(EventStore_Ack(&store,r.boot_id,r.session_id,r.reply_id)); return;
    }
    throw std::runtime_error("ACK missing");
  }
};
static void test_pressure_and_recovery() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); McuStore m; std::set<uint32_t> consumed;
  for(uint32_t i=0;i<16;++i) {
    const uint64_t now=1010+i*125; const uint32_t stamp=123600+i*125;
    CHECK(link(s,static_cast<uint16_t>(3+i),stamp,h.session,h.session,now)); emit_all(s,now);
    uint32_t id=0; CHECK(s.stop(h.handle,now,id)==p::Submit::Ok); auto out=send(s,now); CHECK(out.request_id==id);
    auto ev=m.stopped(h.session,id,stamp); CHECK(m.deliver(s,ev,now+100)); m.ack(s,ev,now+100); CHECK(m.occupied()==0);
  }
  const uint64_t now=3010; const uint32_t stamp=125600;
  CHECK(link(s,19,stamp,h.session,h.session,now)); emit_all(s,now);
  ControlEvent_t actions[8]{}; for(unsigned i=0;i<8;++i) actions[i]=m.action(h.session,900+i,stamp);
  uint32_t id=0; CHECK(s.stop(h.handle,now,id)==p::Submit::Ok); CHECK(control(send(s,now)).operation==5);
  auto current=m.stopped(h.session,id,stamp); auto extra=m.stopped(h.session,id+1,stamp+1);
  CHECK(m.occupied()==10 && !EventStore_Reserve(&m.store,h.session,EVENT_RESOURCE_ACTION));
  CHECK(StopTransaction_Start(&m.stop,&m.order,&m.store,h.session,id+2,stamp+2,500)==STOP_NO_RESOURCE);
  CHECK(m.stop.withdraw_request_id==id+2 && m.stop.motion_interlocked==1);
  for(auto &v:actions) CHECK(!m.deliver(s,v,now+100));
  CHECK(!m.deliver(s,current,now+100)); CHECK(!m.deliver(s,extra,now+100));
  CHECK(s.event_overflowed() && s.motion_locked() && s.stop_status()==p::StopStatus::Pending);
  p::Outbound pending{}; CHECK(s.poll_outbound(now+100,pending)); CHECK(control(pending).operation==5);
  CHECK(s.report_sent(pending.token,true,now+100));
  for (int i=0;i<20;++i) { p::Outbound o; if (!s.poll_outbound(now+100,o)) break; CHECK(o.type!=w::Type::Response); CHECK(s.report_sent(o.token,true,now+100)); }
  p::EventNotice n{}; CHECK(s.take_event(n)); consumed.insert(n.event.event_id);
  CHECK(m.deliver(s,current,now+101,2)); CHECK(s.stop_status()==p::StopStatus::Stopped && s.motion_locked());
  m.ack(s,current,now+101); CHECK(!EventStore_Ack(&m.store,boot,h.session,current.event_id));
  CHECK(m.occupied()==9);
  auto fresh=m.stopped(h.session,id+3,stamp+3); CHECK(m.occupied()==10);
  auto drain_then_deliver=[&](const ControlEvent_t &v) {
    CHECK(s.take_event(n)); consumed.insert(n.event.event_id);
    CHECK(m.deliver(s,v,now+102,3)); m.ack(s,v,now+102);
  };
  drain_then_deliver(fresh);
  for (auto &v:actions) drain_then_deliver(v);
  drain_then_deliver(extra);
  CHECK(m.occupied()==0);
  while(s.take_event(n)) consumed.insert(n.event.event_id);
  CHECK(consumed.size()==27 && consumed.count(current.event_id) && consumed.count(fresh.event_id));
  CHECK(s.motion_locked() && s.event_overflowed());
  std::cout<<"RC1 8+2: 16 ACKed retained, 10 MCU slots occupied, full queue sent no ACK; STOP withdraw on NO_RESOURCE; drain/retry released all slots, 27 facts retained, sticky host lock\n";
}
static void test_uncertain_old_event_releases_slot() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); McuStore m;
  auto old=m.action(h.session,500,123500);
  for(int i=0;i<65;++i) { auto id=EventStore_Reserve(&m.store,h.session,EVENT_RESOURCE_ACTION); CHECK(id); CHECK(EventStore_Abandon(&m.store,h.session,id)); }
  auto fresh=m.action(h.session,501,123500); CHECK(fresh.event_id-old.event_id>64);
  CHECK(m.deliver(s,fresh,1004)); m.ack(s,fresh,1004); p::EventNotice n{}; CHECK(s.take_event(n) && !n.identity_uncertain);
  CHECK(m.deliver(s,old,1005)); CHECK(s.take_event(n) && n.identity_uncertain && n.retired_input && n.event.event_id==old.event_id);
  m.ack(s,old,1005); CHECK(m.occupied()==0 && s.handle()==h.handle);
  std::cout<<"RC1 old beyond dedup window: recorded as uncertain historical before ACK; slot released without changing authority\n";
}
int main() { try {test_pressure_and_recovery(); test_uncertain_old_event_releases_slot(); std::cout<<"MCU EVENT STORE REGRESSION PASS\n"; return 0;}
catch(const std::exception &e) {std::cerr<<"MCU EVENT STORE REGRESSION FAIL "<<e.what()<<"\n"; return 1;} }
