#include "washbot_base_driver/p6_session.hpp"
#include <algorithm>
#include <array>
#include <cstdint>
#include <exception>
#include <iostream>
#include <iomanip>
#include <memory>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace p = washbot_base_driver::p6_session;
namespace w = washbot_base_driver::protocol6_rc1;

namespace washbot_base_driver::p6_session::test_support {
class SessionHarness {
 public:
  static std::unique_ptr<Session> simulated(const Config &c) {
    if (!(c.mcu == Endpoint{{127,0,0,2},32001})) throw std::runtime_error("not the isolated simulator");
    std::array<Rule,8> rules{};
    rules[0] = {42, wire::Type::Spray};
    rules[1] = {42, wire::Type::Camera};
    return std::unique_ptr<Session>(new Session(c, rules));
  }
  static std::unique_ptr<Session> with_request_floors(const Config &c,
      const std::array<uint32_t,3> &floors) {
    if (!(c.mcu == Endpoint{{127,0,0,2},32001})) throw std::runtime_error("not the isolated simulator");
    std::array<Rule,8> rules{};
    rules[0] = {42, wire::Type::Spray}; rules[1] = {42, wire::Type::Camera};
    return std::unique_ptr<Session>(new Session(c,rules,floors));
  }
};
}
#define CHECK(x) do { if (!(x)) throw std::runtime_error(std::string(#x) + " at line " + std::to_string(__LINE__)); } while (0)
static constexpr uint64_t boot = 0x0102030405060708ULL;
static const p::Endpoint peer{{127,0,0,2},32001};
static const uint8_t golden_link[] = {
  0xaa,0x55,0x06,0x23,0x01,0x00,0x18,0x00,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
  0x08,0xe2,0x01,0x00,0,0,0,0,0,0,0,0,0x01,0x07,0,0,0x34,0x41
};
static p::Config config() { p::Config c; c.mcu=peer; c.stop_timeout_ms=300; c.handle_seed=123000; c.handle_limit=124000; c.session_limit=std::numeric_limits<uint32_t>::max(); c.camera_workflows[0]=42; return c; }
static std::vector<uint8_t> bytes(const w::Frame &frame, w::Direction direction) {
  std::vector<uint8_t> result; CHECK(w::encode_envelope(frame,direction,result)==w::Error::Ok); return result;
}
static bool receive(p::Session &s,const w::Frame &f,uint64_t now,p::Endpoint source=peer) {
  auto b=bytes(f,w::Direction::McuToHost); return s.receive(source,b.data(),b.size(),now);
}
static bool link(p::Session &s,uint16_t seq,uint32_t stamp,uint32_t high,uint32_t active,uint64_t now,uint64_t id=boot,uint8_t flags=7) {
  w::LinkState l; l.boot_id=id; l.stamp_ms=stamp; l.session_highwater=high; l.active_session=active;
  l.state=active?2:1; l.flags=flags; w::Frame f; CHECK(w::pack(l,seq,f)==w::Error::Ok); return receive(s,f,now);
}
static p::Outbound send(p::Session &s,uint64_t now) {
  p::Outbound o; CHECK(s.poll_outbound(now,o)); CHECK(s.report_sent(o.token,true,now)); return o;
}
static w::Frame hostframe(const p::Outbound &o) {
  w::Frame f; CHECK(w::decode_envelope(o.bytes.data(),o.bytes.size(),w::Direction::HostToMcu,f)==w::Error::Ok); return f;
}
static w::Control control(const p::Outbound &o) { auto f=hostframe(o); w::Control c; CHECK(w::unpack(f,c)==w::Error::Ok); return c; }
static bool reply(p::Session &s,const p::Outbound &o,uint64_t bid,uint32_t sid,uint8_t result,uint64_t now,uint16_t refseq=0xffff) {
  w::Response r; r.boot_id=bid; r.session_id=sid; r.reply_id=o.request_id; r.ref_seq=refseq==0xffff?o.seq:refseq;
  r.ref_type=static_cast<uint8_t>(o.type); r.ref_op=o.type==w::Type::Control?control(o).operation:0; r.result=result;
  w::Frame f; CHECK(w::pack(r,1,w::Direction::McuToHost,f)==w::Error::Ok); return receive(s,f,now);
}
static bool event(p::Session &s,uint32_t sid,uint32_t event_id,uint32_t req,uint32_t action,uint32_t revision,uint8_t kind,uint64_t now,uint16_t seq=1,uint64_t id=boot,uint32_t stamp=123500) {
  w::Event e; e.boot_id=id; e.session_id=sid; e.event_id=event_id; e.request_id=req;
  e.action_id=action; e.revision=revision; e.stamp_ms=stamp; e.event=kind; e.reason=kind==6?7:0;
  w::Frame f; CHECK(w::pack(e,seq,f)==w::Error::Ok); return receive(s,f,now);
}
struct Opened { uint64_t handle{}; uint32_t session{}; };
static Opened open(p::Session &s,uint64_t now=1000) {
  CHECK(s.receive(peer,golden_link,sizeof(golden_link),now));
  auto a=s.acquire(42,now); CHECK(a.code==p::Submit::Ok); CHECK(a.handle);
  CHECK(s.phase()==p::Phase::Opening); auto out=send(s,now);
  auto c=control(out); CHECK(c.operation==1); CHECK(c.boot_id==boot); CHECK(c.session_id==1);
  CHECK(reply(s,out,boot,c.session_id,0,now+1)); CHECK(s.phase()==p::Phase::Active);
  CHECK(link(s,2,123500,c.session_id,c.session_id,now+2));
  return {a.handle,c.session_id};
}
static void emit_all(p::Session &s,uint64_t now) {
  for(int i=0;i<30;++i) { p::Outbound o; if(!s.poll_outbound(now,o)) return; CHECK(s.report_sent(o.token,true,now)); }
  throw std::runtime_error("unbounded outgoing scheduler");
}
static void test_open_replay_rejection_and_source() {
  p::Session s(config());
  auto bad=peer; bad.port++; CHECK(!s.receive(bad,golden_link,sizeof(golden_link),1000));
  std::vector<uint8_t> corrupt(golden_link,golden_link+sizeof(golden_link)); corrupt[20]^=1;
  CHECK(!s.receive(peer,corrupt.data(),corrupt.size(),1000)); CHECK(s.phase()==p::Phase::NoLink);
  CHECK(s.receive(peer,golden_link,sizeof(golden_link),1000)); p::LinkReference ref;
  CHECK(s.link_reference(1000,ref)); CHECK(ref.boot_id==boot && ref.stamp_ms==123400 && ref.received_steady_ms==1000);
  auto first=s.acquire(42,1000); CHECK(first.code==p::Submit::Ok); CHECK(s.acquire(43,1000).code==p::Submit::Busy);
  auto o=send(s,1000); auto initial=control(o); CHECK(initial.session_id==1 && initial.request_id==1);
  CHECK(s.phase()==p::Phase::Opening); auto retried=send(s,1100);
  CHECK(retried.bytes==o.bytes && retried.request_id==o.request_id);
  CHECK(!reply(s,o,boot,1,0,1101,static_cast<uint16_t>(o.seq+1))); CHECK(s.phase()==p::Phase::Opening);
  CHECK(reply(s,o,boot,1,3,1102)); CHECK(s.phase()!=p::Phase::Active);
  auto second=s.acquire(42,1103); CHECK(second.code==p::Submit::Ok); auto n=send(s,1103); auto c=control(n);
  CHECK(c.session_id>initial.session_id); CHECK(second.handle!=first.handle);
  CHECK(!reply(s,o,boot,1,0,1104)); CHECK(s.phase()==p::Phase::Opening);
  CHECK(reply(s,n,boot,c.session_id,0,1105)); CHECK(s.phase()==p::Phase::Active);
}
static void test_duplicate_link_wrap_and_reboot() {
  p::Session s(config()); CHECK(link(s,1,0xfffffff0,3,0,1000));
  CHECK(link(s,2,0x10,3,0,1032)); p::LinkReference r; CHECK(s.link_reference(1032,r)); CHECK(r.stamp_ms==0x10);
  CHECK(!link(s,2,0x10,3,0,1490)); CHECK(!s.link_reference(1533,r));
  CHECK(!link(s,2,0x10,3,0,1534)); CHECK(s.acquire(42,1534).code==p::Submit::NotReady);
  p::Session a(config()); auto h=open(a); uint32_t id=0;
  CHECK(a.submit_device(h.handle,w::Type::Camera,{1,0,0,0},1010,id)==p::Submit::Ok);
  CHECK(link(a,1,10,0,0,1020,boot+1)); CHECK(a.handle()==0); CHECK(a.motion_locked());
  p::DeviceResult result; CHECK(a.take_device_result(h.handle,w::Type::Camera,id,result)); CHECK(result.status==p::Status::Invalidated);
  CHECK(!link(a,3,123600,1,1,1021,boot)); CHECK(a.handle()==0);
}
static void test_heartbeat_link_and_lease() {
  p::Session s(config()); auto h=open(s); p::LinkReference ref;
  CHECK(s.link_reference(1010,ref) && ref.stamp_ms==123500);
  auto hb=send(s,1010); auto hc=control(hb); CHECK(hc.operation==7 && hc.valid_ms==0 && hc.action_id==0);
  uint32_t goal=0; CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1020,goal)==p::Submit::Ok);
  auto g=send(s,1020); auto gc=control(g); CHECK(gc.request_id==goal && gc.mcu_time_ref_ms==123500);
  uint32_t lease=0; CHECK(s.submit_lease(h.handle,1,49,s.input_epoch(),1021,lease)==p::Submit::Invalid);
  CHECK(s.submit_lease(h.handle,1,200,s.input_epoch(),1021,lease)==p::Submit::Ok); auto l=send(s,1021);
  auto lc=control(l); CHECK(lc.operation==4 && lc.valid_ms==200 && lc.request_id>goal && lc.mcu_time_ref_ms==123500);
  CHECK(reply(s,g,boot,h.session,0,1022)); CHECK(s.goal_status()==p::Status::Accepted);
  CHECK(!s.link_reference(1603,ref)); CHECK(s.handle()==0); CHECK(s.motion_locked());
}
static void test_device_authorization_and_matching() {
  p::Session production(config()); auto prod=open(production); uint32_t id=0;
  CHECK(production.submit_device(prod.handle,w::Type::Spray,{4,1,0,0,0,0,0,0},1003,id)==p::Submit::Unauthorized);
  CHECK(production.submit_device(prod.handle,w::Type::Camera,{1,0,0,0},1003,id)==p::Submit::Ok);
  auto u=p::test_support::SessionHarness::simulated(config()); auto h=open(*u);
  CHECK(u->submit_device(h.handle,w::Type::Spray,{5,1,0,0,0,0,0,0},1004,id)==p::Submit::Invalid);
  CHECK(u->submit_device(h.handle,w::Type::Spray,{4,1,0,0,0,0,0},1004,id)==p::Submit::Invalid);
  CHECK(u->submit_device(h.handle,w::Type::Camera,{1,1,0,0},1004,id)==p::Submit::Invalid);
  uint32_t camera=0,spray=0;
  CHECK(u->submit_device(h.handle,w::Type::Camera,{1,0,0,0},1004,camera)==p::Submit::Ok && camera==1);
  CHECK(u->submit_device(h.handle,w::Type::Spray,{4,1,0,0,0,0,0,0},1004,spray)==p::Submit::Ok && spray==1);
  emit_all(*u,1004); // heartbeat and device packets have been actually sent
  p::DeviceResult result; CHECK(!u->take_device_result(h.handle,w::Type::Camera,camera,result));
  uint32_t stopid=0; CHECK(u->stop(h.handle,1005,stopid)==p::Submit::Ok);
  auto stop=send(*u,1005); CHECK(control(stop).operation==5 && stop.request_id==stopid);
}
static void test_response_and_unknown_result() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
  CHECK(s.submit_device(h.handle,w::Type::Camera,{2,0,0,0},1004,id)==p::Submit::Ok);
  auto o=send(s,1004); CHECK(o.type==w::Type::Camera && id==1);
  CHECK(!reply(s,o,boot,h.session,0,1005,static_cast<uint16_t>(o.seq+1)));
  p::DeviceResult r; CHECK(!s.take_device_result(h.handle,w::Type::Camera,id,r));
  CHECK(reply(s,o,boot,h.session,99,1006)); CHECK(s.take_device_result(h.handle,w::Type::Camera,id,r));
  CHECK(r.status==p::Status::UnknownResult && r.result==99);
  CHECK(!reply(s,o,boot,h.session,0,1007));
}
static void test_stop_reordering_and_release() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003);
  CHECK(s.release(h.handle,1004)==p::Submit::Ok); CHECK(s.release_status()==p::ReleaseStatus::Stopping);
  auto stop=send(s,1004); auto sc=control(stop); CHECK(sc.operation==5);
  CHECK(reply(s,stop,boot,h.session,0,1005)); CHECK(s.stop_status()==p::StopStatus::Accepted);
  CHECK(s.release_status()!=p::ReleaseStatus::Complete && s.motion_locked());
  CHECK(event(s,h.session,1,sc.request_id+1,0,0,5,1006));
  p::EventNotice unmatched{}; CHECK(s.take_event(unmatched) && unmatched.retired_input);
  CHECK(s.stop_status()==p::StopStatus::Accepted); emit_all(s,1006);
  CHECK(event(s,h.session,2,sc.request_id,0,0,5,1007,2));
  CHECK(s.stop_status()==p::StopStatus::Stopped); CHECK(s.release_status()==p::ReleaseStatus::Closing);
  auto event_ack=send(s,1007); CHECK(event_ack.type==w::Type::Response);
  auto close=send(s,1007); auto cc=control(close); CHECK(cc.operation==6);
  CHECK(reply(s,close,boot,h.session,0,1008)); CHECK(s.release_status()==p::ReleaseStatus::Complete); CHECK(s.handle()==0);
  CHECK(event(s,h.session,2,sc.request_id,0,0,5,1009,3));
  auto ack=send(s,1009); CHECK(ack.type==w::Type::Response); CHECK(s.handle()==0);
}
static void test_stop_unconfirmed_late_and_reconfirm() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003);
  CHECK(s.release(h.handle,1004)==p::Submit::Ok); auto old=send(s,1004); auto oc=control(old);
  s.tick(1305); CHECK(s.stop_status()==p::StopStatus::TimedOut); CHECK(s.motion_locked());
  CHECK(s.release_status()==p::ReleaseStatus::Unknown);
  CHECK(event(s,h.session,5,oc.request_id,0,0,5,1306)); CHECK(s.motion_locked());
  auto next=send(s,1306); auto nc=control(next); CHECK(nc.operation==5 && nc.request_id>oc.request_id);
  CHECK(s.release_status()!=p::ReleaseStatus::Complete);
  CHECK(event(s,h.session,6,nc.request_id,0,0,6,1307)); CHECK(s.stop_status()==p::StopStatus::Unconfirmed);
  CHECK(s.motion_locked()); CHECK(s.release_status()==p::ReleaseStatus::Unknown);
  CHECK(event(s,h.session,7,nc.request_id,0,0,5,1308)); CHECK(s.motion_locked());
  CHECK(s.stop_status()!=p::StopStatus::Stopped);
  CHECK(link(s,3,123600,h.session,h.session,1309)); CHECK(s.motion_locked());
  auto third=send(s,1309); auto tc=control(third); CHECK(tc.operation==5 && tc.request_id>nc.request_id);
  CHECK(event(s,h.session,8,tc.request_id,0,0,5,1310,3,boot,123600));
  CHECK(s.stop_status()==p::StopStatus::Stopped && s.release_status()==p::ReleaseStatus::Closing);
  p::Outbound close; bool found=false;
  for(int i=0;i<8;++i) {
    auto candidate=send(s,1310);
    if (candidate.type==w::Type::Control && control(candidate).operation==6) {
      close=candidate; found=true; break;
    }
  }
  CHECK(found); CHECK(reply(s,close,boot,h.session,0,1311));
  CHECK(s.release_status()==p::ReleaseStatus::Complete);
}
static void test_event_dedup_and_stop_priority() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t g=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::TurnGoal,1,1,100,200,s.input_epoch(),1004,g)==p::Submit::Ok);
  auto out=send(s,1004); CHECK(event(s,h.session,10,g,1,1,1,1005));
  p::EventNotice n; CHECK(s.take_event(n)); CHECK(n.event.request_id==g);
  CHECK(event(s,h.session,10,g,1,1,1,1006,2)); CHECK(!s.take_event(n));
  uint32_t stopid=0; CHECK(s.stop(h.handle,1007,stopid)==p::Submit::Ok);
  auto first=send(s,1007); CHECK(first.type==w::Type::Control && control(first).operation==5);
  auto ack=send(s,1007); CHECK(ack.type==w::Type::Response);
  CHECK(reply(s,out,boot,h.session,0,1008)); CHECK(s.motion_locked());
  p::ControlResult result{}; CHECK(s.take_control_result(h.handle,g,result));
  CHECK(result.response_received && result.result==0 && result.response_status==p::Status::Accepted);
  CHECK(s.stop_status()==p::StopStatus::Pending);
}


static void test_goal_failure_and_send_retry() {
  p::Session initial(config()); CHECK(initial.receive(peer,golden_link,sizeof(golden_link),1000));
  CHECK(initial.acquire(42,1000).code==p::Submit::Ok);
  p::Outbound offer; CHECK(initial.poll_outbound(1000,offer)); CHECK(initial.report_sent(offer.token,false,1000));
  p::Outbound later; CHECK(!initial.poll_outbound(1000,later));
  CHECK(initial.poll_outbound(1100,later)); CHECK(later.bytes==offer.bytes); CHECK(initial.report_sent(later.token,true,1100));

  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t goal=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,goal)==p::Submit::Ok);
  auto sent=send(s,1004); CHECK(reply(s,sent,boot,h.session,2,1005));
  CHECK(s.motion_locked()); auto st=send(s,1005); CHECK(control(st).operation==5);
}
static void test_device_timeout_stops_and_send_confirmation() {
  auto c=config(); c.reply_timeout_ms=100; p::Session s(c); auto h=open(s); emit_all(s,1003);
  uint32_t id=0;
  CHECK(s.submit_device(h.handle,w::Type::Camera,{1,0,0,0},1004,id)==p::Submit::Ok);
  p::Outbound unconfirmed; CHECK(s.poll_outbound(1004,unconfirmed));
  CHECK(!reply(s,unconfirmed,boot,h.session,0,1005));
  CHECK(s.report_sent(unconfirmed.token,true,1005));
  s.tick(1105); p::DeviceResult r;
  CHECK(s.take_device_result(h.handle,w::Type::Camera,id,r));
  CHECK(r.status==p::Status::TimedOut && r.handle==h.handle && r.boot_id==boot && r.session_id==h.session);
  CHECK(s.motion_locked()); auto st=send(s,1105); CHECK(control(st).operation==5);
}
static void test_stop_event_before_response_and_snapshot() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t sid=0;
  CHECK(s.stop(h.handle,1004,sid)==p::Submit::Ok); auto st=send(s,1004);
  w::ActionState snap; snap.boot_id=boot; snap.session_id=h.session; snap.state_ms=123500;
  snap.stop_request_id=sid; snap.phase_flags=0x20; w::Frame f;
  CHECK(w::pack(snap,1,f)==w::Error::Ok); CHECK(receive(s,f,1005));
  CHECK(s.stop_status()==p::StopStatus::Pending && s.motion_locked());
  CHECK(event(s,h.session,1,sid,0,0,5,1006)); CHECK(s.stop_status()==p::StopStatus::Stopped);
  CHECK(reply(s,st,boot,h.session,0,1007)); CHECK(s.stop_status()==p::StopStatus::Stopped);
}

static void test_telemetry_source_epochs_and_device_raw() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003);
  w::Odom od; od.boot_id=boot; od.sample_ms=123510; od.continuity_epoch=4; od.valid_flags=3;
  w::Frame of; CHECK(w::pack(od,11,of)==w::Error::Ok);
  auto wrong=peer; wrong.address[3]=3; CHECK(!receive(s,of,1004,wrong)); CHECK(receive(s,of,1004));
  CHECK(!receive(s,of,1005)); p::OdomFeedback o;
  CHECK(s.latest_odom(1005,10,o)); CHECK(o.frame_seq==11 && o.received_steady_ms==1004);
  CHECK(o.value.sample_ms==123510 && o.value.continuity_epoch==4);
  od.boot_id=boot+1; od.sample_ms++; CHECK(w::pack(od,12,of)==w::Error::Ok);
  CHECK(!receive(s,of,1006)); CHECK(!s.latest_odom(1015,10,o));
  w::Imu im; im.boot_id=boot; im.state_ms=123520; im.reference_epoch=7; im.flags=0x4f; im.attitude_rx_ms=123400; im.gyro_rx_ms=123510; im.accel_rx_ms=123500;
  w::Frame inf; CHECK(w::pack(im,1,inf)==w::Error::Ok); CHECK(receive(s,inf,1015));
  p::ImuFeedback i; CHECK(s.latest_imu(1015,50,i)); CHECK(i.value.reference_epoch==7 && i.value.state_ms==123520);
  im.state_ms=123521; im.gyro_rx_ms=123521;
  CHECK(w::pack(im,2,inf)==w::Error::Ok); CHECK(receive(s,inf,1015));
  CHECK(s.latest_imu(1015,50,i)); CHECK(i.value.gyro_rx_ms==123521 && i.value.attitude_rx_ms==123400 && i.value.accel_rx_ms==123500);
  CHECK(s.latest_odom(1015,20,o) && o.received_steady_ms==1004);
  w::ActionState as; as.boot_id=boot; as.session_id=h.session; as.state_ms=123530; as.stop_request_id=9;
  w::Frame af; CHECK(w::pack(as,1,af)==w::Error::Ok); CHECK(receive(s,af,1016));
  p::ActionFeedback a; CHECK(s.latest_action(h.handle,1016,50,a)); CHECK(a.handle==h.handle && a.value.session_id==h.session && a.value.stop_request_id==9);
  CHECK(!s.latest_action(h.handle+1,1016,50,a));
  as.session_id=h.session+1; as.state_ms++; CHECK(w::pack(as,2,af)==w::Error::Ok); CHECK(!receive(s,af,1017));
  CHECK(s.latest_action(h.handle,1017,50,a) && a.value.session_id==h.session && a.frame_seq==1);
  const uint8_t spray_golden[]={
    0xaa,0x55,0x06,0x15,0x01,0x00,0x20,0x00,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
    0xd0,0xe2,0x01,0x00,0x01,0,0,0,0x2d,0x01,0,0,0xf4,0x01,0,0,
    0x01,0,0x0d,0x0d,0x01,0,0x02,0,0x90,0x8a};
  CHECK(s.receive(peer,spray_golden,sizeof(spray_golden),1018));
  p::DeviceFeedback d; CHECK(s.latest_device(w::Type::Spray,1018,20,d));
  CHECK(d.frame_seq==1 && d.received_steady_ms==1018 && d.mcu_stamp_ms==123600 && d.payload[24]==1);
  CHECK(!s.receive(peer,spray_golden,sizeof(spray_golden),1019));
  CHECK(s.latest_device(w::Type::Spray,1020,20,d) && d.received_steady_ms==1018);
  std::vector<uint8_t> cam(32); for (int n=0;n<8;++n) cam[n]=uint8_t(boot>>(n*8));
  cam[8]=0xda; cam[9]=0xe2; cam[10]=0x01; cam[12]=uint8_t(h.session);
  cam[16]=1; cam[26]=1; w::Frame cf; cf.type=w::Type::Camera; cf.seq=1; cf.payload=cam;
  CHECK(receive(s,cf,1021)); CHECK(s.latest_device(w::Type::Camera,1021,50,d));
  CHECK(d.payload[26]==1 && d.mcu_stamp_ms==123610 && d.received_steady_ms==1021);
  CHECK(link(s,1,10,0,0,1022,boot+1)); CHECK(!s.latest_imu(1022,50,i));
}

static void test_explicit_feedback_failure_invalidates() {
  p::Session s(config()); auto h=open(s);
  w::Odom od; od.boot_id=boot; od.sample_ms=123510; od.continuity_epoch=1; od.valid_flags=3;
  w::Frame f; CHECK(w::pack(od,5,f)==w::Error::Ok); CHECK(receive(s,f,1003));
  od.valid_flags=0; CHECK(w::pack(od,4,f)==w::Error::Ok); CHECK(!receive(s,f,1004)); CHECK(s.handle()==h.handle);
  CHECK(w::pack(od,6,f)==w::Error::Ok); CHECK(receive(s,f,1005)); CHECK(s.handle()==0 && s.motion_locked());
  p::Session t(config()); open(t); w::Imu im; im.boot_id=boot; im.state_ms=123510; im.flags=0x20;
  CHECK(w::pack(im,1,f)==w::Error::Ok); CHECK(receive(t,f,1003)); CHECK(t.handle()==0 && t.motion_locked());
}

static void test_blocked_link_keeps_session_but_locks_motion() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t stopid=0;
  CHECK(s.stop(h.handle,1004,stopid)==p::Submit::Ok); send(s,1004);
  w::LinkState l; l.boot_id=boot; l.stamp_ms=123600; l.session_highwater=h.session;
  l.active_session=h.session; l.state=3; l.flags=15; w::Frame f;
  CHECK(w::pack(l,3,f)==w::Error::Ok); CHECK(receive(s,f,1005));
  CHECK(s.handle()==h.handle && s.motion_locked());
  p::LinkFeedback evidence; CHECK(s.latest_link(1005,50,evidence));
  CHECK(evidence.value.state==3 && evidence.value.active_session==h.session &&
        evidence.value.flags==15 && evidence.frame_seq==3 && evidence.received_steady_ms==1005);
  p::LinkReference ref; CHECK(!s.link_reference(1005,ref));
  CHECK(event(s,h.session,1,stopid,0,0,5,1006)); CHECK(s.stop_status()==p::StopStatus::Stopped);
  CHECK(s.motion_locked());
  CHECK(link(s,4,123700,h.session,h.session,1007)); CHECK(!s.motion_locked());
  CHECK(s.stop_status()==p::StopStatus::Stopped); // preserve the matching stop fact
  for (int i=0;i<10;++i) {
    p::Outbound pending; if (!s.poll_outbound(1007,pending)) break;
    if (pending.type==w::Type::Control) {
      auto op=control(pending).operation; CHECK(op!=2 && op!=3 && op!=4);
    }
    CHECK(s.report_sent(pending.token,true,1007));
  }
  CHECK(s.stop_request_id()==stopid);
}


static void test_blocked_recovery_does_not_replay_goal_or_lease() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,id)==p::Submit::Ok);
  auto goal=send(s,1004); CHECK(reply(s,goal,boot,h.session,0,1005));
  uint32_t lease=0; CHECK(s.submit_lease(h.handle,1,200,s.input_epoch(),1006,lease)==p::Submit::Ok);
  w::LinkState l; l.boot_id=boot; l.stamp_ms=123600; l.session_highwater=h.session;
  l.active_session=h.session; l.state=3; l.flags=15; w::Frame f;
  CHECK(w::pack(l,3,f)==w::Error::Ok); CHECK(receive(s,f,1007)); CHECK(s.motion_locked());
  CHECK(s.stop_status()==p::StopStatus::Pending); // Withdraw an already-sent GOAL.
  CHECK(link(s,4,123700,h.session,h.session,1008)); CHECK(s.handle()==h.handle);
  CHECK(s.submit_lease(h.handle,1,200,s.input_epoch(),1008,lease)==p::Submit::NotReady);
  for (int i=0;i<10;++i) {
    p::Outbound pending; if(!s.poll_outbound(1008,pending)) break;
    if(pending.type==w::Type::Control) {
      auto op=control(pending).operation; CHECK(op!=2 && op!=3 && op!=4);
    }
    CHECK(s.report_sent(pending.token,true,1008));
  }
}

static void test_queued_motion_retirement_and_late_send_reports() {
  p::Session blocked(config()); auto h=open(blocked); emit_all(blocked,1003);
  auto epoch=blocked.input_epoch(); uint32_t id=0;
  CHECK(blocked.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,id)==p::Submit::Ok);
  p::Outbound prepared; CHECK(blocked.poll_outbound(1004,prepared)); CHECK(control(prepared).operation==2);
  w::LinkState l; l.boot_id=boot; l.stamp_ms=123600; l.session_highwater=h.session;
  l.active_session=h.session; l.state=3; l.flags=15; w::Frame f; CHECK(w::pack(l,3,f)==w::Error::Ok);
  CHECK(receive(blocked,f,1005)); CHECK(blocked.input_epoch()!=epoch);
  CHECK(!blocked.report_sent(prepared.token,true,1005));
  CHECK(link(blocked,4,123700,h.session,h.session,1006));
  CHECK(blocked.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,epoch,1006,id)==p::Submit::NotReady);

  p::Session stopped(config()); auto h2=open(stopped); emit_all(stopped,1003);
  auto before=stopped.input_epoch();
  CHECK(stopped.submit_goal(h2.handle,w::ControlOperation::DriveGoal,1,1,100,200,before,1004,id)==p::Submit::Ok);
  CHECK(stopped.poll_outbound(1004,prepared)); uint32_t stopid=0;
  CHECK(stopped.stop(h2.handle,1005,stopid)==p::Submit::Ok);
  CHECK(stopped.input_epoch()!=before && !stopped.report_sent(prepared.token,true,1005));
  CHECK(control(send(stopped,1005)).operation==5);

  p::Session reboot(config()); auto h3=open(reboot); emit_all(reboot,1003);
  CHECK(reboot.submit_goal(h3.handle,w::ControlOperation::DriveGoal,1,1,100,200,reboot.input_epoch(),1004,id)==p::Submit::Ok);
  auto sent=send(reboot,1004); (void)sent;
  CHECK(reboot.poll_outbound(1104,prepared));
  if (control(prepared).operation==7) {
    CHECK(reboot.report_sent(prepared.token,true,1104)); CHECK(reboot.poll_outbound(1104,prepared));
  }
  CHECK(control(prepared).operation==2); // retry in hand
  CHECK(link(reboot,1,10,0,0,1105,boot+1));
  CHECK(reboot.handle()==0 && !reboot.report_sent(prepared.token,true,1105));
}
static void test_goal_cancel_event_remains_separate() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t id=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1004,id)==p::Submit::Ok);
  auto g=send(s,1004); CHECK(reply(s,g,boot,h.session,0,1005));
  uint32_t stopid=0; CHECK(s.stop(h.handle,1006,stopid)==p::Submit::Ok); send(s,1006);
  CHECK(event(s,h.session,1,id,1,1,4,1007));
  p::EventNotice n; CHECK(s.take_event(n)); CHECK(n.event.event==4 && n.retired_input);
  CHECK(s.stop_status()==p::StopStatus::Pending);
  CHECK(event(s,h.session,2,stopid,0,0,5,1008)); CHECK(s.stop_status()==p::StopStatus::Stopped);
  CHECK(s.take_event(n)); CHECK(n.event.event==5 && n.event.request_id==stopid);
}

static void test_event_notification_overflow_is_not_healthy() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003);
  for(uint32_t n=1;n<=16;++n) {
    uint32_t request=0; uint64_t now=1003+n;
    CHECK(s.stop(h.handle,now,request)==p::Submit::Ok); auto out=send(s,now);
    CHECK(control(out).operation==5);
    CHECK(event(s,h.session,n,request,0,0,5,now,static_cast<uint16_t>(n)));
  }
  uint32_t last=0; CHECK(s.stop(h.handle,1020,last)==p::Submit::Ok); send(s,1020);
  CHECK(!event(s,h.session,17,last,0,0,5,1020,17));
  CHECK(s.event_overflowed() && s.motion_locked() && s.stop_status()==p::StopStatus::Pending);
  for (int i=0;i<20;++i) {
    p::Outbound o; if (!s.poll_outbound(1020,o)) break;
    if (o.type==w::Type::Response) CHECK(o.request_id!=17);
    CHECK(s.report_sent(o.token,true,1020));
  }
  p::EventNotice n{}; CHECK(s.take_event(n));
  CHECK(event(s,h.session,17,last,0,0,5,1021,18));
  CHECK(s.stop_status()==p::StopStatus::Stopped && s.motion_locked());
  bool found=false; while (s.take_event(n)) if (n.event.event_id==17) found=true;
  CHECK(found); auto ack=send(s,1021); CHECK(ack.type==w::Type::Response && ack.request_id==17);
  uint32_t id=0;
  CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s.input_epoch(),1021,id)==p::Submit::NotReady);
}

static void test_owner_requires_handle_seed() {
  auto c=config(); c.handle_seed=0; p::Session s(c);
  CHECK(!s.receive(peer,golden_link,sizeof(golden_link),1000));
  CHECK(s.acquire(42,1000).code==p::Submit::Invalid);
  c=config(); c.handle_limit=c.handle_seed; p::Session invalid_range(c);
  CHECK(!invalid_range.receive(peer,golden_link,sizeof(golden_link),1000));
  c=config(); c.handle_limit=c.handle_seed+1; p::Session one(c);
  CHECK(one.receive(peer,golden_link,sizeof(golden_link),1000));
  CHECK(one.acquire(42,1000).code==p::Submit::Ok); auto sent=send(one,1000);
  CHECK(reply(one,sent,boot,1,3,1001));
  CHECK(one.acquire(42,1001).code==p::Submit::Exhausted);
}
static void test_id_exhaustion_is_fail_closed() {
  p::Session no_session(config());
  CHECK(link(no_session,1,10,std::numeric_limits<uint32_t>::max(),0,1000));
  CHECK(no_session.acquire(42,1000).code==p::Submit::Exhausted);
  p::Outbound none; CHECK(!no_session.poll_outbound(1000,none));

  const auto max=std::numeric_limits<uint32_t>::max();
  auto s=p::test_support::SessionHarness::with_request_floors(config(),{max-5,0,0});
  auto h=open(*s); emit_all(*s,1003); uint32_t id=0;
  CHECK(s->submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,s->input_epoch(),1004,id)==p::Submit::Ok);
  auto g=send(*s,1004); CHECK(id==max-2); CHECK(reply(*s,g,boot,h.session,0,1005));
  uint32_t lease=0; CHECK(s->submit_lease(h.handle,1,200,s->input_epoch(),1006,lease)==p::Submit::Exhausted);
  CHECK(s->motion_locked()); auto stop=send(*s,1006);
  CHECK(control(stop).operation==5 && stop.request_id==max-1);

  auto d=p::test_support::SessionHarness::with_request_floors(config(),{0,0,max-1});
  auto owner=open(*d); emit_all(*d,1003); uint32_t camera=0;
  CHECK(d->submit_device(owner.handle,w::Type::Camera,{1,0,0,0},1004,camera)==p::Submit::Ok);
  CHECK(camera==max);
  CHECK(d->submit_device(owner.handle,w::Type::Camera,{1,0,0,0},1004,id)==p::Submit::Exhausted);
  CHECK(d->motion_locked()); CHECK(control(send(*d,1004)).operation==5);
}
static void test_device_queue_timeout_and_clock() {
  p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t ids[5]{};
  for(int i=0;i<4;++i) CHECK(s.submit_device(h.handle,w::Type::Camera,{1,0,0,0},1004,ids[i])==p::Submit::Ok);
  CHECK(s.submit_device(h.handle,w::Type::Camera,{1,0,0,0},1004,ids[4])==p::Submit::Busy);
  uint32_t stopid=0; CHECK(s.stop(h.handle,1005,stopid)==p::Submit::Ok); auto out=send(s,1005);
  CHECK(control(out).operation==5); s.tick(1004); CHECK(s.handle()==0 && s.motion_locked());
  p::DeviceResult r; for(int i=0;i<4;++i) { CHECK(s.take_device_result(h.handle,w::Type::Camera,ids[i],r)); CHECK(r.status==p::Status::Invalidated); }
}

static void print_vector(const char *name,const p::Outbound &o) {
  std::cout<<name<<"=";
  for(auto b:o.bytes) std::cout<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(b);
  std::cout<<std::dec<<"\n";
}
static int emit_order_vectors() {
  p::Session s(config());
  CHECK(s.receive(peer,golden_link,sizeof(golden_link),1000));
  auto a=s.acquire(42,1000); CHECK(a.code==p::Submit::Ok);
  auto opening=send(s,1000); auto oc=control(opening);
  CHECK(reply(s,opening,boot,oc.session_id,0,1001));
  CHECK(link(s,2,123500,oc.session_id,oc.session_id,1002));
  auto heartbeat=send(s,1003); CHECK(control(heartbeat).operation==7);
  auto epoch=s.input_epoch(); uint32_t id=0;
  CHECK(s.submit_goal(a.handle,w::ControlOperation::DriveGoal,1,1,100,200,epoch,1004,id)==p::Submit::Ok);
  auto goal=send(s,1004);
  CHECK(s.submit_lease(a.handle,1,200,epoch,1005,id)==p::Submit::Ok);
  auto lease=send(s,1005);
  CHECK(s.stop(a.handle,1006,id)==p::Submit::Ok); auto stop=send(s,1006);
  print_vector("OPEN",opening); print_vector("GOAL",goal);
  print_vector("LEASE",lease); print_vector("STOP",stop);
  return 0;
}
int main(int argc,char **argv) {
  if (argc==2 && std::string(argv[1])=="--emit-order-vectors") {
    try { return emit_order_vectors(); }
    catch(const std::exception &e) { std::cerr<<"vector generation failed: "<<e.what()<<"\n"; return 1; }
  }
  if (argc!=1) { std::cerr<<"invalid argument\n"; return 2; }
  struct Case { const char *name; void (*run)(); };
  const Case cases[] = {
    {"open_retry_reject_source_crc",test_open_replay_rejection_and_source},
    {"link_wrap_duplicate_reboot",test_duplicate_link_wrap_and_reboot},
    {"heartbeat_reference_lease",test_heartbeat_link_and_lease},
    {"device_policy_validation_priority",test_device_authorization_and_matching},
    {"device_response_unknown",test_response_and_unknown_result},
    {"stop_release_ordering",test_stop_reordering_and_release},
    {"stop_timeout_reconfirmation",test_stop_unconfirmed_late_and_reconfirm},
    {"events_dedup_stop_priority",test_event_dedup_and_stop_priority},
    {"goal_failure_retry",test_goal_failure_and_send_retry},
    {"device_timeout_send_confirmation",test_device_timeout_stops_and_send_confirmation},
    {"stop_event_before_response_snapshot",test_stop_event_before_response_and_snapshot},
    {"feedback_source_epoch_snapshots",test_telemetry_source_epochs_and_device_raw},
    {"explicit_feedback_failure",test_explicit_feedback_failure_invalidates},
    {"blocked_link_session",test_blocked_link_keeps_session_but_locks_motion},
    {"blocked_recovery_no_replay",test_blocked_recovery_does_not_replay_goal_or_lease},
    {"queued_motion_retirement",test_queued_motion_retirement_and_late_send_reports},
    {"goal_cancel_stop_distinct",test_goal_cancel_event_remains_separate},
    {"event_queue_overflow",test_event_notification_overflow_is_not_healthy},
    {"required_handle_seed",test_owner_requires_handle_seed},
    {"id_exhaustion",test_id_exhaustion_is_fail_closed},
    {"bounded_queue_clock",test_device_queue_timeout_and_clock}
  };
  int failures=0;
  for(const auto &c:cases) {
    try { c.run(); std::cout<<"PASS "<<c.name<<"\n"; }
    catch(const std::exception &e) { ++failures; std::cout<<"FAIL "<<c.name<<": "<<e.what()<<"\n"; }
  }
  std::cout<<"RESULT "<<(failures?"FAIL":"PASS")<<" cases="<<(sizeof(cases)/sizeof(cases[0]))<<" failed="<<failures<<"\n";
  return failures?1:0;
}

