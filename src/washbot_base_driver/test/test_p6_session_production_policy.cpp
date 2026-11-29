// Links the actual production library. Pure in-memory endpoint; no IO.
#include "washbot_base_driver/p6_session.hpp"
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace p=washbot_base_driver::p6_session;
namespace w=washbot_base_driver::protocol6_rc1;
static constexpr uint64_t boot=0x1020304050607080ULL;
static const p::Endpoint peer{{203,0,113,10},20001};
static void check(bool value,const char *what) { if (!value) throw std::runtime_error(what); }
static void receive(p::Session &s,const w::Frame &f,uint64_t now) {
  std::vector<uint8_t> b;
  check(w::encode_envelope(f,w::Direction::McuToHost,b)==w::Error::Ok,"encode");
  check(s.receive(peer,b.data(),b.size(),now),"receive");
}
static void link(p::Session &s,uint16_t seq,uint32_t stamp,uint32_t active,uint64_t now) {
  w::LinkState l{}; l.boot_id=boot; l.stamp_ms=stamp; l.session_highwater=active;
  l.active_session=active; l.state=active?2:1; l.flags=7; w::Frame f{};
  check(w::pack(l,seq,f)==w::Error::Ok,"pack link"); receive(s,f,now);
}
int main() {
  try {
    p::Config c{}; c.mcu=peer; c.handle_seed=100; c.handle_limit=200;
    c.session_limit=100; c.camera_workflows[0]=42; p::Session s(c);
    link(s,1,100,0,1000); auto h=s.acquire(42,1000); check(h.code==p::Submit::Ok,"acquire");
    p::Outbound o{}; check(s.poll_outbound(1000,o) && s.report_sent(o.token,true,1000),"open send");
    w::Frame raw{}; w::Control open{};
    check(w::decode_envelope(o.bytes.data(),o.bytes.size(),w::Direction::HostToMcu,raw)==w::Error::Ok &&
          w::unpack(raw,open)==w::Error::Ok,"open decode");
    w::Response r{}; r.boot_id=boot; r.session_id=open.session_id; r.reply_id=o.request_id;
    r.ref_seq=o.seq; r.ref_type=static_cast<uint8_t>(w::Type::Control); r.ref_op=open.operation;
    w::Frame response{}; check(w::pack(r,1,w::Direction::McuToHost,response)==w::Error::Ok,"pack response");
    receive(s,response,1001); link(s,2,200,open.session_id,1002);
    uint32_t id=0;
    check(s.submit_device(h.handle,w::Type::Spray,{4,1,0,0,0,0,0,0},1003,id)==p::Submit::Unauthorized,"production spray policy");
    check(s.submit_device(h.handle,w::Type::Camera,{1,0,0,0},1003,id)==p::Submit::Ok,"registered camera policy");
    std::cout<<"PRODUCTION POLICY PASS: spray rejected; registered camera queued; no network\n"; return 0;
  } catch(const std::exception &e) { std::cerr<<"PRODUCTION POLICY FAIL: "<<e.what()<<"\n"; return 1; }
}
