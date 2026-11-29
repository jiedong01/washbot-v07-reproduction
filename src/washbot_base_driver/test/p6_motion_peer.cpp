// Test-only synthetic loopback transport. Never installed or used by a real owner.
#include "washbot_base_driver/p6_motion.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <set>
#include <string>

namespace p=washbot_base_driver::p6_session;
namespace m=washbot_base_driver::p6_motion;
namespace w=washbot_base_driver::protocol6_rc1;
static uint64_t now() { return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count(); }
static void require(bool value,const char *message) { if(!value) throw std::runtime_error(message); }
static void guard() {
  ifaddrs *all=nullptr; require(getifaddrs(&all)==0,"getifaddrs"); bool safe=true;
  for(auto *i=all;i;i=i->ifa_next) if((i->ifa_flags&IFF_UP) && !(i->ifa_flags&IFF_LOOPBACK)) safe=false;
  freeifaddrs(all); require(safe,"non-loopback interface up");
  require(access("/dev/ttyUSB0",F_OK)!=0 && access("/dev/ttyACM0",F_OK)!=0 &&
      access("/dev/ttyS0",F_OK)!=0,"physical serial visible");
}
int main(int argc,char **argv) {
  int fd=-1;
  try {
    require(argc==2,"specify forward, reverse, left, right, switch, timeout, reached, unconfirmed or long");
    const std::string mode=argv[1];
    require(mode=="forward" || mode=="reverse" || mode=="left" || mode=="right" ||
        mode=="switch" || mode=="timeout" || mode=="reached" || mode=="unconfirmed" || mode=="long","invalid mode");
    guard();
    fd=socket(AF_INET,SOCK_DGRAM,0); require(fd>=0,"socket");
    sockaddr_in local{}; local.sin_family=AF_INET; local.sin_port=htons(32002);
    require(inet_pton(AF_INET,"127.0.0.1",&local.sin_addr)==1,"local ip");
    require(bind(fd,reinterpret_cast<sockaddr*>(&local),sizeof(local))==0,"bind");
    require(fcntl(fd,F_SETFL,fcntl(fd,F_GETFL,0)|O_NONBLOCK)==0,"nonblocking");
    sockaddr_in dest{}; dest.sin_family=AF_INET; dest.sin_port=htons(32001);
    require(inet_pton(AF_INET,"127.0.0.2",&dest.sin_addr)==1,"peer ip");
    p::Config cfg; cfg.mcu={{127,0,0,2},32001}; cfg.handle_seed=123000;
    cfg.handle_limit=124000; cfg.session_limit=1000; p::Session s(cfg); m::Config motion_cfg;
    if(mode=="reached") { motion_cfg.lead_mm=5; motion_cfg.lead_mrad=5;
      motion_cfg.revision_step=1; motion_cfg.progress_grace_ms=1000; }
    m::Motion motion(motion_cfg);
    uint64_t handle=0,sequence=0, started=0,next_input=0,switch_at=0,action2_at=0;
    bool switched=false, stopped=false, late_checked=false; uint32_t final_stop=0;
    unsigned goal_count=0, lease_count=0, stop_count=0, ack_count=0, results=0;
    std::set<uint32_t> controls;
    auto capture=[&](const m::CallResult &r) {
      if(r.goal_request_id) controls.insert(r.goal_request_id);
      if(r.stop_request_id) controls.insert(r.stop_request_id);
      return r.accepted;
    };
    const uint64_t deadline=now()+10000;
    uint8_t dir=mode=="reverse"?2:(mode=="left" || mode=="long")?3:mode=="right"?4:1;
    while(now()<deadline) {
      fd_set reads; FD_ZERO(&reads); FD_SET(fd,&reads); timeval timeout{0,4000};
      (void)select(fd+1,&reads,nullptr,nullptr,&timeout);
      for(int n=0;n<64;++n) {
        std::array<uint8_t,128> b{}; sockaddr_in source{}; socklen_t len=sizeof(source);
        auto size=recvfrom(fd,b.data(),b.size(),0,reinterpret_cast<sockaddr*>(&source),&len);
        if(size<0) break;
        auto *ip=reinterpret_cast<uint8_t*>(&source.sin_addr.s_addr);
        p::Endpoint ep{{ip[0],ip[1],ip[2],ip[3]},ntohs(source.sin_port)};
        auto previous_stop=s.stop_request_id();
        (void)s.receive(ep,b.data(),static_cast<std::size_t>(size),now());
        if(s.stop_request_id()!=previous_stop) controls.insert(s.stop_request_id());
      }
      p::EventNotice event{};
      while(s.take_event(event)) capture(motion.observe(s,event,now()));
      uint64_t t=now(); auto previous_stop=s.stop_request_id(); s.tick(t);
      if(s.stop_request_id()!=previous_stop) controls.insert(s.stop_request_id());
      for(auto it=controls.begin();it!=controls.end();) {
        p::ControlResult result{};
        if(!s.take_control_result(handle,*it,result)) { ++it; continue; }
        ++results;
        const bool done=result.response_received && (result.operation!=w::ControlOperation::Stop ||
            result.stop_status==p::StopStatus::Stopped || result.stop_status==p::StopStatus::Unconfirmed ||
            result.stop_status==p::StopStatus::TimedOut || result.stop_status==p::StopStatus::Rejected);
        if(done) it=controls.erase(it); else ++it;
      }
      if(!handle && s.phase()==p::Phase::Ready) {
        auto a=s.acquire(42,t); require(a.code==p::Submit::Ok,"acquire"); handle=a.handle;
      }
      if(handle && s.phase()==p::Phase::Opening) {
        p::Outbound packet{};
        if(s.poll_outbound(now(),packet)) {
          controls.insert(packet.request_id);
          auto sent=sendto(fd,packet.bytes.data(),packet.bytes.size(),0,
              reinterpret_cast<sockaddr*>(&dest),sizeof(dest));
          bool ok=sent==static_cast<ssize_t>(packet.bytes.size());
          require(s.report_sent(packet.token,ok,now()) && ok,"send open");
        }
      }
      if(handle && s.phase()==p::Phase::Active) {
        if(!started) { started=t; next_input=t; }
        if(!stopped && t>=next_input && !(mode=="timeout" && t-started>=700)) {
          if(mode=="switch" && t-started>=700 && !switched) {
            switched=true; switch_at=t; dir=3;
          }
          if((mode!="switch" && mode!="timeout" && mode!="reached" && mode!="long" && t-started>=1100) ||
             (mode=="long" && t-started>=5500) ||
             (mode=="switch" && action2_at && t-action2_at>=700) ||
             (mode=="reached" && action2_at && t-action2_at>=120)) {
            require(capture(motion.input(s,handle,++sequence,0,0,t)),"stop input");
            stopped=true; final_stop=motion.snapshot().stop_request_id;
          } else {
            require(capture(motion.input(s,handle,++sequence,dir,300,t)),"fresh intent rejected");
          }
          next_input=t+70;
        }
        capture(motion.tick(s,t));
        const auto &state=motion.snapshot();
        if(((mode=="switch" && switched) || mode=="reached") && state.action_id>=2 && !action2_at) action2_at=t;
        if(mode=="timeout" && state.needs_release && !late_checked) {
          require(!capture(motion.input(s,handle,++sequence,1,300,t)),"late input revived motion");
          late_checked=true; stopped=true; final_stop=state.stop_request_id;
        }
        for(int n=0;n<32;++n) {
          p::Outbound packet{}; if(!s.poll_outbound(now(),packet)) break;
          if(packet.type==w::Type::Control) {
            w::Frame f{}; w::Control c{};
            require(w::decode_envelope(packet.bytes.data(),packet.bytes.size(),w::Direction::HostToMcu,f)==w::Error::Ok &&
                w::unpack(f,c)==w::Error::Ok,"control decode");
            if(c.operation==2 || c.operation==3) ++goal_count;
            if(c.operation==4) ++lease_count;
            if(c.operation==5) ++stop_count;
            std::cout<<"TX op="<<unsigned(c.operation)<<" action="<<c.action_id<<" rev="<<c.revision
                <<" target="<<c.target<<" request="<<c.request_id<<"\n";
          } else if(packet.type==w::Type::Response) ++ack_count;
          auto sent=sendto(fd,packet.bytes.data(),packet.bytes.size(),0,reinterpret_cast<sockaddr*>(&dest),sizeof(dest));
          bool ok=sent==static_cast<ssize_t>(packet.bytes.size());
          require(s.report_sent(packet.token,ok,now()) && ok,"send");
        }
        if(mode=="unconfirmed" && stopped && s.stop_request_id()==final_stop &&
            s.stop_status()==p::StopStatus::Unconfirmed) {
          require(state.phase==m::Phase::Fault && state.needs_release,"unconfirmed stop not interlocked");
          require(!capture(motion.input(s,handle,++sequence,1,300,t)),"unconfirmed stop resumed");
          std::cout<<"MOTION_PEER_PASS mode=unconfirmed request="<<final_stop<<" interlocked=YES\n";
          close(fd); return 0;
        }
        if(stopped && final_stop && s.stop_request_id()==final_stop &&
            s.stop_status()==p::StopStatus::Stopped) {
          require(goal_count>0 && lease_count>0 && stop_count>0,"missing goal/lease/stop");
          if(mode=="switch") require(switched && action2_at>=switch_at && action2_at>0,"switch never executed");
          if(mode=="reached") require(action2_at && ack_count,"natural reached was not continued");
          if(mode=="long") require(results>32 && !s.control_result_overflowed(),"control results were not drained");
          if(mode=="timeout") require(late_checked && motion.snapshot().needs_release,"late input not latched");
          std::cout<<"MOTION_PEER_PASS mode="<<mode<<" goals="<<goal_count<<" leases="<<lease_count
              <<" stops="<<stop_count<<" acks="<<ack_count<<" results="<<results<<" matched_stop="<<final_stop<<"\n";
          close(fd); return 0;
        }
        require(state.phase!=m::Phase::Fault,"motion entered fault before expected stop");
      }
    }
    throw std::runtime_error("peer timeout");
  } catch(const std::exception &e) { if(fd>=0) close(fd); std::cerr<<"MOTION_PEER_FAIL "<<e.what()<<"\n"; return 1; }
}
