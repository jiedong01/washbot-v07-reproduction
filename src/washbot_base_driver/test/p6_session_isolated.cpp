// Test-only loopback transport. This program is never installed.
#include "washbot_base_driver/p6_session.hpp"
#include "washbot_base_driver/protocol6_spray.hpp"
#include <arpa/inet.h>
#include <fcntl.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <iomanip>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace p=washbot_base_driver::p6_session;
namespace w=washbot_base_driver::protocol6_rc1;
namespace spray=washbot_base_driver::protocol6_spray;
namespace washbot_base_driver::p6_session::test_support {
class SessionHarness {
 public:
  static std::unique_ptr<Session> simulated(const Config &c) {
    if (!(c.mcu==Endpoint{{127,0,0,2},32001})) throw std::runtime_error("not isolated peer");
    std::array<Rule,8> rules{}; rules[0]={42,wire::Type::Spray}; rules[1]={42,wire::Type::Camera};
    return std::unique_ptr<Session>(new Session(c,rules));
  }
};
}
static uint64_t now() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
static void require(bool v,const char *message) { if (!v) throw std::runtime_error(message); }
static void guard() {
  ifaddrs *all=nullptr; require(getifaddrs(&all)==0,"getifaddrs");
  bool safe=true;
  for(auto *p=all;p;p=p->ifa_next)
    if ((p->ifa_flags&IFF_UP) && !(p->ifa_flags&IFF_LOOPBACK)) safe=false;
  freeifaddrs(all);
  require(safe,"non-loopback interface up");
  require(access("/dev/ttyUSB0",F_OK)!=0 && access("/dev/ttyACM0",F_OK)!=0 &&
          access("/dev/ttyS0",F_OK)!=0,"physical serial visible");
}
// This mode uses the same Session implementation and a test-only authorization
// rule. It is never installed and may run only with the task isolation wrapper.
static int spray_session_case(const std::string &mode) {
  int fd=-1;
  try {
    require(mode=="accept" || mode=="drop_first" || mode=="timeout" || mode=="reject",
            "unknown synthetic spray case");
    guard();
    fd=socket(AF_INET,SOCK_DGRAM,0); require(fd>=0,"socket");
    sockaddr_in host{}; host.sin_family=AF_INET; host.sin_port=htons(32002);
    require(inet_pton(AF_INET,"127.0.0.1",&host.sin_addr)==1,"host address");
    require(bind(fd,reinterpret_cast<sockaddr *>(&host),sizeof(host))==0,"bind");
    require(fcntl(fd,F_SETFL,fcntl(fd,F_GETFL,0)|O_NONBLOCK)==0,"nonblock");
    sockaddr_in destination{}; destination.sin_family=AF_INET; destination.sin_port=htons(32001);
    require(inet_pton(AF_INET,"127.0.0.2",&destination.sin_addr)==1,"destination");
    p::Config cfg; cfg.mcu={{127,0,0,2},32001}; cfg.handle_seed=987000;
    cfg.handle_limit=988000; cfg.session_limit=1000; cfg.reply_timeout_ms=500;
    auto s=p::test_support::SessionHarness::simulated(cfg);
    const uint64_t deadline=now()+6000;
    uint64_t h=0, boot_id=0; uint32_t sid=0, request=0; uint16_t request_seq=0;
    bool submitted=false, result_seen=false, state_match=false, stop_sent=false, releasing=false;
    std::vector<uint8_t> first_wire; unsigned attempts=0;
    while(now()<deadline) {
      auto t=now(); s->tick(t);
      fd_set rs; FD_ZERO(&rs); FD_SET(fd,&rs); timeval wait{0,5000};
      (void)select(fd+1,&rs,nullptr,nullptr,&wait);
      for(int budget=0;budget<64;++budget) {
        std::array<uint8_t,128> buf{}; sockaddr_in src{}; socklen_t len=sizeof(src);
        auto count=recvfrom(fd,buf.data(),buf.size(),0,reinterpret_cast<sockaddr *>(&src),&len);
        if(count<0) break;
        auto *ip=reinterpret_cast<uint8_t *>(&src.sin_addr.s_addr);
        p::Endpoint source{{ip[0],ip[1],ip[2],ip[3]},ntohs(src.sin_port)};
        (void)s->receive(source,buf.data(),static_cast<std::size_t>(count),now());
      }
      t=now();
      if (!h && s->phase()==p::Phase::Ready) {
        auto a=s->acquire(42,t); require(a.code==p::Submit::Ok,"acquire");
        h=a.handle; boot_id=s->boot_id(); sid=s->session_id();
      }
      p::LinkReference ref{};
      if (h && s->phase()==p::Phase::Active && s->link_reference(t,ref)) {
        if (!submitted) {
          // Pitch=300 mrad is a valid single-axis body; the reject fixture makes
          // this synthetic axis unavailable. Other cases use water mask=4.
          const std::vector<uint8_t> body=mode=="reject" ?
              std::vector<uint8_t>{2,0,0,0,0,0,0x2c,0x01} :
              std::vector<uint8_t>{4,1,0,0,0,0,0,0};
          require(s->submit_device(h,w::Type::Spray,body,t,request)==p::Submit::Ok && request,
                  "spray enqueue");
          p::DeviceResult premature{};
          require(!s->take_device_result(h,w::Type::Spray,request,premature),
                  "local queue was falsely reported as a response");
          submitted=true;
        }
        if (submitted && mode!="reject") {
          p::DeviceFeedback feedback{};
          if (s->latest_device(w::Type::Spray,t,500,feedback)) {
            w::Frame frame{}; frame.type=w::Type::Spray; frame.seq=feedback.frame_seq;
            frame.payload.assign(feedback.payload.begin(),feedback.payload.end());
            spray::State state{};
            if (spray::unpack_state(frame,state)==w::Error::Ok &&
                spray::matches_context(state,{boot_id,sid,request})) {
              require(state.water_output().has_value() && *state.water_output(),
                      "matched synthetic water output unavailable or false");
              state_match=true;
            }
          }
        }
        p::DeviceResult result{};
        if (submitted && !result_seen && s->take_device_result(h,w::Type::Spray,request,result)) {
          require(result.handle==h && result.boot_id==boot_id && result.session_id==sid &&
                  result.request_id==request && result.ref_seq==request_seq,
                  "device response identity/sequence mismatch");
          if (mode=="accept" || mode=="drop_first") {
            require(result.status==p::Status::Accepted && result.result==0,"response not accepted");
            std::cout<<"SESSION_SPRAY_RESPONSE accepted request="<<request<<"\n";
          } else if (mode=="timeout") {
            require(result.status==p::Status::TimedOut,"dropped responses must time out, never accept");
            require(state_match,"timeout test did not observe matching state before timeout");
            require(s->motion_locked(),"timeout did not lock motion");
            std::cout<<"SESSION_SPRAY_RESPONSE timeout despite_matching_state=YES\n";
          } else {
            require(result.status==p::Status::Rejected && result.result==8,
                    "unsupported synthetic pitch must be rejected");
            require(s->motion_locked(),"rejection did not lock motion");
            std::cout<<"SESSION_SPRAY_RESPONSE rejected result=8\n";
          }
          result_seen=true;
        }
        if ((mode=="accept" || mode=="drop_first") && result_seen && state_match && !releasing) {
          std::cout<<"SESSION_SPRAY_MATCH boot="<<boot_id<<" session="<<sid
                   <<" request="<<request<<" output=synthetic_water_1\n";
          require(s->release(h,t)==p::Submit::Ok,"release"); releasing=true;
        }
      }
      for(int budget=0;budget<32;++budget) {
        p::Outbound packet;
        if(!s->poll_outbound(now(),packet)) break;
        if(packet.type==w::Type::Spray) {
          if(!attempts) { first_wire=packet.bytes; request_seq=packet.seq; }
          else require(first_wire==packet.bytes && request_seq==packet.seq,"retry changed request bytes");
          ++attempts;
        }
        if(packet.type==w::Type::Control) {
          w::Frame frame{}; w::Control control{};
          if(w::decode_envelope(packet.bytes.data(),packet.bytes.size(),w::Direction::HostToMcu,frame)==w::Error::Ok &&
             w::unpack(frame,control)==w::Error::Ok && control.operation==5) stop_sent=true;
        }
        auto sent=sendto(fd,packet.bytes.data(),packet.bytes.size(),0,
                         reinterpret_cast<sockaddr *>(&destination),sizeof(destination));
        const bool ok=sent==static_cast<ssize_t>(packet.bytes.size());
        require(s->report_sent(packet.token,ok,now()) && ok,"report send");
      }
      if (releasing && s->release_status()==p::ReleaseStatus::Complete) {
        require(s->stop_status()==p::StopStatus::Stopped && stop_sent,"release without STOPPED");
        std::cout<<"SESSION_SPRAY_CASE_PASS mode="<<mode<<" attempts="<<attempts
                 <<" state_match=YES release_stopped=YES\n"; close(fd); return 0;
      }
      if ((mode=="timeout" || mode=="reject") && result_seen && stop_sent) {
        std::cout<<"SESSION_SPRAY_CASE_PASS mode="<<mode<<" attempts="<<attempts
                 <<" safety_stop_sent=YES\n"; close(fd); return 0;
      }
      if (h && !s->handle() && s->release_status()!=p::ReleaseStatus::Complete)
        throw std::runtime_error("session invalidated unexpectedly");
    }
    throw std::runtime_error("bounded synthetic spray case timeout");
  } catch (const std::exception &e) {
    if(fd>=0) close(fd);
    std::cerr<<"SESSION_SPRAY_CASE_FAIL mode="<<mode<<": "<<e.what()<<"\n"; return 1;
  }
}
int main(int argc, char **argv) {
  if (argc==2) return spray_session_case(argv[1]);
  if (argc!=1) { std::cerr<<"expected zero arguments or one synthetic case\n"; return 2; }
  int fd=-1;
  try {
    guard(); // Before the first socket.
    fd=socket(AF_INET,SOCK_DGRAM,0); require(fd>=0,"socket");
    sockaddr_in host{}; host.sin_family=AF_INET; host.sin_port=htons(32002);
    require(inet_pton(AF_INET,"127.0.0.1",&host.sin_addr)==1,"host address");
    require(bind(fd,reinterpret_cast<sockaddr *>(&host),sizeof(host))==0,"bind");
    require(fcntl(fd,F_SETFL,fcntl(fd,F_GETFL,0)|O_NONBLOCK)==0,"nonblock");
    sockaddr_in destination{}; destination.sin_family=AF_INET; destination.sin_port=htons(32001);
    require(inet_pton(AF_INET,"127.0.0.2",&destination.sin_addr)==1,"destination");
    p::Config cfg; cfg.mcu={{127,0,0,2},32001}; cfg.handle_seed=987000; cfg.handle_limit=988000; cfg.session_limit=1000;
    auto s=p::test_support::SessionHarness::simulated(cfg);
    const uint64_t deadline=now()+6000;
    uint64_t h=0, motion_epoch=0; bool goal_sent=false, lease_sent=false, device_sent=false;
    bool camera_ok=false,spray_ok=false,releasing=false, odom_ok=false,imu_ok=false,action_ok=false;
    uint32_t goal_id=0,camera_id=0,spray_id=0;
    while(now()<deadline) {
      auto t=now(); s->tick(t);
      fd_set rs; FD_ZERO(&rs); FD_SET(fd,&rs); timeval wait{0,5000};
      (void)select(fd+1,&rs,nullptr,nullptr,&wait);
      for(int budget=0;budget<64;++budget) {
        std::array<uint8_t,128> buf{}; sockaddr_in src{}; socklen_t len=sizeof(src);
        auto count=recvfrom(fd,buf.data(),buf.size(),0,reinterpret_cast<sockaddr *>(&src),&len);
        if(count<0) break;
        uint8_t *ip=reinterpret_cast<uint8_t *>(&src.sin_addr.s_addr);
        p::Endpoint source{{ip[0],ip[1],ip[2],ip[3]},ntohs(src.sin_port)};
        auto before=s->handle();
        bool processed=s->receive(source,buf.data(),static_cast<std::size_t>(count),now());
        if (before && !s->handle() && s->release_status()!=p::ReleaseStatus::Complete) {
          w::Frame f;
          if (w::decode_envelope(buf.data(),static_cast<std::size_t>(count),w::Direction::McuToHost,f)==w::Error::Ok) {
            std::cerr<<"invalidating synthetic frame type=0x"<<std::hex<<unsigned(buf[3])<<std::dec
                     <<" source=127.0.0.2:32001 processed="<<processed;
            w::LinkState l;
            if (w::unpack(f,l)==w::Error::Ok)
              std::cerr<<" state="<<unsigned(l.state)<<" flags="<<unsigned(l.flags)
                       <<" fault="<<unsigned(l.fault_class)<<" active="<<l.active_session;
            std::cerr<<" bytes=";
            for (ssize_t j=0;j<count;++j) std::cerr<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(buf[j]);
            std::cerr<<std::dec<<"\n";
          }
        }
      }
      t=now();
      if (!h && s->phase()==p::Phase::Ready) {
        auto a=s->acquire(42,t); require(a.code==p::Submit::Ok,"acquire"); h=a.handle;
        std::cout<<"synthetic acquire handle="<<h<<"\n";
      }
      p::LinkReference ref;
      if (h && s->phase()==p::Phase::Active && s->link_reference(t,ref)) {
        if (!goal_sent) {
          motion_epoch=s->input_epoch(); // Synthetic fresh press; reuse for its LEASE.
          auto r=s->submit_goal(h,w::ControlOperation::DriveGoal,1,1,300,200,motion_epoch,t,goal_id);
          if (r==p::Submit::Ok) { goal_sent=true; std::cout<<"synthetic GOAL queued request="<<goal_id<<" MCU link stamp="<<ref.stamp_ms<<"\n"; }
        }
        if (goal_sent && s->goal_status()==p::Status::Accepted && !lease_sent) {
          uint32_t id=0; auto r=s->submit_lease(h,1,200,motion_epoch,t,id);
          if (r==p::Submit::Ok) { lease_sent=true; std::cout<<"synthetic LEASE queued request="<<id<<"\n"; }
        }
        if (lease_sent && !device_sent) {
          require(s->submit_device(h,w::Type::Camera,{1,0,0,0},t,camera_id)==p::Submit::Ok,"camera enqueue");
          require(s->submit_device(h,w::Type::Spray,{4,1,0,0,0,0,0,0},t,spray_id)==p::Submit::Ok,"spray enqueue");
          device_sent=true;
        }
        p::OdomFeedback od; p::ImuFeedback im; p::ActionFeedback ac;
        odom_ok=odom_ok||s->latest_odom(t,500,od);
        imu_ok=imu_ok||s->latest_imu(t,500,im);
        action_ok=action_ok||s->latest_action(h,t,500,ac);
        p::DeviceResult result;
        if (!camera_ok && s->take_device_result(h,w::Type::Camera,camera_id,result)) {
          require(result.status==p::Status::Accepted,"camera response");
          camera_ok=true; std::cout<<"synthetic CAMERA response accepted request="<<result.request_id<<"\n";
        }
        if (!spray_ok && s->take_device_result(h,w::Type::Spray,spray_id,result)) {
          require(result.status==p::Status::Accepted,"spray response");
          spray_ok=true; std::cout<<"synthetic SPRAY response accepted request="<<result.request_id<<"\n";
        }
        if (camera_ok && spray_ok && !releasing) {
          require(s->release(h,t)==p::Submit::Ok,"release");
          releasing=true; std::cout<<"synthetic release waiting for STOPPED\n";
        }
      }
      for(int budget=0;budget<32;++budget) {
        p::Outbound packet;
        if(!s->poll_outbound(now(),packet)) break;
        auto sent=sendto(fd,packet.bytes.data(),packet.bytes.size(),0,
                         reinterpret_cast<sockaddr *>(&destination),sizeof(destination));
        const bool ok=sent==static_cast<ssize_t>(packet.bytes.size());
        require(s->report_sent(packet.token,ok,now()),"report send");
        require(ok,"sendto");
      }
      if (releasing && s->release_status()==p::ReleaseStatus::Complete) {
        require(s->stop_status()==p::StopStatus::Stopped,"close without STOPPED");
        require(goal_sent && lease_sent && camera_ok && spray_ok,"incomplete transactions");
        require(odom_ok && imu_ok && action_ok,"missing feedback");
        std::cout<<"synthetic STOPPED matched before CLOSE; ODOM IMU ACTION received\n";
        close(fd); std::cout<<"ISOLATED SESSION PEER PASS\n"; return 0;
      }
      if (h && !s->handle() && s->release_status()!=p::ReleaseStatus::Complete)
        throw std::runtime_error("session invalidated unexpectedly");
    }
    throw std::runtime_error("bounded synthetic test timeout");
  } catch (const std::exception &e) {
    if(fd>=0) close(fd);
    std::cerr<<"ISOLATED SESSION PEER FAIL: "<<e.what()<<"\n"; return 1;
  }
}

