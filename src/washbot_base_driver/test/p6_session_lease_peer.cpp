// Requires the task isolation wrapper and the existing test-only loopback guard.
#define main unused_isolated_helper_main
#include "p6_session_isolated.cpp"
#undef main
#include "p6_session_observation.hpp"

static w::Control decode_control(const p::Outbound &out) {
  w::Frame frame{}; w::Control control{};
  require(w::decode_envelope(out.bytes.data(),out.bytes.size(),w::Direction::HostToMcu,frame)==w::Error::Ok,"decode frame");
  require(w::unpack(frame,control)==w::Error::Ok,"decode control");
  return control;
}
int main() {
  int fd=-1;
  try {
    guard();
    fd=socket(AF_INET,SOCK_DGRAM,0); require(fd>=0,"socket");
    sockaddr_in host{}; host.sin_family=AF_INET; host.sin_port=htons(32002);
    require(inet_pton(AF_INET,"127.0.0.1",&host.sin_addr)==1,"host ip");
    require(bind(fd,reinterpret_cast<sockaddr*>(&host),sizeof(host))==0,"bind");
    require(fcntl(fd,F_SETFL,fcntl(fd,F_GETFL,0)|O_NONBLOCK)==0,"nonblocking");
    sockaddr_in peer{}; peer.sin_family=AF_INET; peer.sin_port=htons(32001);
    require(inet_pton(AF_INET,"127.0.0.2",&peer.sin_addr)==1,"peer ip");
    p::Config cfg{}; cfg.mcu={{127,0,0,2},32001}; cfg.handle_seed=100; cfg.handle_limit=200;
    cfg.session_limit=1000; p::Session session(cfg);
    const uint64_t deadline=now()+6000; uint64_t handle=0,epoch=0,next_lease=0,ack_at=0,sent2_at=0;
    uint32_t first_id=0,second_id=0,reached_id=0,reached_stamp=0;
    uint8_t flags=0; int lease2_queued=0,lease2_sent=0,stale_on_wire=0; bool started=false,reached=false,ack=false,submitted2=false,sent2=false,old_lease_attempted=false;
    while(now()<deadline) {
      session.tick(now());
      fd_set rs; FD_ZERO(&rs); FD_SET(fd,&rs); timeval wait{0,3000};
      (void)select(fd+1,&rs,nullptr,nullptr,&wait);
      for(int i=0;i<64;++i) {
        std::array<uint8_t,128> bytes{}; sockaddr_in from{}; socklen_t len=sizeof(from);
        auto n=recvfrom(fd,bytes.data(),bytes.size(),0,reinterpret_cast<sockaddr*>(&from),&len);
        if(n<0) break;
        auto *ip=reinterpret_cast<uint8_t*>(&from.sin_addr.s_addr);
        p::Endpoint source{{ip[0],ip[1],ip[2],ip[3]},ntohs(from.sin_port)};
        w::Frame f{}; w::LinkState l{};
        if(w::decode_envelope(bytes.data(),static_cast<std::size_t>(n),w::Direction::McuToHost,f)==w::Error::Ok &&
           w::unpack(f,l)==w::Error::Ok) flags=l.flags;
        (void)session.receive(source,bytes.data(),static_cast<std::size_t>(n),now());
      }
      auto t=now();
      if(!handle && session.phase()==p::Phase::Ready) {
        auto result=session.acquire(42,t); require(result.code==p::Submit::Ok,"acquire"); handle=result.handle;
      }
      p::LinkReference reference{}; bool ready=handle && session.phase()==p::Phase::Active && session.link_reference(t,reference);
      if(ready && !started) {
        epoch=session.input_epoch();
        if(session.submit_goal(handle,w::ControlOperation::DriveGoal,1,1,5,200,epoch,t,first_id)==p::Submit::Ok) {
          started=true; next_lease=t;
        }
      }
      if(ready && started && !reached && t>=next_lease) {
        uint32_t id=0;
        if(session.submit_lease(handle,1,200,epoch,t,id)==p::Submit::Ok) next_lease=t+50;
      }
      p::EventNotice notice{};
      while(session.take_event(notice)) {
        if(notice.event.event==1 && notice.event.request_id==first_id) {
          require(!notice.retired_input && notice.input_epoch==epoch,"unexpected first terminal");
          reached=true; reached_id=notice.event.event_id; reached_stamp=notice.event.stamp_ms;
        }
      }
      if(ready && reached && ack && !submitted2 && t-ack_at>=50 && (flags&7)==7 &&
         static_cast<uint32_t>(reference.stamp_ms-reached_stamp)<0x80000000u) {
        p::ActionFeedback snapshot{};
        if(session.latest_action(handle,t,400,snapshot) && (snapshot.value.phase_flags&0x20)) {
          require(session.submit_goal(handle,w::ControlOperation::DriveGoal,2,1,300,200,epoch,t,second_id)==p::Submit::Ok,"queue action2");
          submitted2=true;
        }
      }
      if(ready && sent2 && !session.motion_locked()) {
        if(!old_lease_attempted) {
          uint32_t id=0; const auto status=session.submit_lease(handle,1,200,epoch,t,id);
          require(status==p::Submit::Invalid,"retired action lease accepted"); old_lease_attempted=true;
        }
        if(t>=next_lease) {
          uint32_t id=0; const auto status=session.submit_lease(handle,2,200,epoch,t,id);
          require(status==p::Submit::Ok,"action2 lease refused while its reply is dropped");
          ++lease2_queued; next_lease=t+30;
        }
      }
      for(int i=0;i<32;++i) {
        p::Outbound out{}; if(!session.poll_outbound(now(),out)) break;
        const auto n=sendto(fd,out.bytes.data(),out.bytes.size(),0,reinterpret_cast<sockaddr*>(&peer),sizeof(peer));
        require(n==static_cast<ssize_t>(out.bytes.size()),"sendto");
        require(session.report_sent(out.token,true,now()),"report sent");
        if(out.type==w::Type::Control) {
          auto c=decode_control(out);
          if(c.operation==2 && c.action_id==2 && !sent2) { sent2=true; sent2_at=now(); next_lease=sent2_at; }
          if(c.operation==4 && c.action_id==1 && sent2) ++stale_on_wire;
          if(c.operation==4 && c.action_id==2 && sent2) ++lease2_sent;
        } else if(out.type==w::Type::Response && reached && out.request_id==reached_id && !ack) {
          ack=true; ack_at=now();
        }
      }
      if(sent2 && (session.motion_locked() || now()-sent2_at>550)) {
        require(!session.motion_locked() && old_lease_attempted && lease2_queued>=4 && lease2_sent>=4 && stale_on_wire==0,
                "incorrect current/retired action lease behavior");
        require(p6_test_observation::finish(),"observation marker");
        std::cout<<"HOST action2_sent=yes action2_response_received=no action2_leases_sent="<<lease2_sent
                 <<" old_action1_lease_sent="<<stale_on_wire<<"\n";
        close(fd); return 0;
      }
    }
    throw std::runtime_error("bounded host timeout");
  } catch(const std::exception &e) {
    (void)p6_test_observation::finish();
    if(fd>=0) close(fd);
    std::cerr<<"HOST_FAIL "<<e.what()<<"\n"; return 1;
  }
}
