// Isolated test helper; never installed or connected to a physical interface.
#define main original_isolated_helper_main
#include "p6_session_isolated.cpp"
#undef main
#include "p6_session_observation.hpp"
#include <string>

static w::Control decode_control(const p::Outbound &o) {
  w::Frame f{}; w::Control c{};
  require(w::decode_envelope(o.bytes.data(),o.bytes.size(),w::Direction::HostToMcu,f)==w::Error::Ok,"control envelope");
  require(w::unpack(f,c)==w::Error::Ok,"control payload"); return c;
}
static int create_host(sockaddr_in &dst) {
  guard();
  int fd=socket(AF_INET,SOCK_DGRAM,0); require(fd>=0,"socket");
  sockaddr_in host{}; host.sin_family=AF_INET; host.sin_port=htons(32002);
  require(inet_pton(AF_INET,"127.0.0.1",&host.sin_addr)==1,"host address");
  require(bind(fd,reinterpret_cast<sockaddr*>(&host),sizeof(host))==0,"bind");
  require(fcntl(fd,F_SETFL,fcntl(fd,F_GETFL,0)|O_NONBLOCK)==0,"nonblock");
  dst={}; dst.sin_family=AF_INET; dst.sin_port=htons(32001);
  require(inet_pton(AF_INET,"127.0.0.2",&dst.sin_addr)==1,"peer address");
  return fd;
}
int main(int argc,char **argv) {
  int fd=-1;
  try {
    require(argc==2,"choose moving, reached or ack_lost"); const std::string mode=argv[1];
    require(mode=="moving" || mode=="reached" || mode=="ack_lost","mode");
    sockaddr_in dst{}; fd=create_host(dst);
    p::Config cfg; cfg.mcu={{127,0,0,2},32001}; cfg.handle_seed=123000;
    cfg.handle_limit=124000; cfg.session_limit=1000; p::Session s(cfg);
    const uint64_t deadline=now()+6000;
    uint64_t h=0,press_epoch=0,next_lease=0,moving_at=0,ack_at=0;
    uint32_t goal_id=0,revision_id=0,continuation_id=0,reached_event=0,reached_stamp=0;
    int leases=0,leases_at_moving=0;
    bool started=false,revision=false,revision_accepted=false,moving_link=false;
    bool reached=false,ack_sent=false,continuation=false,busy=false,retransmitted=false,ack_again=false;
    uint8_t last_link_flags=0;
    while(now()<deadline) {
      auto t=now(); s.tick(t); fd_set rs; FD_ZERO(&rs); FD_SET(fd,&rs);
      timeval wait{0,3000}; (void)select(fd+1,&rs,nullptr,nullptr,&wait);
      for(int n=0;n<64;++n) {
        std::array<uint8_t,128> buf{}; sockaddr_in src{}; socklen_t len=sizeof(src);
        auto count=recvfrom(fd,buf.data(),buf.size(),0,reinterpret_cast<sockaddr*>(&src),&len);
        if(count<0) break;
        auto *ip=reinterpret_cast<uint8_t*>(&src.sin_addr.s_addr);
        p::Endpoint ep{{ip[0],ip[1],ip[2],ip[3]},ntohs(src.sin_port)};
        w::Frame frame{};
        bool decoded=w::decode_envelope(buf.data(),static_cast<std::size_t>(count),w::Direction::McuToHost,frame)==w::Error::Ok;
        w::LinkState l{}; bool is_link=decoded && w::unpack(frame,l)==w::Error::Ok;
        w::Response response{}; bool is_response=decoded && w::unpack(frame,w::Direction::McuToHost,response)==w::Error::Ok;
        w::Event raw_event{}; bool is_event=decoded && w::unpack(frame,raw_event)==w::Error::Ok;
        if(is_link) last_link_flags=l.flags;
        auto before=s.input_epoch(); bool was_locked=s.motion_locked();
        bool processed=s.receive(ep,buf.data(),static_cast<std::size_t>(count),now());
        if(mode=="ack_lost" && busy && is_event && raw_event.event_id==reached_event) {
          require(processed,"retransmitted event rejected"); retransmitted=true;
        }
        if(mode=="moving" && started && is_link && l.state==2 && l.active_session==s.session_id() && l.flags==6) {
          require(processed && !was_locked && !s.motion_locked(),"healthy moving LINK must remain usable");
          require(s.input_epoch()==before && before==press_epoch,"moving LINK retired input");
          require(s.stop_status()!=p::StopStatus::Pending,"moving LINK queued STOP");
          if(!moving_link) { moving_link=true; moving_at=now(); leases_at_moving=leases; }
        }
        if(mode=="reached" && continuation && is_response && response.reply_id==continuation_id) {
          require(processed && response.result==0 && s.goal_status()==p::Status::Accepted,"peer rejected host continuation");
          require(s.input_epoch()==press_epoch,"continuation changed original press epoch");
          require(p6_test_observation::finish(),"observation marker");
          std::cout<<"PEER_REACHED natural=YES stopped_evidence=YES ACK_sent=YES same_press_action2=ACCEPTED\n";
          close(fd); return 0;
        }
        if(mode=="ack_lost" && continuation && is_response && response.reply_id==continuation_id) {
          require(processed && response.result==3 && s.goal_status()==p::Status::Rejected,"dropped ACK must produce BUSY");
          require(s.motion_locked() && s.input_epoch()!=press_epoch,"BUSY must retire the old press");
          busy=true;
        }
      }
      t=now();
      if(!h && s.phase()==p::Phase::Ready) { auto a=s.acquire(42,t); require(a.code==p::Submit::Ok,"acquire"); h=a.handle; }
      p::LinkReference ref{}; bool ready=h && s.phase()==p::Phase::Active && s.link_reference(t,ref);
      if(ready && !started) {
        press_epoch=s.input_epoch(); int target=mode=="moving" ? 300 : 5;
        if(s.submit_goal(h,w::ControlOperation::DriveGoal,1,1,target,200,press_epoch,t,goal_id)==p::Submit::Ok) {
          started=true; next_lease=t;
        }
      }
      if(ready && started && !reached && t>=next_lease) {
        uint32_t id=0;
        if(s.submit_lease(h,1,200,press_epoch,t,id)==p::Submit::Ok) { ++leases; next_lease=t+50; }
      }
      if(mode=="moving" && ready && started && !revision && s.goal_status()==p::Status::Accepted) {
        p::ActionFeedback snap{};
        if(s.latest_action(h,t,400,snap) && snap.value.action_id==1 && snap.value.revision==1 &&
           snap.value.goal_request_id==goal_id && (snap.value.phase_flags&7)==1 && (snap.value.phase_flags&0x18)==0x18) {
          require(s.submit_goal(h,w::ControlOperation::DriveGoal,1,2,350,200,press_epoch,t,revision_id)==p::Submit::Ok,"revision submit");
          revision=true;
        }
      }
      if(mode=="moving" && revision && s.goal_status()==p::Status::Accepted) revision_accepted=true;
      if(mode!="moving" && !reached) {
        p::EventNotice event{};
        while(s.take_event(event)) if(event.event.event==1 && event.event.request_id==goal_id) {
          require(!event.retired_input && event.input_epoch==press_epoch,"natural REACHED was retired");
          require(s.input_epoch()==press_epoch,"natural REACHED changed press epoch");
          reached=true; reached_event=event.event.event_id; reached_stamp=event.event.stamp_ms;
        }
      }
      for(int n=0;n<32;++n) {
        p::Outbound o{}; if(!s.poll_outbound(now(),o)) break;
        auto sent=sendto(fd,o.bytes.data(),o.bytes.size(),0,reinterpret_cast<sockaddr*>(&dst),sizeof(dst));
        require(sent==static_cast<ssize_t>(o.bytes.size()),"sendto");
        require(s.report_sent(o.token,true,now()),"report sent");
        if(o.type==w::Type::Control) {
          auto c=decode_control(o); if(mode!="ack_lost") require(c.operation!=5,"unexpected STOP");
        } else if(mode!="moving" && reached && o.type==w::Type::Response && o.request_id==reached_event) {
          if(!ack_sent) { ack_sent=true; ack_at=now(); }
          else if(busy && retransmitted) ack_again=true;
        }
      }
      if(mode=="moving" && revision && s.motion_locked()) {
        throw std::runtime_error("moving action lost authorization");
      }
      if(mode=="moving" && moving_link && revision_accepted && leases>=leases_at_moving+2 && now()-moving_at>=350) {
        require(s.input_epoch()==press_epoch && !s.motion_locked(),"moving action lost authorization");
        require(p6_test_observation::finish(),"observation marker");
        std::cout<<"PEER_MOVING flags=0x06 revision2=ACCEPTED additional_leases="<<(leases-leases_at_moving)<<" STOP=NO\n";
        close(fd); return 0;
      }
      if(mode!="moving" && reached && ack_sent && !continuation && now()-ack_at>=50 && ready &&
         (last_link_flags&7)==7 && ref.stamp_ms!=reached_stamp &&
         static_cast<uint32_t>(ref.stamp_ms-reached_stamp)<0x80000000u) {
        p::ActionFeedback snap{};
        if(s.latest_action(h,now(),400,snap) && (snap.value.phase_flags&0x20)) {
          require(s.input_epoch()==press_epoch && !s.motion_locked(),"old press retired before continuation");
          require(s.submit_goal(h,w::ControlOperation::DriveGoal,2,1,5,200,press_epoch,now(),continuation_id)==p::Submit::Ok,"same press continuation");
          continuation=true;
        }
      }
      if(mode=="ack_lost" && busy && retransmitted && ack_again) {
        uint32_t id=0;
        require(s.input_epoch()!=press_epoch &&
          s.submit_goal(h,w::ControlOperation::DriveGoal,3,1,5,200,press_epoch,now(),id)==p::Submit::NotReady,
          "lost ACK or BUSY revived the previous press");
        p::EventNotice notice{};
        while(s.take_event(notice)) require(notice.event.event_id!=reached_event,"duplicate REACHED notice");
        require(p6_test_observation::finish(),"observation marker");
        std::cout<<"PEER_ACK_LOSS local_send=SUCCESS peer_ack_until_goal=DROPPED next_goal=BUSY event_retransmitted=YES ack_retried=YES old_epoch=RETIRED\n";
        close(fd); return 0;
      }
    }
    throw std::runtime_error("bounded peer test timeout");
  } catch(const std::exception &e) {
    (void)p6_test_observation::finish();
    if(fd>=0) close(fd);
    std::cerr<<"MOTION_PEER_FAIL "<<e.what()<<"\n"; return 1;
  }
}
