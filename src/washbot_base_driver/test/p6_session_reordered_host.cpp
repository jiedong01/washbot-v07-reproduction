// Host half of the isolated peer reorder test. Inputs and response are from
// the independent peer, never from a real socket or device.
#define main original_session_tests_main
#include "test_p6_session.cpp"
#undef main
#include <fstream>
#include <iterator>

static std::vector<uint8_t> read_bytes(const char *path) {
  std::ifstream f(path,std::ios::binary); CHECK(f.good());
  return {std::istreambuf_iterator<char>(f),{}};
}
static std::vector<uint8_t> from_hex(const std::string &text) {
  CHECK(text.size()%2==0); std::vector<uint8_t> result;
  for(std::size_t i=0;i<text.size();i+=2) result.push_back(static_cast<uint8_t>(std::stoul(text.substr(i,2),nullptr,16)));
  return result;
}
int main(int argc,char **argv) {
  try {
    CHECK(argc==4); auto stopped=read_bytes(argv[1]); auto cancelled=read_bytes(argv[2]); auto latest_link=read_bytes(argv[3]);
    p::Session s(config()); auto h=open(s); emit_all(s,1003); uint32_t first=0,stop=0,second=0;
    const auto old_epoch=s.input_epoch();
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,1,1,100,200,old_epoch,1004,first)==p::Submit::Ok);
    auto goal=send(s,1004); CHECK(first==3 && reply(s,goal,boot,h.session,0,1005));
    CHECK(s.stop(h.handle,1006,stop)==p::Submit::Ok); auto st=send(s,1006); CHECK(stop==4);
    CHECK(s.receive(peer,stopped.data(),stopped.size(),1007)); CHECK(s.stop_status()==p::StopStatus::Stopped);
    CHECK(send(s,1007).type==w::Type::Response); p::EventNotice n{}; CHECK(s.take_event(n) && n.event.event==5);
    CHECK(s.receive(peer,latest_link.data(),latest_link.size(),1007));
    const auto new_epoch=s.input_epoch(); CHECK(new_epoch!=old_epoch); // synthetic new press
    CHECK(s.submit_goal(h.handle,w::ControlOperation::DriveGoal,2,1,100,200,new_epoch,1008,second)==p::Submit::Ok);
    CHECK(s.receive(peer,cancelled.data(),cancelled.size(),1009));
    CHECK(s.take_event(n) && n.event.event==4 && n.event.request_id==first && n.retired_input && n.input_epoch==old_epoch);
    CHECK(s.input_epoch()==new_epoch && !s.motion_locked() && s.stop_status()==p::StopStatus::Stopped);
    CHECK(reply(s,st,boot,h.session,0,1009)); // late STOP response changes no stop fact
    auto ack=send(s,1009); CHECK(ack.type==w::Type::Response);
    auto next=send(s,1009); CHECK(next.request_id==second && control(next).action_id==2);
    print_vector("ACK",ack); print_vector("GOAL",next); std::cout.flush();
    std::string response_hex; CHECK(static_cast<bool>(std::getline(std::cin,response_hex)));
    auto response=from_hex(response_hex); CHECK(s.receive(peer,response.data(),response.size(),1010));
    CHECK(s.goal_status()==p::Status::Accepted && s.input_epoch()==new_epoch && !s.motion_locked());
    std::cout<<"HOST_REORDER old_CANCELLED=RETIRED action2=PEER_ACCEPTED new_epoch_preserved=YES extra_STOP=NO\n";
    return 0;
  } catch(const std::exception &e) { std::cerr<<"REORDER_HOST_FAIL "<<e.what()<<"\n"; return 1; }
}
