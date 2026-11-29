// Explicitly built test helper, no socket or device I/O and never installed.
#include "washbot_base_driver/protocol6_spray.hpp"
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>
namespace s=washbot_base_driver::protocol6_spray;
namespace p=washbot_base_driver::protocol6_rc1;
template<class T> void emit(const char *key,const std::optional<T> &value) {
  std::cout << " " << key << "=";
  if (value) std::cout << +*value; else std::cout << "-";
}
int main(int argc,char **argv) {
  try {
    if (argc==5 && std::string(argv[1])=="encode") {
      int mask=std::stoi(argv[2]), value=std::stoi(argv[3]);
      unsigned long request=std::stoul(argv[4]);
      if (request==0 || request>std::numeric_limits<uint32_t>::max()) return 2;
      s::CommandBody b{}; b.mask=static_cast<uint8_t>(mask);
      if (mask==1 && value>=0 && value<=65535) b.height_mm=static_cast<uint16_t>(value);
      else if (mask==2 && value>=-32768 && value<=32767) b.pitch_mrad=static_cast<int16_t>(value);
      else if (mask==4 && value>=0 && value<=255) b.water=static_cast<uint8_t>(value);
      else if (mask==8 && value>=0 && value<=255) b.foam=static_cast<uint8_t>(value);
      else return 2;
      std::vector<uint8_t> raw;
      if (s::encode_command({0x0102030405060708ULL,1,static_cast<uint32_t>(request)},
                            b,static_cast<uint16_t>(request),raw)!=p::Error::Ok) return 3;
      for (auto byte:raw) std::cout << std::hex << std::setfill('0') << std::setw(2) << +byte;
      std::cout << "\n";
      return 0;
    }
    if (argc==3 && std::string(argv[1])=="decode") {
      std::string text(argv[2]);
      if (text.size()%2 || text.size()>148) return 2;
      std::vector<uint8_t> raw;
      for (std::size_t i=0;i<text.size();i+=2) {
        auto byte=text.substr(i,2);
        if (byte.find_first_not_of("0123456789abcdefABCDEF")!=std::string::npos) return 2;
        raw.push_back(static_cast<uint8_t>(std::stoul(byte,nullptr,16)));
      }
      s::State state{}; uint16_t seq=0;
      if (s::decode_state(raw.data(),raw.size(),state,seq)!=p::Error::Ok) return 3;
      std::cout << "boot=" << state.boot_id << " seq=" << seq
                << " stamp=" << state.stamp_ms << " session=" << state.session_id
                << " request=" << state.request_id << " available=" << +state.available_mask
                << " valid=" << +state.valid_mask << " reached=" << +state.reached_mask
                << " fault=" << +state.fault << " motion=" << +state.axis_motion;
      emit("height",state.height_mm()); emit("pitch",state.pitch_mrad());
      emit("water",state.water_output()); emit("foam",state.foam_output());
      emit("height_reached",state.height_reached()); emit("pitch_reached",state.pitch_reached());
      emit("height_motion",state.height_motion()); emit("pitch_motion",state.pitch_motion());
      std::cout << "\n";
      return 0;
    }
  } catch (const std::exception &) { return 2; }
  return 2;
}
