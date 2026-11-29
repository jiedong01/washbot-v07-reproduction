#pragma once
// P6 reuses the P5 envelope and every non-motion frame. No 0x01 TX in P6.
#include "washbot_base_driver/protocol4.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace washbot::protocol6 {
constexpr uint8_t kReference=0x61, kMotion=0x62, kHeadingState=0x63;
constexpr uint32_t kCapabilities=0xE0; // heading, zero epoch, AUTO_MAPPING
struct Motion {
  uint16_t session=0, boot=0; uint32_t epoch=0;
  int16_t velocity=0; int32_t heading=0;
  uint16_t valid_ms=100, rate_limit=0;
  uint8_t mode=0, flags=5;
};
inline std::vector<uint8_t> encode(uint16_t seq, const Motion &m) {
  if(m.mode>3 || m.valid_ms<50 || m.valid_ms>300 || std::abs(int(m.velocity))>1000 ||
     m.rate_limit>600 || std::abs(int64_t(m.heading))>100000000 ||
     (!m.session || !(m.flags & 1) || (m.flags & ~7)) || (m.mode==1 && (!m.session || !m.boot || !m.epoch)) ||
     (m.mode!=1 && (m.velocity || m.rate_limit))) throw std::invalid_argument("P6 motion range");
  std::vector<uint8_t> p; using namespace protocol4::wire;
  push_u16(p,m.session);push_u16(p,m.boot);push_u32(p,m.epoch);
  push_i16(p,m.velocity);push_i32(p,m.heading);push_u16(p,m.valid_ms);
  push_u16(p,m.rate_limit);p.push_back(m.mode);p.push_back(m.flags);
  return protocol4::encode_envelope(static_cast<protocol4::MessageType>(kMotion),seq,p);
}
inline std::vector<uint8_t> reference(uint16_t seq,uint16_t session,uint16_t boot,uint32_t epoch) {
  if(!session || !boot || !epoch) throw std::invalid_argument("P6 reference identity");
  std::vector<uint8_t> p; using namespace protocol4::wire;
  push_u16(p,session);push_u16(p,boot);push_u32(p,epoch);p.push_back(1);
  return protocol4::encode_envelope(static_cast<protocol4::MessageType>(kReference),seq,p);
}
// Called AFTER arbitration, watchdog, acceleration and ultrasonic/safety limits.
// Twist angular.z is rad/s. The MCU receives an absolute continuous local angle
// and a hard angular rate ceiling. Repeated targets never accumulate in MCU.
inline Motion from_twist(uint16_t session,uint16_t boot,uint32_t epoch,
  double actual_local,double v,double w,double max_v,double max_w,uint8_t mode,int valid_ms) {
  Motion m;m.session=session;m.boot=boot;m.epoch=epoch;m.mode=mode;m.valid_ms=valid_ms;
  if(!std::isfinite(v)||!std::isfinite(w)||!std::isfinite(actual_local) ||
     std::abs(actual_local)>99999. || !std::isfinite(max_v) || max_v<0 ||
     !std::isfinite(max_w) || max_w<0) {m.mode=2;actual_local=0.;}
  if(m.mode==1 && std::abs(v)<0.0005 && std::abs(w)<0.0005) m.mode=0;
  if(m.mode==1) {
    v=std::clamp(v,-max_v,max_v);w=std::clamp(w,-max_w,max_w);
    m.velocity=std::lround(v*1000);m.rate_limit=std::lround(std::abs(w)*1000);
    m.heading=std::lround((actual_local+w*0.25)*1000);
  } else {m.heading=std::lround(actual_local*1000);}
  return m;
}
}
