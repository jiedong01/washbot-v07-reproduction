#include "washbot_base_driver/protocol6_spray.hpp"
#include <limits>
#include <utility>

namespace washbot_base_driver::protocol6_spray {
namespace {
uint64_t get(const uint8_t *p,unsigned n) {
  uint64_t v=0;
  for(unsigned i=0;i<n;++i) v |= uint64_t(p[i]) << (8*i);
  return v;
}
void put(std::vector<uint8_t> &p,uint64_t v,unsigned n) {
  for(unsigned i=0;i<n;++i) p.push_back(static_cast<uint8_t>(v >> (8*i)));
}
int16_t signed16(uint16_t v) {
  return v<=uint16_t(std::numeric_limits<int16_t>::max())
    ? static_cast<int16_t>(v)
    : static_cast<int16_t>(-1-static_cast<int32_t>(std::numeric_limits<uint16_t>::max()-v));
}
bool valid_body(const CommandBody &b) {
  return (b.mask==kHeight || b.mask==kPitch || b.mask==kWater || b.mask==kFoam) &&
    b.water<=1 && b.foam<=1 && b.reserved==0 &&
    (b.mask==kWater || b.water==0) && (b.mask==kFoam || b.foam==0) &&
    (b.mask==kHeight || b.height_mm==0) && (b.mask==kPitch || b.pitch_mrad==0);
}
bool valid_state(const State &s) {
  return s.boot_id!=0 && s.water_raw<=1 && s.foam_raw<=1 &&
    !(s.available_mask&0xf0u) && !(s.valid_mask&0xf0u) &&
    !(s.valid_mask&uint8_t(~s.available_mask)) &&
    !(s.reached_mask&0xfcu) && !(s.reached_mask&uint8_t(~s.valid_mask)) &&
    s.fault<=2 && !(s.axis_motion&0xf0u) && (s.axis_motion&3u)!=3u &&
    ((s.axis_motion>>2)&3u)!=3u && s.reserved==0;
}
bool present(uint8_t bits,uint8_t bit) { return (bits&bit)!=0; }
std::optional<uint8_t> motion(uint8_t valid,uint8_t axis,uint8_t bits,unsigned shift) {
  if (!present(valid,axis)) return {};
  auto v=static_cast<uint8_t>((bits>>shift)&3u);
  if (v==1 || v==2) return v;
  return {};
}
}
bool State::structurally_valid() const { return valid_state(*this); }
bool State::available(uint8_t bit) const {
  return structurally_valid() &&
    (bit==kHeight || bit==kPitch || bit==kWater || bit==kFoam) && present(available_mask,bit);
}
std::optional<uint16_t> State::height_mm() const {
  if (!structurally_valid() || !present(valid_mask,kHeight)) return {};
  return height_mm_raw;
}
std::optional<int16_t> State::pitch_mrad() const {
  if (!structurally_valid() || !present(valid_mask,kPitch)) return {};
  return pitch_mrad_raw;
}
std::optional<bool> State::water_output() const {
  if (!structurally_valid() || !present(valid_mask,kWater)) return {};
  return water_raw!=0;
}
std::optional<bool> State::foam_output() const {
  if (!structurally_valid() || !present(valid_mask,kFoam)) return {};
  return foam_raw!=0;
}
std::optional<bool> State::height_reached() const {
  if (!structurally_valid() || !present(valid_mask,kHeight)) return {};
  return present(reached_mask,kHeight);
}
std::optional<bool> State::pitch_reached() const {
  if (!structurally_valid() || !present(valid_mask,kPitch)) return {};
  return present(reached_mask,kPitch);
}
std::optional<uint8_t> State::height_motion() const {
  if (!structurally_valid()) return {};
  return motion(valid_mask,kHeight,axis_motion,0);
}
std::optional<uint8_t> State::pitch_motion() const {
  if (!structurally_valid()) return {};
  return motion(valid_mask,kPitch,axis_motion,2);
}

wire::Error encode_body(const CommandBody &b,std::array<uint8_t,8> &out) {
  if (!valid_body(b)) return wire::Error::InvalidPayload;
  const auto pitch=static_cast<uint16_t>(b.pitch_mrad);
  const std::array<uint8_t,8> copy{{b.mask,b.water,b.foam,b.reserved,
    static_cast<uint8_t>(b.height_mm),static_cast<uint8_t>(b.height_mm>>8),
    static_cast<uint8_t>(pitch),static_cast<uint8_t>(pitch>>8)}};
  out=copy;
  return wire::Error::Ok;
}
wire::Error decode_body(const std::array<uint8_t,8> &raw,CommandBody &out) {
  CommandBody b{};
  b.mask=raw[0]; b.water=raw[1]; b.foam=raw[2]; b.reserved=raw[3];
  b.height_mm=static_cast<uint16_t>(get(raw.data()+4,2));
  b.pitch_mrad=signed16(static_cast<uint16_t>(get(raw.data()+6,2)));
  if (!valid_body(b)) return wire::Error::InvalidPayload;
  out=b;
  return wire::Error::Ok;
}
wire::Error pack_command(const Context &ctx,const CommandBody &b,uint16_t seq,wire::Frame &out) {
  if (!ctx.boot_id || !ctx.session_id || !ctx.request_id) return wire::Error::InvalidPayload;
  std::array<uint8_t,8> body{};
  const auto error=encode_body(b,body);
  if (error!=wire::Error::Ok) return error;
  wire::Frame copy; copy.type=wire::Type::Spray; copy.seq=seq;
  copy.payload.reserve(24);
  put(copy.payload,ctx.boot_id,8); put(copy.payload,ctx.session_id,4); put(copy.payload,ctx.request_id,4);
  copy.payload.insert(copy.payload.end(),body.begin(),body.end());
  out=std::move(copy);
  return wire::Error::Ok;
}
wire::Error unpack_command(const wire::Frame &frame,Context &ctx,CommandBody &out) {
  if (frame.type!=wire::Type::Spray) return wire::Error::WrongType;
  if (frame.payload.size()!=24) return wire::Error::InvalidLength;
  const auto *p=frame.payload.data();
  Context copy{get(p,8),static_cast<uint32_t>(get(p+8,4)),static_cast<uint32_t>(get(p+12,4))};
  if (!copy.boot_id || !copy.session_id || !copy.request_id) return wire::Error::InvalidPayload;
  std::array<uint8_t,8> bytes{};
  for (std::size_t i=0;i<bytes.size();++i) bytes[i]=p[16+i];
  CommandBody body{};
  const auto error=decode_body(bytes,body);
  if (error!=wire::Error::Ok) return error;
  ctx=copy; out=body;
  return wire::Error::Ok;
}
wire::Error encode_command(const Context &ctx,const CommandBody &b,uint16_t seq,std::vector<uint8_t> &out) {
  wire::Frame f;
  const auto error=pack_command(ctx,b,seq,f);
  if (error!=wire::Error::Ok) return error;
  return wire::encode_envelope(f,wire::Direction::HostToMcu,out);
}
wire::Error unpack_state(const wire::Frame &frame,State &out) {
  if (frame.type!=wire::Type::Spray) return wire::Error::WrongType;
  if (frame.payload.size()!=32) return wire::Error::InvalidLength;
  const auto *p=frame.payload.data();
  State copy{};
  copy.boot_id=get(p,8); copy.stamp_ms=static_cast<uint32_t>(get(p+8,4));
  copy.session_id=static_cast<uint32_t>(get(p+12,4)); copy.request_id=static_cast<uint32_t>(get(p+16,4));
  copy.height_mm_raw=static_cast<uint16_t>(get(p+20,2));
  copy.pitch_mrad_raw=signed16(static_cast<uint16_t>(get(p+22,2)));
  copy.water_raw=p[24]; copy.foam_raw=p[25]; copy.available_mask=p[26]; copy.valid_mask=p[27];
  copy.reached_mask=p[28]; copy.fault=p[29]; copy.axis_motion=p[30]; copy.reserved=p[31];
  if (!copy.structurally_valid()) return wire::Error::InvalidPayload;
  out=copy;
  return wire::Error::Ok;
}
wire::Error decode_state(const uint8_t *bytes,std::size_t size,State &out,uint16_t &seq) {
  wire::Frame f;
  auto error=wire::decode_envelope(bytes,size,wire::Direction::McuToHost,f);
  if (error!=wire::Error::Ok) return error;
  State copy{};
  error=unpack_state(f,copy);
  if (error!=wire::Error::Ok) return error;
  out=copy; seq=f.seq;
  return wire::Error::Ok;
}
bool matches_context(const State &state,const Context &ctx) {
  return state.structurally_valid() && ctx.boot_id!=0 && ctx.session_id!=0 && ctx.request_id!=0 &&
    state.boot_id==ctx.boot_id && state.session_id==ctx.session_id && state.request_id==ctx.request_id;
}
}  // namespace washbot_base_driver::protocol6_spray
