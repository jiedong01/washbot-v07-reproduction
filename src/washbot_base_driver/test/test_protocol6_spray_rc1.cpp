#include "washbot_base_driver/protocol6_spray.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cstdint>
#include <limits>
#include <vector>

namespace s = washbot_base_driver::protocol6_spray;
namespace p = washbot_base_driver::protocol6_rc1;
using p::Error;
using p::Frame;
using p::Direction;
namespace {
// Literal independent vectors: protocol6.md section 15.13.
const std::vector<uint8_t> water = {
  0xaa,0x55,0x06,0x15,0x01,0x00,0x18,0x00,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
  0x01,0x00,0x00,0x00,0x2d,0x01,0x00,0x00,0x04,0x01,0x00,0x00,0x00,0x00,0x00,0x00,0xd9,0x21};
const std::vector<uint8_t> state = {
  0xaa,0x55,0x06,0x15,0x01,0x00,0x20,0x00,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
  0xd0,0xe2,0x01,0x00,0x01,0x00,0x00,0x00,0x2d,0x01,0x00,0x00,0xf4,0x01,0x00,0x00,
  0x01,0x00,0x0d,0x0d,0x01,0x00,0x02,0x00,0x90,0x8a};
const s::Context ctx{0x0102030405060708ULL, 1, 301};
void fix_crc(std::vector<uint8_t> &v) {
  uint16_t c=0xffff;
  for (std::size_t i=0;i+2<v.size();++i) {
    c^=v[i];
    for(int b=0;b<8;++b) c=(c&1)?uint16_t((c>>1)^0xa001):uint16_t(c>>1);
  }
  v[v.size()-2]=uint8_t(c); v[v.size()-1]=uint8_t(c>>8);
}
Frame parse(const std::vector<uint8_t> &bytes,Direction d) {
  Frame f;
  EXPECT_EQ(p::decode_envelope(bytes.data(),bytes.size(),d,f),Error::Ok);
  return f;
}
void expect_invalid_state(std::size_t offset,uint8_t value) {
  auto raw=state; raw.at(8+offset)=value; fix_crc(raw);
  Frame f=parse(raw,Direction::McuToHost);
  s::State out{}; out.boot_id=0xabc; out.valid_mask=0x55;
  EXPECT_EQ(s::unpack_state(f,out),Error::InvalidPayload) << offset;
  EXPECT_EQ(out.boot_id,0xabcu); EXPECT_EQ(out.valid_mask,0x55);
  uint16_t seq=444;
  EXPECT_EQ(s::decode_state(raw.data(),raw.size(),out,seq),Error::InvalidPayload);
  EXPECT_EQ(out.boot_id,0xabcu); EXPECT_EQ(out.valid_mask,0x55); EXPECT_EQ(seq,444);
}
}
TEST(Protocol6Spray, IndependentGoldenWaterRequest) {
  s::CommandBody b{}; b.mask=s::kWater; b.water=1;
  std::array<uint8_t,8> body{};
  ASSERT_EQ(s::encode_body(b,body),Error::Ok);
  EXPECT_EQ((std::array<uint8_t,8>{4,1,0,0,0,0,0,0}),body);
  std::vector<uint8_t> bytes;
  ASSERT_EQ(s::encode_command(ctx,b,1,bytes),Error::Ok);
  EXPECT_EQ(bytes,water);
  auto f=parse(water,Direction::HostToMcu); s::Context decoded{}; s::CommandBody back{};
  ASSERT_EQ(s::unpack_command(f,decoded,back),Error::Ok);
  EXPECT_EQ(decoded.boot_id,ctx.boot_id); EXPECT_EQ(decoded.session_id,1u); EXPECT_EQ(decoded.request_id,301u);
  EXPECT_EQ(back.mask,4); EXPECT_EQ(back.water,1);
}
TEST(Protocol6Spray, IndependentGoldenState) {
  auto f=parse(state,Direction::McuToHost);
  EXPECT_EQ(p::validate_payload(f,Direction::McuToHost),Error::OpaqueDevicePayload);
  s::State a{}; uint16_t seq=0;
  ASSERT_EQ(s::decode_state(state.data(),state.size(),a,seq),Error::Ok);
  EXPECT_EQ(seq,1); EXPECT_EQ(a.boot_id,ctx.boot_id); EXPECT_EQ(a.stamp_ms,123600u);
  EXPECT_TRUE(s::matches_context(a,ctx)); EXPECT_EQ(a.height_mm(),500);
  EXPECT_FALSE(a.pitch_mrad().has_value()); EXPECT_EQ(a.water_output(),true);
  EXPECT_EQ(a.foam_output(),false); EXPECT_EQ(a.height_reached(),true);
  EXPECT_FALSE(a.pitch_reached().has_value()); EXPECT_EQ(a.height_motion(),2);
  EXPECT_FALSE(a.pitch_motion().has_value()); EXPECT_EQ(a.fault,0);
  EXPECT_TRUE(a.available(s::kHeight)); EXPECT_FALSE(a.available(s::kPitch));
}
TEST(Protocol6Spray, FourSingleMasksAndEndianBoundaries) {
  struct Case { s::CommandBody body; std::array<uint8_t,8> expected; };
  const Case cases[] = {
    {{1,0,0,0,0x1234,0},{1,0,0,0,0x34,0x12,0,0}},
    {{1,0,0,0,0xffff,0},{1,0,0,0,0xff,0xff,0,0}},
    {{2,0,0,0,0,-32768},{2,0,0,0,0,0,0x00,0x80}},
    {{2,0,0,0,0,32767},{2,0,0,0,0,0,0xff,0x7f}},
    {{2,0,0,0,0,-1},{2,0,0,0,0,0,0xff,0xff}},
    {{4,0,0,0,0,0},{4,0,0,0,0,0,0,0}},
    {{4,1,0,0,0,0},{4,1,0,0,0,0,0,0}},
    {{8,0,0,0,0,0},{8,0,0,0,0,0,0,0}},
    {{8,0,1,0,0,0},{8,0,1,0,0,0,0,0}}};
  for (const auto &c:cases) {
    std::array<uint8_t,8> out{}; s::CommandBody back{};
    ASSERT_EQ(s::encode_body(c.body,out),Error::Ok); EXPECT_EQ(out,c.expected);
    ASSERT_EQ(s::decode_body(c.expected,back),Error::Ok);
    EXPECT_EQ(back.mask,c.body.mask); EXPECT_EQ(back.height_mm,c.body.height_mm);
    EXPECT_EQ(back.pitch_mrad,c.body.pitch_mrad); EXPECT_EQ(back.water,c.body.water); EXPECT_EQ(back.foam,c.body.foam);
  }
}
TEST(Protocol6Spray, InvalidBodyNeverWritesOutput) {
  const std::array<std::array<uint8_t,8>,12> invalid{{
    {{0,0,0,0,0,0,0,0}},{{3,0,0,0,0,0,0,0}},{{12,0,0,0,0,0,0,0}},
    {{0x10,0,0,0,0,0,0,0}},{{0x84,0,0,0,0,0,0,0}},{{4,2,0,0,0,0,0,0}},
    {{8,0,2,0,0,0,0,0}},{{4,0,0,1,0,0,0,0}},{{8,1,0,0,0,0,0,0}},
    {{4,0,1,0,0,0,0,0}},{{2,0,0,0,1,0,0,0}},{{1,0,0,0,0,0,0,1}}}};
  for(const auto &raw:invalid) {
    SCOPED_TRACE(int(raw[0]));
    s::CommandBody sentinel{}; sentinel.mask=77; sentinel.height_mm=1234;
    EXPECT_EQ(s::decode_body(raw,sentinel),Error::InvalidPayload);
    EXPECT_EQ(sentinel.mask,77); EXPECT_EQ(sentinel.height_mm,1234);
    s::CommandBody b{raw[0],raw[1],raw[2],raw[3],uint16_t(raw[4]|(raw[5]<<8)),
      static_cast<int16_t>(int(raw[6])+(int(raw[7])<<8) - (raw[7]&0x80 ? 65536 : 0))};
    std::array<uint8_t,8> out{}; out.fill(0xab);
    EXPECT_EQ(s::encode_body(b,out),Error::InvalidPayload);
    for(auto v:out) EXPECT_EQ(v,0xab);
  }
}
TEST(Protocol6Spray, ContextShapeAndAtomicOutput) {
  s::CommandBody b{}; b.mask=4; b.water=1;
  for (auto c:{s::Context{0,1,1},s::Context{1,0,1},s::Context{1,1,0}}) {
    Frame f{}; f.seq=99; f.payload={7};
    EXPECT_EQ(s::pack_command(c,b,1,f),Error::InvalidPayload);
    EXPECT_EQ(f.seq,99); EXPECT_EQ(f.payload,(std::vector<uint8_t>{7}));
    std::vector<uint8_t> out{7,8};
    EXPECT_EQ(s::encode_command(c,b,1,out),Error::InvalidPayload);
    EXPECT_EQ(out,(std::vector<uint8_t>{7,8}));
  }
  auto f=parse(water,Direction::HostToMcu); f.payload[16]=3;
  s::Context c{99,88,77}; s::CommandBody out{}; out.mask=66;
  EXPECT_EQ(s::unpack_command(f,c,out),Error::InvalidPayload);
  EXPECT_EQ(c.boot_id,99u); EXPECT_EQ(c.session_id,88u); EXPECT_EQ(out.mask,66);
  f.type=p::Type::Camera;
  EXPECT_EQ(s::unpack_command(f,c,out),Error::WrongType);
}
TEST(Protocol6Spray, StateRejectsEveryWireRestriction) {
  expect_invalid_state(24,2); expect_invalid_state(25,2);
  expect_invalid_state(26,0x8d); expect_invalid_state(27,0x8d);
  expect_invalid_state(27,0x0f); // pitch valid while not available
  expect_invalid_state(28,4); expect_invalid_state(28,2); // non-axis / invalid pitch
  expect_invalid_state(29,3); expect_invalid_state(30,0x10);
  expect_invalid_state(30,3); expect_invalid_state(30,12);
  expect_invalid_state(31,1);
  auto raw=state; for(int i=0;i<8;++i) raw[8+i]=0; fix_crc(raw);
  auto f=parse(raw,Direction::McuToHost); s::State a{};
  EXPECT_EQ(s::unpack_state(f,a),Error::InvalidPayload);
}
TEST(Protocol6Spray, UnknownAndUnavailableDoNotBecomeSuccess) {
  auto raw=state;
  raw[8+26]=0x0d; raw[8+27]=0x0c; raw[8+28]=0; raw[8+29]=2; raw[8+30]=0;
  raw[8+20]=0xcd; raw[8+21]=0xab; raw[8+22]=0; raw[8+23]=0x80; fix_crc(raw);
  s::State a{}; uint16_t seq=0;
  ASSERT_EQ(s::decode_state(raw.data(),raw.size(),a,seq),Error::Ok);
  EXPECT_TRUE(a.available(s::kHeight)); EXPECT_FALSE(a.available(s::kPitch));
  EXPECT_FALSE(a.height_mm().has_value()); EXPECT_FALSE(a.pitch_mrad().has_value());
  EXPECT_FALSE(a.height_reached().has_value()); EXPECT_FALSE(a.height_motion().has_value());
  EXPECT_EQ(a.fault,2); EXPECT_EQ(a.height_mm_raw,0xabcd); EXPECT_EQ(a.pitch_mrad_raw,-32768);
  EXPECT_EQ(a.water_output(),true);
  auto other=ctx; other.request_id++; EXPECT_FALSE(s::matches_context(a,other));
  other=ctx; other.boot_id++; EXPECT_FALSE(s::matches_context(a,other));
  other=ctx; other.session_id++; EXPECT_FALSE(s::matches_context(a,other));
  other={0,0,0}; EXPECT_FALSE(s::matches_context(a,other));
  raw[8+27]=0; raw[8+30]=2; fix_crc(raw); // wire accepts motion but it is not interpretable without validity
  ASSERT_EQ(s::decode_state(raw.data(),raw.size(),a,seq),Error::Ok);
  EXPECT_FALSE(a.height_motion().has_value()); EXPECT_FALSE(a.water_output().has_value());
}
TEST(Protocol6Spray, EnvelopeFailuresAreAtomic) {
  auto test=[](std::vector<uint8_t> raw,Error expected) {
    s::State out{}; out.boot_id=123; out.height_mm_raw=321; uint16_t seq=654;
    EXPECT_EQ(s::decode_state(raw.data(),raw.size(),out,seq),expected);
    EXPECT_EQ(out.boot_id,123u); EXPECT_EQ(out.height_mm_raw,321); EXPECT_EQ(seq,654);
  };
  auto raw=state; raw.pop_back(); test(raw,Error::InvalidLength);
  raw=state; raw.back()^=1; test(raw,Error::CrcMismatch);
  test(water,Error::InvalidLength);
  raw=state; raw[3]=0x16; fix_crc(raw); test(raw,Error::WrongType);
  s::State out{}; out.boot_id=99; uint16_t seq=777;
  EXPECT_EQ(s::decode_state(nullptr,0,out,seq),Error::NullInput);
  EXPECT_EQ(out.boot_id,99u); EXPECT_EQ(seq,777);
}


TEST(Protocol6Spray, ValidStateRetainsSignedExtremesAndZeroIds) {
  auto raw=state;
  for(int i=0;i<8;++i) raw[8+12+i]=0; // session/request may be zero on periodic state
  raw[8+20]=0xff; raw[8+21]=0xff;
  raw[8+22]=0x00; raw[8+23]=0x80;
  raw[8+26]=0x0f; raw[8+27]=0x0f; raw[8+28]=0x02; raw[8+29]=1; raw[8+30]=0x09;
  fix_crc(raw);
  s::State st{}; uint16_t seq=0;
  ASSERT_EQ(s::decode_state(raw.data(),raw.size(),st,seq),Error::Ok);
  EXPECT_EQ(st.height_mm(),65535); EXPECT_EQ(st.pitch_mrad(),-32768);
  EXPECT_EQ(st.height_reached(),false); EXPECT_EQ(st.pitch_reached(),true);
  EXPECT_EQ(st.height_motion(),1); EXPECT_EQ(st.pitch_motion(),2);
  EXPECT_EQ(st.fault,1); EXPECT_EQ(st.session_id,0u); EXPECT_EQ(st.request_id,0u);
  EXPECT_FALSE(s::matches_context(st,{ctx.boot_id,0,0}));
}
TEST(Protocol6Spray, DirectionAndBadBodyLeaveEveryOutputUntouched) {
  Frame f{}; f.type=p::Type::Event; f.seq=88; f.payload={9,8};
  EXPECT_EQ(p::decode_envelope(state.data(),state.size(),Direction::HostToMcu,f),Error::InvalidLength);
  EXPECT_EQ(f.type,p::Type::Event); EXPECT_EQ(f.seq,88); EXPECT_EQ(f.payload,(std::vector<uint8_t>{9,8}));
  s::CommandBody bad{}; bad.mask=12; bad.water=1; bad.foam=1;
  EXPECT_EQ(s::pack_command(ctx,bad,3,f),Error::InvalidPayload);
  EXPECT_EQ(f.type,p::Type::Event); EXPECT_EQ(f.seq,88); EXPECT_EQ(f.payload,(std::vector<uint8_t>{9,8}));
  std::vector<uint8_t> raw{1,2,3};
  EXPECT_EQ(s::encode_command(ctx,bad,3,raw),Error::InvalidPayload);
  EXPECT_EQ(raw,(std::vector<uint8_t>{1,2,3}));
  auto wrong=parse(state,Direction::McuToHost);
  s::Context context{91,92,93}; s::CommandBody body{}; body.mask=94;
  EXPECT_EQ(s::unpack_command(wrong,context,body),Error::InvalidLength);
  EXPECT_EQ(context.boot_id,91u); EXPECT_EQ(context.session_id,92u); EXPECT_EQ(context.request_id,93u);
  EXPECT_EQ(body.mask,94);
  s::State out{}; out.boot_id=95;
  wrong.type=p::Type::Camera;
  EXPECT_EQ(s::unpack_state(wrong,out),Error::WrongType); EXPECT_EQ(out.boot_id,95u);
}

TEST(Protocol6Spray, AccessorsRejectMutatedOrManuallyConstructedInvalidState) {
  auto rejects=[](const s::State &value) {
    EXPECT_FALSE(value.structurally_valid());
    EXPECT_FALSE(value.available(s::kHeight)); EXPECT_FALSE(value.available(s::kPitch));
    EXPECT_FALSE(value.available(s::kWater)); EXPECT_FALSE(value.available(s::kFoam));
    EXPECT_FALSE(value.height_mm().has_value()); EXPECT_FALSE(value.pitch_mrad().has_value());
    EXPECT_FALSE(value.water_output().has_value()); EXPECT_FALSE(value.foam_output().has_value());
    EXPECT_FALSE(value.height_reached().has_value()); EXPECT_FALSE(value.pitch_reached().has_value());
    EXPECT_FALSE(value.height_motion().has_value()); EXPECT_FALSE(value.pitch_motion().has_value());
    EXPECT_FALSE(s::matches_context(value,ctx));
  };
  rejects(s::State{}); // zero boot and all fields defaulted
  s::State manual{}; manual.boot_id=1; manual.valid_mask=s::kWater; manual.water_raw=1;
  rejects(manual); // valid without available
  manual.available_mask=s::kWater; manual.water_raw=2;
  rejects(manual); // GPIO raw value outside 0/1
  manual.water_raw=1; manual.boot_id=0;
  rejects(manual);

  s::State good{}; uint16_t seq=0;
  ASSERT_EQ(s::decode_state(state.data(),state.size(),good,seq),Error::Ok);
  ASSERT_TRUE(good.structurally_valid());
  ASSERT_TRUE(good.available(s::kHeight)); ASSERT_TRUE(good.available(s::kWater));
  ASSERT_FALSE(good.available(s::kPitch)); ASSERT_TRUE(good.available(s::kFoam));
  ASSERT_EQ(good.height_mm(),500); ASSERT_FALSE(good.pitch_mrad().has_value());
  ASSERT_EQ(good.water_output(),true); ASSERT_EQ(good.foam_output(),false);
  ASSERT_EQ(good.height_reached(),true); ASSERT_FALSE(good.pitch_reached().has_value());
  ASSERT_EQ(good.height_motion(),2); ASSERT_FALSE(good.pitch_motion().has_value());

  std::vector<s::State> bad;
  auto add=[&](auto change) { auto value=good; change(value); bad.push_back(value); };
  add([](auto &v){ v.boot_id=0; });
  add([](auto &v){ v.water_raw=2; });
  add([](auto &v){ v.foam_raw=2; });
  add([](auto &v){ v.available_mask=0; });
  add([](auto &v){ v.available_mask|=0x80; });
  add([](auto &v){ v.valid_mask|=0x80; });
  add([](auto &v){ v.valid_mask|=s::kPitch; });
  add([](auto &v){ v.reached_mask|=s::kWater; });
  add([](auto &v){ v.reached_mask|=s::kPitch; });
  add([](auto &v){ v.fault=3; });
  add([](auto &v){ v.axis_motion=3; });
  add([](auto &v){ v.axis_motion=12; });
  add([](auto &v){ v.axis_motion=0x10; });
  add([](auto &v){ v.reserved=1; });
  for (std::size_t i=0;i<bad.size();++i) {
    SCOPED_TRACE(i);
    rejects(bad[i]);
  }
}
TEST(Protocol6Spray, StructurallyValidManualStateStillRequiresFieldValidity) {
  s::State value{}; value.boot_id=1; value.available_mask=s::kHeight|s::kWater;
  value.valid_mask=s::kWater; value.water_raw=1; value.height_mm_raw=123;
  value.axis_motion=2; value.fault=2;
  EXPECT_TRUE(value.structurally_valid());
  EXPECT_TRUE(value.available(s::kHeight)); EXPECT_TRUE(value.available(s::kWater));
  EXPECT_FALSE(value.available(s::kPitch)); EXPECT_FALSE(value.height_mm().has_value());
  EXPECT_FALSE(value.height_reached().has_value()); EXPECT_FALSE(value.height_motion().has_value());
  EXPECT_EQ(value.water_output(),true);
  EXPECT_FALSE(value.foam_output().has_value()); EXPECT_FALSE(value.pitch_mrad().has_value());
}

