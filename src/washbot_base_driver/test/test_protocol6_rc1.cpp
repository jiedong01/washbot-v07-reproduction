#include "washbot_base_driver/protocol6_rc1.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>
namespace p6 = washbot_base_driver::protocol6_rc1;
using p6::Direction;
using p6::Error;
using p6::Frame;
using p6::Type;
namespace {
// Literal frames copied independently from protocol6.md section 15.
// They demonstrate field layouts and CRC, not real-world execution readiness.
const std::vector<std::vector<uint8_t>> kGolden = {
  {0xaa, 0x55, 0x06, 0x23, 0x01, 0x00, 0x18, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x08, 0xe2, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x07, 0x00, 0x00, 0x34, 0x41},
  {0xaa, 0x55, 0x06, 0x20, 0x01, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x64, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x99, 0xbb},
  {0xaa, 0x55, 0x06, 0x20, 0x02, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x65, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00, 0xc8, 0x00, 0x02, 0x00, 0x08, 0xe2, 0x01, 0x00, 0xab, 0x78},
  {0xaa, 0x55, 0x06, 0x20, 0x03, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x66, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xc8, 0x00, 0x04, 0x00, 0x08, 0xe2, 0x01, 0x00, 0x4f, 0xd2},
  {0xaa, 0x55, 0x06, 0x20, 0x04, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x67, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0x00, 0x60, 0xdc},
  {0xaa, 0x55, 0x06, 0x20, 0x05, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x68, 0x00, 0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0xa3, 0xfe, 0xff, 0xff, 0xc8, 0x00, 0x03, 0x00, 0x08, 0xe2, 0x01, 0x00, 0xb6, 0x4f},
  {0xaa, 0x55, 0x06, 0x21, 0x01, 0x00, 0x18, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x65, 0x00, 0x00, 0x00, 0x02, 0x00, 0x20, 0x02, 0x00, 0x00, 0x00, 0x00, 0xd3, 0x54},
  {0xaa, 0x55, 0x06, 0x22, 0x01, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0xf5, 0x01, 0x00, 0x00, 0x65, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x40, 0xe2, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x57, 0xa8},
  {0xaa, 0x55, 0x06, 0x21, 0x01, 0x00, 0x18, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0xf5, 0x01, 0x00, 0x00, 0x01, 0x00, 0x22, 0x00, 0x00, 0x00, 0x00, 0x00, 0x2c, 0x1e},
  {0xaa, 0x55, 0x06, 0x22, 0x02, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0xf6, 0x01, 0x00, 0x00, 0x67, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x6c, 0xe2, 0x01, 0x00, 0x05, 0x00, 0x00, 0x00, 0x46, 0xa7},
  {0xaa, 0x55, 0x06, 0x24, 0x01, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x08, 0xe2, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00, 0xce, 0xff, 0xff, 0xff, 0xfa, 0x00, 0x00, 0x00, 0x32, 0x00, 0xec, 0xff, 0x03, 0x00, 0x00, 0x00, 0xc0, 0xe1},
  {0xaa, 0x55, 0x06, 0x25, 0x01, 0x00, 0x40, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x08, 0xe2, 0x01, 0x00, 0x03, 0xe2, 0x01, 0x00, 0x04, 0xe2, 0x01, 0x00, 0x05, 0xe2, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0xfe, 0xff, 0xff, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4f, 0x26, 0x00, 0x00, 0x4f, 0x03, 0x01, 0x00, 0x0e, 0xa9},
  {0xaa, 0x55, 0x06, 0x16, 0x01, 0x00, 0x14, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0xc9, 0x00, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0xf8, 0xbe},
  {0xaa, 0x55, 0x06, 0x16, 0x01, 0x00, 0x20, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x6c, 0xe2, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0xc9, 0x00, 0x00, 0x00, 0x6b, 0xe2, 0x01, 0x00, 0xb0, 0x04, 0x02, 0x02, 0x02, 0x07, 0x00, 0x00, 0x2e, 0xaa},
  {0xaa, 0x55, 0x06, 0x15, 0x01, 0x00, 0x18, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x2d, 0x01, 0x00, 0x00, 0x04, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xd9, 0x21},
  {0xaa, 0x55, 0x06, 0x15, 0x01, 0x00, 0x20, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0xd0, 0xe2, 0x01, 0x00, 0x01, 0x00, 0x00, 0x00, 0x2d, 0x01, 0x00, 0x00, 0xf4, 0x01, 0x00, 0x00, 0x01, 0x00, 0x0d, 0x0d, 0x01, 0x00, 0x02, 0x00, 0x90, 0x8a},
  {0xaa, 0x55, 0x06, 0x20, 0x06, 0x00, 0x24, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x69, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x14, 0xa6},
  {0xaa, 0x55, 0x06, 0x26, 0x01, 0x00, 0x3a, 0x00, 0x08, 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x00, 0x00, 0x00, 0x6c, 0xe2, 0x01, 0x00, 0x58, 0xe2, 0x01, 0x00, 0x0a, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x65, 0x00, 0x00, 0x00, 0xe8, 0x03, 0x00, 0x00, 0x8a, 0x02, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x50, 0x00, 0x02, 0x59, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x5b, 0xaf}
};
const std::array<Direction, 18> kDirection = {
  Direction::McuToHost,Direction::HostToMcu,Direction::HostToMcu,
  Direction::HostToMcu,Direction::HostToMcu,Direction::HostToMcu,
  Direction::McuToHost,Direction::McuToHost,Direction::HostToMcu,
  Direction::McuToHost,Direction::McuToHost,Direction::McuToHost,
  Direction::HostToMcu,Direction::McuToHost,Direction::HostToMcu,
  Direction::McuToHost,Direction::HostToMcu,Direction::McuToHost};
Frame frame(std::size_t i) {
  Frame f;
  auto error = p6::decode_envelope(kGolden.at(i).data(), kGolden.at(i).size(),
                                    kDirection.at(i), f);
  EXPECT_EQ(error, Error::Ok);
  if (error != Error::Ok) {
    // Keep later assertions safe in the intentionally failing skeleton run.
    const auto &v=kGolden.at(i);
    f.type=static_cast<Type>(v[3]);
    f.seq=uint16_t(v[4]) | uint16_t(uint16_t(v[5])<<8);
    f.payload.assign(v.begin()+8,v.end()-2);
  }
  return f;
}
// A separate simple implementation keeps malformed-field cases CRC-correct.
void fix_crc(std::vector<uint8_t> &v) {
  uint16_t c = 0xffff;
  for (std::size_t i=0;i+2<v.size();++i) {
    c ^= v[i];
    for (int b=0;b<8;++b) c = (c & 1) ? uint16_t((c >> 1) ^ 0xa001) : uint16_t(c >> 1);
  }
  v[v.size()-2] = uint8_t(c);
  v[v.size()-1] = uint8_t(c >> 8);
}
void expect_bad_field(std::size_t i, std::size_t payload_offset, uint8_t value) {
  auto bytes=kGolden.at(i); bytes[8+payload_offset]=value; fix_crc(bytes);
  Frame decoded;
  ASSERT_EQ(p6::decode_envelope(bytes.data(),bytes.size(),kDirection.at(i),decoded), Error::Ok);
  EXPECT_EQ(p6::validate_payload(decoded,kDirection.at(i)),Error::InvalidPayload);
}
}
TEST(Protocol6Rc1, CrcKnownCheck) {
  const uint8_t input[]={'1','2','3','4','5','6','7','8','9'};
  EXPECT_EQ(p6::crc16_modbus(input,sizeof(input)),0x4b37);
}
TEST(Protocol6Rc1, All18IndependentGoldenFrames) {
  ASSERT_EQ(kGolden.size(),18u);
  for (std::size_t i=0;i<kGolden.size();++i) {
    SCOPED_TRACE(i);
    Frame f=frame(i);
    std::vector<uint8_t> encoded;
    ASSERT_EQ(p6::encode_envelope(f,kDirection[i],encoded),Error::Ok);
    EXPECT_EQ(encoded,kGolden[i]);
    const bool device = f.type==Type::Spray || f.type==Type::Camera;
    EXPECT_EQ(p6::validate_payload(f,kDirection[i]),
              device ? Error::OpaqueDevicePayload : Error::Ok);
  }
}
TEST(Protocol6Rc1, TypedGoldenFieldsAreLittleEndian) {
  p6::LinkState link; ASSERT_EQ(p6::unpack(frame(0),link),Error::Ok);
  EXPECT_EQ(link.boot_id,0x0102030405060708ULL); EXPECT_EQ(link.stamp_ms,123400u);
  EXPECT_EQ(link.session_highwater,0u); EXPECT_EQ(link.flags,7u);
  p6::Control c; ASSERT_EQ(p6::unpack(frame(2),c),Error::Ok);
  EXPECT_EQ(c.request_id,101u); EXPECT_EQ(c.action_id,10u); EXPECT_EQ(c.revision,1u);
  EXPECT_EQ(c.target,1000); EXPECT_EQ(c.valid_ms,200u); EXPECT_EQ(c.mcu_time_ref_ms,123400u);
  ASSERT_EQ(p6::unpack(frame(5),c),Error::Ok); EXPECT_EQ(c.target,-349); EXPECT_EQ(c.operation,3u);
  p6::Response r; ASSERT_EQ(p6::unpack(frame(6),Direction::McuToHost,r),Error::Ok);
  EXPECT_EQ(r.reply_id,101u); EXPECT_EQ(r.ref_seq,2u); EXPECT_EQ(r.ref_type,0x20u);
  p6::Event e; ASSERT_EQ(p6::unpack(frame(7),e),Error::Ok);
  EXPECT_EQ(e.event_id,501u); EXPECT_EQ(e.request_id,101u); EXPECT_EQ(e.action_id,10u);
  p6::Odom o; ASSERT_EQ(p6::unpack(frame(10),o),Error::Ok);
  EXPECT_EQ(o.x_mm,1000); EXPECT_EQ(o.y_mm,-50); EXPECT_EQ(o.wz_mrad_s,-20);
  p6::Imu m; ASSERT_EQ(p6::unpack(frame(11),m),Error::Ok);
  EXPECT_EQ(m.yaw_mrad,-500); EXPECT_EQ(m.gyro_z_mrad_s,10); EXPECT_EQ(m.accel_z_mm_s2,9807);
  p6::ActionState a; ASSERT_EQ(p6::unpack(frame(17),a),Error::Ok);
  EXPECT_EQ(a.target,1000); EXPECT_EQ(a.progress,650); EXPECT_EQ(a.phase_flags,0x59);
  EXPECT_EQ(a.goal_request_id,101u);
}
TEST(Protocol6Rc1, RejectEnvelopeWithoutMutatingOutput) {
  Frame saved; saved.type=Type::Spray; saved.seq=777; saved.payload={9,8,7};
  auto check=[&](std::vector<uint8_t> bytes,Direction dir,Error err) {
    Frame out=saved;
    EXPECT_EQ(p6::decode_envelope(bytes.data(),bytes.size(),dir,out),err);
    EXPECT_EQ(out.type,saved.type); EXPECT_EQ(out.seq,saved.seq); EXPECT_EQ(out.payload,saved.payload);
  };
  auto b=kGolden[1]; b[0]=0; fix_crc(b); check(b,Direction::HostToMcu,Error::InvalidHeader);
  b=kGolden[1]; b[2]=1; fix_crc(b); check(b,Direction::HostToMcu,Error::InvalidVersion);
  b=kGolden[1]; b[3]=0x62; fix_crc(b); check(b,Direction::HostToMcu,Error::UnknownType);
  b=kGolden[1]; check(b,Direction::McuToHost,Error::WrongDirection);
  b=kGolden[1]; b[6]=35; b.erase(b.end()-3); fix_crc(b); check(b,Direction::HostToMcu,Error::InvalidLength);
  b=kGolden[1]; b.back()^=1; check(b,Direction::HostToMcu,Error::CrcMismatch);
  b=kGolden[1]; b.pop_back(); check(b,Direction::HostToMcu,Error::InvalidLength);
  b=kGolden[1]; b.resize(75); check(b,Direction::HostToMcu,Error::OversizedFrame);
  b=kGolden[1]; b.push_back(0); check(b,Direction::HostToMcu,Error::InvalidLength);
  b.resize(3); check(b,Direction::HostToMcu,Error::ShortFrame);
  b=kGolden[1]; check(b,static_cast<Direction>(9),Error::InvalidDirection);
}
TEST(Protocol6Rc1, SemanticFailuresHaveValidCrc) {
  expect_bad_field(1,31,1);  // CONTROL flags
  expect_bad_field(1,30,0);  // operation
  expect_bad_field(1,12,0);  // request_id=0
  expect_bad_field(2,16,0);  // action_id=0
  expect_bad_field(2,20,0);  // revision=0
  expect_bad_field(2,28,0);  // valid_ms=0
  expect_bad_field(6,21,1);  // RESPONSE detail
  expect_bad_field(7,34,1);  // EVENT reserved
  expect_bad_field(0,21,0x80);  // LINK flags
  expect_bad_field(10,34,1); // ODOM reserved
  expect_bad_field(11,60,0x80); // IMU reserved flag
  expect_bad_field(17,49,0x80); // ACTION_STATE reserved flag
}
TEST(Protocol6Rc1, UnknownResponseResultIsPreservedNotConvertedToSuccess) {
  auto f=frame(6); f.payload[20]=0xfe;
  p6::Response r; ASSERT_EQ(p6::unpack(f,Direction::McuToHost,r),Error::Ok);
  EXPECT_EQ(r.result,0xfe);
  auto ack=frame(8); ack.payload[20]=0xfe;
  EXPECT_EQ(p6::validate_payload(ack,Direction::HostToMcu),Error::InvalidPayload);
}
TEST(Protocol6Rc1, IntegerBoundariesAndTransactionalResults) {
  auto cframe=frame(2); p6::Control c;
  ASSERT_EQ(p6::unpack(cframe,c),Error::Ok);
  c.target=std::numeric_limits<int32_t>::min();
  Frame packed; ASSERT_EQ(p6::pack(c,222,packed),Error::Ok);
  EXPECT_EQ(packed.payload[24],0); EXPECT_EQ(packed.payload[25],0);
  EXPECT_EQ(packed.payload[26],0); EXPECT_EQ(packed.payload[27],0x80);
  p6::Control d; ASSERT_EQ(p6::unpack(packed,d),Error::Ok); EXPECT_EQ(d.target,c.target);
  c.target=std::numeric_limits<int32_t>::max();
  ASSERT_EQ(p6::pack(c,223,packed),Error::Ok);
  EXPECT_EQ(packed.payload[24],0xff); EXPECT_EQ(packed.payload[27],0x7f);
  p6::Odom o; ASSERT_EQ(p6::unpack(frame(10),o),Error::Ok);
  o.vx_mm_s=std::numeric_limits<int16_t>::min(); o.wz_mrad_s=std::numeric_limits<int16_t>::max();
  ASSERT_EQ(p6::pack(o,1,packed),Error::Ok); p6::Odom round;
  ASSERT_EQ(p6::unpack(packed,round),Error::Ok); EXPECT_EQ(round.vx_mm_s,o.vx_mm_s); EXPECT_EQ(round.wz_mrad_s,o.wz_mrad_s);
  auto bad=frame(2); bad.payload[31]=1; d.target=12345;
  EXPECT_EQ(p6::unpack(bad,d),Error::InvalidPayload); EXPECT_EQ(d.target,12345);
  c.flags=1; packed.seq=789; packed.payload={1,2};
  EXPECT_EQ(p6::pack(c,1,packed),Error::InvalidPayload); EXPECT_EQ(packed.seq,789u);
  EXPECT_EQ(packed.payload,(std::vector<uint8_t>{1,2}));
}
TEST(Protocol6Rc1, DeviceSizesAreDirectionSpecificAndOpaque) {
  for (auto i : {12u,13u,14u,15u}) {
    Frame f=frame(i);
    EXPECT_EQ(p6::validate_payload(f,kDirection[i]),Error::OpaqueDevicePayload);
    std::vector<uint8_t> out;
    EXPECT_EQ(p6::encode_envelope(f,kDirection[i],out),Error::Ok);
    f.payload.push_back(0);
    EXPECT_EQ(p6::encode_envelope(f,kDirection[i],out),Error::InvalidLength);
  }
}
TEST(Protocol6Rc1, BatchIsBoundedAndAtomic) {
  std::vector<std::vector<uint8_t>> batch(2,kGolden[1]); std::vector<Frame> out;
  ASSERT_EQ(p6::decode_batch(batch,Direction::HostToMcu,out),Error::Ok); ASSERT_EQ(out.size(),2u);
  out[0].seq=777; batch[1].back()^=1;
  EXPECT_EQ(p6::decode_batch(batch,Direction::HostToMcu,out),Error::CrcMismatch);
  ASSERT_EQ(out.size(),2u); EXPECT_EQ(out[0].seq,777u);
  batch.resize(p6::kMaxBatchFrames+1,kGolden[1]);
  EXPECT_EQ(p6::decode_batch(batch,Direction::HostToMcu,out),Error::TooManyFrames);
  EXPECT_EQ(out[0].seq,777u);
}

TEST(Protocol6Rc1, EveryTypedGoldenRoundTripsToLiteralBytes) {
  for (auto i : {1u,2u,3u,4u,5u,16u}) {
    auto f=frame(i); p6::Control value; Frame packed; std::vector<uint8_t> bytes;
    ASSERT_EQ(p6::unpack(f,value),Error::Ok); ASSERT_EQ(p6::pack(value,f.seq,packed),Error::Ok);
    ASSERT_EQ(p6::encode_envelope(packed,kDirection[i],bytes),Error::Ok); EXPECT_EQ(bytes,kGolden[i]);
  }
  for (auto i : {6u,8u}) {
    auto f=frame(i); p6::Response value; Frame packed; std::vector<uint8_t> bytes;
    ASSERT_EQ(p6::unpack(f,kDirection[i],value),Error::Ok);
    ASSERT_EQ(p6::pack(value,f.seq,kDirection[i],packed),Error::Ok);
    ASSERT_EQ(p6::encode_envelope(packed,kDirection[i],bytes),Error::Ok); EXPECT_EQ(bytes,kGolden[i]);
  }
  for (auto i : {7u,9u}) {
    auto f=frame(i); p6::Event value; Frame packed; std::vector<uint8_t> bytes;
    ASSERT_EQ(p6::unpack(f,value),Error::Ok); ASSERT_EQ(p6::pack(value,f.seq,packed),Error::Ok);
    ASSERT_EQ(p6::encode_envelope(packed,kDirection[i],bytes),Error::Ok); EXPECT_EQ(bytes,kGolden[i]);
  }
#define CHECK_ROUNDTRIP(index, ValueType) \
  { constexpr auto i=index; auto f=frame(i); p6::ValueType value; Frame packed; \
    std::vector<uint8_t> bytes; ASSERT_EQ(p6::unpack(f,value),Error::Ok); \
    ASSERT_EQ(p6::pack(value,f.seq,packed),Error::Ok); \
    ASSERT_EQ(p6::encode_envelope(packed,kDirection[i],bytes),Error::Ok); EXPECT_EQ(bytes,kGolden[i]); }
  CHECK_ROUNDTRIP(0,LinkState)
  CHECK_ROUNDTRIP(10,Odom)
  CHECK_ROUNDTRIP(11,Imu)
  CHECK_ROUNDTRIP(17,ActionState)
#undef CHECK_ROUNDTRIP
}
TEST(Protocol6Rc1, ValidCrcDoesNotExcuseIllegalZeroAndDomains) {
  auto zero_range=[](std::size_t i,std::size_t offset,std::size_t count) {
    auto bytes=kGolden.at(i);
    std::fill_n(bytes.begin()+8+offset,count,uint8_t(0));
    fix_crc(bytes); Frame f;
    ASSERT_EQ(p6::decode_envelope(bytes.data(),bytes.size(),kDirection[i],f),Error::Ok);
    EXPECT_EQ(p6::validate_payload(f,kDirection[i]),Error::InvalidPayload);
  };
  zero_range(1,0,8); zero_range(1,8,4); zero_range(2,24,4);
  zero_range(10,12,4); zero_range(11,62,2);
  expect_bad_field(4,32,1); expect_bad_field(8,18,0x20);
  expect_bad_field(7,32,7); expect_bad_field(7,33,8);
  expect_bad_field(0,20,4); expect_bad_field(0,22,3);
  expect_bad_field(10,32,4); expect_bad_field(11,61,4);
  expect_bad_field(17,48,1); expect_bad_field(17,49,5);
}
TEST(Protocol6Rc1, InvalidEncodeAndNullInputLeaveOutputsUnchanged) {
  Frame out=frame(1); out.seq=932;
  EXPECT_EQ(p6::decode_envelope(nullptr,0,Direction::HostToMcu,out),Error::NullInput);
  EXPECT_EQ(out.seq,932u);
  EXPECT_THROW(p6::crc16_modbus(nullptr,1),std::invalid_argument);
  EXPECT_EQ(p6::crc16_modbus(nullptr,0),0xffff);
  auto invalid=frame(2); invalid.payload.pop_back();
  std::vector<uint8_t> bytes={1,2,3};
  EXPECT_EQ(p6::encode_envelope(invalid,Direction::HostToMcu,bytes),Error::InvalidLength);
  EXPECT_EQ(bytes,(std::vector<uint8_t>{1,2,3}));
  p6::Event event; event.event_id=123;
  EXPECT_EQ(p6::unpack(frame(2),event),Error::WrongType);
  EXPECT_EQ(event.event_id,123u);
}

TEST(Protocol6Rc1, DeviceBusinessCombinationRemainsOpaque) {
  auto f=frame(14);  // host spray command
  f.payload[16]=0x0c;  // combined mask: business codec/owner decides
  EXPECT_EQ(p6::validate_payload(f,Direction::HostToMcu),Error::OpaqueDevicePayload);
  std::vector<uint8_t> bytes;
  ASSERT_EQ(p6::encode_envelope(f,Direction::HostToMcu,bytes),Error::Ok);
  Frame decoded;
  ASSERT_EQ(p6::decode_envelope(bytes.data(),bytes.size(),Direction::HostToMcu,decoded),Error::Ok);
  EXPECT_EQ(decoded.payload[16],0x0c);
}

TEST(Protocol6Rc1, UnsignedBoundariesAndLengthField) {
  p6::Control value; ASSERT_EQ(p6::unpack(frame(2),value),Error::Ok);
  value.boot_id=std::numeric_limits<uint64_t>::max();
  value.session_id=std::numeric_limits<uint32_t>::max();
  value.request_id=std::numeric_limits<uint32_t>::max();
  value.action_id=std::numeric_limits<uint32_t>::max();
  value.revision=std::numeric_limits<uint32_t>::max();
  value.valid_ms=std::numeric_limits<uint16_t>::max();
  Frame packed; ASSERT_EQ(p6::pack(value,65535,packed),Error::Ok);
  std::vector<uint8_t> bytes;
  ASSERT_EQ(p6::encode_envelope(packed,Direction::HostToMcu,bytes),Error::Ok);
  EXPECT_EQ(bytes[4],0xff); EXPECT_EQ(bytes[5],0xff);
  for (size_t i=8;i<16;++i) EXPECT_EQ(bytes[i],0xff);
  Frame decoded; ASSERT_EQ(p6::decode_envelope(bytes.data(),bytes.size(),Direction::HostToMcu,decoded),Error::Ok);
  p6::Control result; ASSERT_EQ(p6::unpack(decoded,result),Error::Ok);
  EXPECT_EQ(result.boot_id,value.boot_id); EXPECT_EQ(result.valid_ms,value.valid_ms);
  EXPECT_EQ(result.session_id,value.session_id); EXPECT_EQ(result.request_id,value.request_id);
  auto oversized_length=kGolden[1]; oversized_length[6]=0xff; oversized_length[7]=0xff; fix_crc(oversized_length);
  EXPECT_EQ(p6::decode_envelope(oversized_length.data(),oversized_length.size(),
                                Direction::HostToMcu,decoded),Error::InvalidLength);
}
