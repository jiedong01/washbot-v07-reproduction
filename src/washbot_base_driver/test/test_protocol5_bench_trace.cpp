#include "washbot_base_driver/protocol5_bench_trace.hpp"

#include <gtest/gtest.h>

#include <vector>

namespace
{
using washbot::protocol5::BenchTraceResult;
using washbot::protocol5::classify_bench_trace;

// Header and CRC were generated independently with the MCU Modbus CRC rules:
// seq 0x1234, schema 2, 162-byte payload with all remaining bytes zero.
std::vector<uint8_t> golden_trace()
{
  std::vector<uint8_t> value(172, 0U);
  value[0] = 0xAA;
  value[1] = 0x55;
  value[2] = 0x01;
  value[3] = 0x70;
  value[4] = 0x34;
  value[5] = 0x12;
  value[6] = 0xA2;
  value[8] = 0x02;
  value[170] = 0xA1;
  value[171] = 0x59;
  return value;
}
}  // namespace

TEST(Protocol5BenchTrace, AcceptsOnlyExactVersionSchemaLengthAndCrc)
{
  auto frame = golden_trace();
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::Valid);
  frame[2] = 2;
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::UnsupportedVersion);
  frame = golden_trace();
  frame.pop_back();
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::InvalidLength);
  frame = golden_trace();
  frame[6] = 161;
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::InvalidLength);
  frame = golden_trace();
  frame[50] ^= 1;
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::InvalidCrc);
  frame = golden_trace();
  frame[8] = 3;
  frame[170] = 0xB0;
  frame[171] = 0x86;
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::UnsupportedSchema);
}

TEST(Protocol5BenchTrace, DoesNotTakeOwnershipOfOtherFrames)
{
  auto frame = golden_trace();
  frame[3] = 0x02;
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::NotTrace);
  frame = golden_trace();
  frame[0] = 0x00;
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::NotTrace);
  frame = {0xAA, 0x55, 0x01};
  EXPECT_EQ(classify_bench_trace(frame), BenchTraceResult::NotTrace);
}
