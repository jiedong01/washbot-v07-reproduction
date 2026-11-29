#pragma once

#include <cstdint>
#include <vector>

#include "washbot_base_driver/protocol4.hpp"

namespace washbot::protocol5
{

// The private schema-2 bench diagnostic is deliberately not an ACK, state,
// authorization, or a reason to refresh any link or sensor deadline.
enum class BenchTraceResult
{
  NotTrace,
  Valid,
  UnsupportedVersion,
  InvalidLength,
  InvalidCrc,
  UnsupportedSchema,
};

inline BenchTraceResult classify_bench_trace(const std::vector<uint8_t> &data)
{
  using namespace washbot::protocol4;
  if (data.size() < 4U || data[0] != kHead1 || data[1] != kHead2 ||
      data[3] != 0x70U)
  {
    return BenchTraceResult::NotTrace;
  }
  if (data[2] != kVersion) {
    return BenchTraceResult::UnsupportedVersion;
  }
  constexpr std::size_t kPayloadSize = 162U;
  constexpr std::size_t kTraceFrameSize = kFrameOverhead + kPayloadSize;
  if (data.size() != kTraceFrameSize ||
      wire::read_u16(data.data() + 6U) != kPayloadSize)
  {
    return BenchTraceResult::InvalidLength;
  }
  if (wire::read_u16(data.data() + data.size() - kCrcSize) !=
      crc16_modbus(data.data(), data.size() - kCrcSize))
  {
    return BenchTraceResult::InvalidCrc;
  }
  if (wire::read_u16(data.data() + kHeaderSize) != 2U) {
    return BenchTraceResult::UnsupportedSchema;
  }
  return BenchTraceResult::Valid;
}

}  // namespace washbot::protocol5
