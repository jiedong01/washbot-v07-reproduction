#pragma once

#include <cstdint>
#include <limits>

namespace washbot_base_driver::p6_input_freshness {
struct Decision {
  bool ok{};
  uint16_t remaining_ms{};
  const char *reason{};
};

// issued and now must be from the same Linux boot's CLOCK_MONOTONIC.
// Round down so the motion layer can never extend the producer's deadline.
// STOP is deliberately independent of timestamp and duration.
inline Decision check(uint8_t direction, uint64_t issued, uint16_t valid_ms,
                      uint64_t now) {
  if (direction == 0) return {true, 0};
  if (direction > 4) return {false, 0, "invalid_direction"};
  if (!issued) return {false, 0, "missing_timestamp"};
  if (now < issued) return {false, 0, "future_timestamp"};
  if (!valid_ms) return {false, 0, "zero_duration"};
  constexpr uint64_t ns_per_ms = 1000000ULL;
  const uint64_t duration = static_cast<uint64_t>(valid_ms) * ns_per_ms;
  if (issued > std::numeric_limits<uint64_t>::max() - duration) return {false, 0, "deadline_overflow"};
  const uint64_t deadline = issued + duration;
  if (now >= deadline) return {false, 0, "expired"};
  const uint64_t remaining = (deadline - now) / ns_per_ms;
  if (!remaining) return {false, 0, "less_than_one_ms_remaining"};
  return {true, static_cast<uint16_t>(remaining)};
}
// STOP itself never depends on freshness. This separate check is solely for
// evidence of a newly confirmed release after a recovery barrier.
inline Decision release_evidence(uint64_t issued, uint16_t valid_ms, uint64_t now) {
  return check(1, issued, valid_ms, now);
}
}  // namespace washbot_base_driver::p6_input_freshness
