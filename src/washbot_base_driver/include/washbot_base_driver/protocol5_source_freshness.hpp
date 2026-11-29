#pragma once

#include <cstdint>

namespace washbot::protocol5
{

// A cross-stream inconsistency proves a frame is too old relative to another
// MCU timestamp. Agreement does not prove an absolute network delay bound or
// physical sensor measurement age; uniformly delayed streams are unobservable
// without additional timing evidence.
enum class SourceFreshness
{
  Coherent,
  BaseBehind,
  SystemBehind,
  Ambiguous,
};

inline SourceFreshness compare_source_stamps(
  uint32_t base_ms, uint32_t system_ms, int base_timeout_ms,
  int system_timeout_ms) noexcept
{
  if (base_timeout_ms <= 0 || system_timeout_ms <= 0) {
    return SourceFreshness::Ambiguous;
  }
  constexpr uint32_t kHalfCycle = uint32_t{1} << 31U;
  const uint32_t system_after_base = system_ms - base_ms;
  if (system_after_base == kHalfCycle) {
    return SourceFreshness::Ambiguous;
  }
  if (system_after_base < kHalfCycle) {
    return system_after_base >= static_cast<uint32_t>(base_timeout_ms) ?
      SourceFreshness::BaseBehind : SourceFreshness::Coherent;
  }
  const uint32_t base_after_system = base_ms - system_ms;
  return base_after_system >= static_cast<uint32_t>(system_timeout_ms) ?
    SourceFreshness::SystemBehind : SourceFreshness::Coherent;
}

}  // namespace washbot::protocol5
