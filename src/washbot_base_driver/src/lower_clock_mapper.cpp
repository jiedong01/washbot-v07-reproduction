#include "washbot_base_driver/lower_clock_mapper.hpp"

#include <algorithm>

namespace washbot
{

void LowerClockMapper::reset(
  uint16_t boot_id, uint32_t stamp_ms, int64_t host_time_ns)
{
  initialized_ = boot_id != 0U;
  boot_id_ = initialized_ ? boot_id : 0U;
  maximum_unwrapped_ms_ = stamp_ms;
  origin_host_ns_ = host_time_ns -
    static_cast<int64_t>(stamp_ms) * 1000000LL;
}

bool LowerClockMapper::observe_anchor(
  uint16_t boot_id, uint32_t stamp_ms, int64_t host_time_ns)
{
  if (boot_id == 0U) {
    return false;
  }
  const bool identity_changed = initialized_ && boot_id != boot_id_;
  if (!initialized_ || identity_changed) {
    reset(boot_id, stamp_ms, host_time_ns);
    return identity_changed;
  }
  const uint64_t unwrapped_ms = unwrap(stamp_ms);
  const int64_t candidate_origin_ns = host_time_ns -
    static_cast<int64_t>(unwrapped_ms) * 1000000LL;
  origin_host_ns_ = std::min(origin_host_ns_, candidate_origin_ns);
  return false;
}

void LowerClockMapper::clear() noexcept
{
  initialized_ = false;
  boot_id_ = 0U;
  maximum_unwrapped_ms_ = 0U;
  origin_host_ns_ = 0;
}

std::optional<int64_t> LowerClockMapper::map(
  uint16_t boot_id, uint32_t stamp_ms)
{
  if (!initialized_ || boot_id == 0U || boot_id != boot_id_) {
    return std::nullopt;
  }
  return make_time(unwrap(stamp_ms));
}

std::optional<int64_t> LowerClockMapper::map_without_boot(uint32_t stamp_ms)
{
  if (!initialized_) {
    return std::nullopt;
  }
  return make_time(unwrap(stamp_ms));
}

bool LowerClockMapper::anchored() const noexcept
{
  return initialized_;
}

uint16_t LowerClockMapper::boot_id() const noexcept
{
  return initialized_ ? boot_id_ : 0U;
}

uint64_t LowerClockMapper::unwrap(uint32_t stamp_ms) noexcept
{
  constexpr uint64_t kCycle = uint64_t{1} << 32U;
  constexpr uint64_t kHalfCycle = uint64_t{1} << 31U;
  uint64_t candidate =
    (maximum_unwrapped_ms_ & ~(kCycle - 1U)) | stamp_ms;
  if (candidate + kHalfCycle < maximum_unwrapped_ms_) {
    candidate += kCycle;
  } else if (
    candidate > maximum_unwrapped_ms_ + kHalfCycle && candidate >= kCycle)
  {
    candidate -= kCycle;
  }
  maximum_unwrapped_ms_ = std::max(maximum_unwrapped_ms_, candidate);
  return candidate;
}

int64_t LowerClockMapper::make_time(uint64_t unwrapped_ms) const noexcept
{
  return origin_host_ns_ +
    static_cast<int64_t>(unwrapped_ms) * 1000000LL;
}

}  // namespace washbot
