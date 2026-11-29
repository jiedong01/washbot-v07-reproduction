#pragma once

#include <cstdint>
#include <optional>

namespace washbot
{

class LowerClockMapper
{
public:
  void reset(uint16_t boot_id, uint32_t stamp_ms, int64_t host_time_ns);
  bool observe_anchor(
    uint16_t boot_id, uint32_t stamp_ms, int64_t host_time_ns);
  void clear() noexcept;

  std::optional<int64_t> map(uint16_t boot_id, uint32_t stamp_ms);
  std::optional<int64_t> map_without_boot(uint32_t stamp_ms);

  bool anchored() const noexcept;
  uint16_t boot_id() const noexcept;

private:
  uint64_t unwrap(uint32_t stamp_ms) noexcept;
  int64_t make_time(uint64_t unwrapped_ms) const noexcept;

  bool initialized_{false};
  uint16_t boot_id_{0U};
  uint64_t maximum_unwrapped_ms_{0U};
  int64_t origin_host_ns_{0};
};

}  // namespace washbot
