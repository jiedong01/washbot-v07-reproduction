// Test-only observation boundary; not part of the installed session library.
#ifndef WASHBOT_P6_SESSION_OBSERVATION_HPP
#define WASHBOT_P6_SESSION_OBSERVATION_HPP

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <limits>
#include <unistd.h>

namespace p6_test_observation {

inline std::uint64_t monotonic_ns(const timespec &stamp) {
  return static_cast<std::uint64_t>(stamp.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(stamp.tv_nsec);
}

inline bool finish() {
  const char *value = std::getenv("P6_TEST_OBSERVATION_FD");
  if (value == nullptr) return true;  // Standalone test hosts remain usable.
  char *end = nullptr;
  errno = 0;
  const long parsed = std::strtol(value, &end, 10);
  if (errno || end == value || *end != '\0' || parsed < 0 ||
      parsed > std::numeric_limits<int>::max()) return false;
  timespec before{}, after{};
  if (clock_gettime(CLOCK_MONOTONIC, &before) != 0) return false;
  const auto steady = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  if (clock_gettime(CLOCK_MONOTONIC, &after) != 0 || steady < 0) return false;
  const std::array<std::uint64_t, 3> record{{
      monotonic_ns(before), static_cast<std::uint64_t>(steady), monotonic_ns(after)}};
  ssize_t count;
  do {
    count = write(static_cast<int>(parsed), record.data(), sizeof(record));
  } while (count < 0 && errno == EINTR);
  return count == static_cast<ssize_t>(sizeof(record));
}

}  // namespace p6_test_observation
#endif
