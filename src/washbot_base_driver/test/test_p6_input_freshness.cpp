#include "washbot_base_driver/p6_input_freshness.hpp"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <time.h>

namespace p6 = washbot_base_driver::p6_input_freshness;
static void require(bool condition, const char *message) {
  if (!condition) { std::fprintf(stderr, "FAIL: %s\n", message); std::exit(1); }
}

int main(int argc, char **argv) {
  if (argc == 2 && std::strcmp(argv[1], "--clock") == 0) {
    timespec ts{};
    require(clock_gettime(CLOCK_MONOTONIC, &ts) == 0, "clock_gettime");
    std::printf("%llu\n", static_cast<unsigned long long>(ts.tv_sec) * 1000000000ULL +
                          static_cast<unsigned long long>(ts.tv_nsec));
    return 0;
  }
  constexpr uint64_t ms = 1000000ULL;
  constexpr uint64_t now = 2000ULL * ms;
  auto f = p6::check(1, 1900ULL * ms, 200, now);
  require(f.ok && f.remaining_ms == 100, "fresh intent retains only remaining time");
  require(!p6::check(1, 0, 200, now).ok, "zero input timestamp");
  require(!p6::check(1, now + 1, 200, now).ok, "future input timestamp");
  require(!p6::check(1, 1800ULL * ms, 200, now).ok, "expiry equality");
  require(!p6::check(1, 1799ULL * ms, 200, now).ok, "stale timestamp");
  require(!p6::check(1, now, 0, now).ok, "zero motion duration");
  require(p6::check(1, now, 2000, now).remaining_ms == 2000, "configured input duration");
  require(!p6::check(1, std::numeric_limits<uint64_t>::max() - 1,
                     200, std::numeric_limits<uint64_t>::max() - 1).ok,
          "deadline overflow");
  require(!p6::check(1, now - 199ULL * ms - 1, 200, now).ok,
          "less than 1 ms remains");
  f = p6::check(1, now - 199ULL * ms, 200, now);
  require(f.ok && f.remaining_ms == 1, "1 ms remaining");
  require(p6::check(0, 0, 0, now).ok, "zero timestamp and duration STOP");
  require(p6::check(0, now + 1, 0, now).ok, "future timestamp STOP");
  require(p6::check(0, 1, 0, now).ok, "stale timestamp STOP");
  std::puts("P6_FRESHNESS_TEST_PASS");
}
