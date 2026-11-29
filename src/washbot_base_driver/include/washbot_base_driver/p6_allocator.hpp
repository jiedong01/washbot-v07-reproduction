#pragma once
#include <cstdint>
#include <memory>
#include <string>

namespace washbot_base_driver::p6_allocator {
struct Range {
  uint64_t handle_seed{}, handle_limit{};
  uint32_t session_seed{}, session_limit{};
};

// One instance holds an exclusive directory-inode lock for its whole lifetime.
// Provision is a separate, explicit operation on a new empty 0700 directory.
// Failed or uncertain writes poison the instance; no numbers are returned.
class Allocator {
 public:
  static void provision(const std::string &directory);
  explicit Allocator(const std::string &directory);
  ~Allocator();
  Allocator(const Allocator &) = delete;
  Allocator &operator=(const Allocator &) = delete;
  Allocator(Allocator &&) = delete;
  Allocator &operator=(Allocator &&) = delete;
  // Rejects an inherited instance in a different PID and concurrent calls.
  // Join callers before destroying the allocator.
  Range reserve(uint64_t handles, uint32_t sessions);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}
