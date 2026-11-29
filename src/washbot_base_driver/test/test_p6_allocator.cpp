#include "washbot_base_driver/p6_allocator.hpp"
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace fs = std::filesystem;
using washbot_base_driver::p6_allocator::Allocator;
static void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
template<class F> static void rejects(F &&f, const char *message) {
  bool failed = false;
  try { f(); } catch (const std::exception &) { failed = true; }
  check(failed, message);
}
static std::string read(const fs::path &p) {
  std::ifstream in(p, std::ios::binary);
  check(in.good(), "snapshot read failed");
  return std::string(std::istreambuf_iterator<char>(in), {});
}
static void write(const fs::path &p, const std::string &bytes) {
  std::ofstream out(p, std::ios::binary | std::ios::trunc);
  out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
  check(out.good(), "snapshot write failed");
}
static fs::path fresh(const fs::path &root, const char *name) {
  auto dir = root / name;
  check(fs::create_directory(dir), "test directory already exists");
  check(::chmod(dir.c_str(), 0700) == 0, "chmod directory failed");
  return dir;
}
int main(int argc, char **argv) try {
  check(argc == 2, "provide new private test root");
  const fs::path root(argv[1]);
  check(fs::create_directory(root), "test root must not exist");
  check(::chmod(root.c_str(), 0700) == 0, "chmod root failed");
  auto dir = fresh(root, "normal");
  rejects([&]{ Allocator a(dir.string()); }, "unprovisioned state accepted");
  Allocator::provision(dir.string());
  rejects([&]{ Allocator::provision(dir.string()); }, "re-provision accepted");
  {
    Allocator a(dir.string());
    auto r = a.reserve(3, 4);
    check(r.handle_seed == 1 && r.handle_limit == 4 && r.session_seed == 0 && r.session_limit == 4, "first range");
    rejects([&]{ Allocator other(dir.string()); }, "same-process second owner accepted");
    pid_t child = ::fork();
    check(child >= 0, "fork failed");
    if (child == 0) {
      try { Allocator other(dir.string()); _exit(1); } catch (...) { _exit(0); }
    }
    int status = 0;
    check(::waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0, "parallel owner accepted");
  }
  const auto old0 = read(dir / "slot.0");
  {
    Allocator a(dir.string());
    auto r = a.reserve(5, 6);
    check(r.handle_seed == 4 && r.handle_limit == 9 && r.session_seed == 4 && r.session_limit == 10, "restart range overlaps or regresses");
  }
  const auto newer1 = read(dir / "slot.1");
  write(dir / "slot.0", old0);  // simulate crash after the first durable slot update
  {
    Allocator a(dir.string());
    auto r = a.reserve(2, 3);
    check(r.handle_seed == 9 && r.handle_limit == 11 && r.session_seed == 10 && r.session_limit == 13, "interrupted update reused a range");
  }
  auto now0 = read(dir / "slot.0");
  auto now1 = read(dir / "slot.1");
  write(dir / "slot.0", old0);  // two generations behind cannot be repaired silently
  rejects([&]{ Allocator a(dir.string()); }, "detectable rollback accepted");
  check(read(dir / "slot.0") == old0 && read(dir / "slot.1") == now1, "failed open altered rollback evidence");
  write(dir / "slot.0", now0);
  auto damaged = now0;
  damaged.at(damaged.size() / 2) ^= 1;
  write(dir / "slot.0", damaged);
  rejects([&]{ Allocator a(dir.string()); }, "corrupt slot accepted");
  write(dir / "slot.0", now0);
  check(fs::remove(dir / "slot.0"), "slot removal failed");
  rejects([&]{ Allocator a(dir.string()); }, "missing slot accepted");
  write(dir / "slot.0", now0);
  check(::chmod((dir / "slot.0").c_str(), 0600) == 0, "chmod slot failed");
  check(::chmod(dir.c_str(), 0500) == 0, "chmod read-only failed");
  rejects([&]{ Allocator a(dir.string()); }, "non-writable directory accepted");
  check(::chmod(dir.c_str(), 0700) == 0, "chmod restore failed");
  const auto sentinel = root / "symlink_sentinel";
  write(sentinel, "unchanged");
  check(fs::remove(dir / "slot.0"), "slot removal for symlink failed");
  fs::create_symlink(sentinel, dir / "slot.0");
  rejects([&]{ Allocator a(dir.string()); }, "symlink slot accepted");
  check(read(sentinel) == "unchanged", "symlink target modified");
  check(fs::remove(dir / "slot.0"), "symlink cleanup failed");
  write(dir / "slot.0", now0);
  check(::chmod((dir / "slot.0").c_str(), 0600) == 0, "chmod slot failed");
  {
    Allocator a(dir.string());
    auto moved = root / "normal_moved";
    fs::rename(dir, moved);
    check(fs::create_directory(dir), "replacement directory creation failed");
    check(::chmod(dir.c_str(), 0700) == 0, "replacement directory chmod failed");
    rejects([&]{ a.reserve(1, 1); }, "directory replacement accepted");
    check(fs::remove(dir), "replacement directory cleanup failed");
    fs::rename(moved, dir);
    rejects([&]{ a.reserve(1, 1); }, "directory replacement failure was not sticky");
  }
  auto path_state = fresh(root, "path_state");
  Allocator::provision(path_state.string());
  const auto path_slot0 = read(path_state / "slot.0"), path_slot1 = read(path_state / "slot.1");
  const auto dir_link = root / "dir_link";
  fs::create_directory_symlink(path_state, dir_link);
  rejects([&]{ Allocator a(dir_link.string()); }, "directory symlink accepted");
  rejects([&]{ Allocator a(dir_link.string() + "/"); }, "directory symlink with slash accepted");
  rejects([&]{ Allocator a(dir_link.string() + "/."); }, "directory symlink with dot accepted");
  rejects([&]{ Allocator a(path_state.string() + "/"); }, "trailing slash accepted");
  rejects([&]{ Allocator a(path_state.string() + "/."); }, "trailing dot accepted");
  rejects([&]{ Allocator a(path_state.string() + "/.."); }, "trailing dot-dot accepted");
  rejects([&]{ Allocator a(root.string() + "/./path_state"); }, "noncanonical dot component accepted");
  rejects([&]{ Allocator a(root.string() + "//path_state"); }, "repeated slash accepted");
  rejects([&]{ Allocator a("relative"); }, "relative path accepted");
  rejects([&]{ Allocator a(""); }, "empty path accepted");
  rejects([&]{ Allocator a("/"); }, "root path accepted");
  rejects([&]{ Allocator::provision(dir_link.string() + "/"); }, "provision via symlink slash accepted");
  rejects([&]{ Allocator a(path_state.string() + std::string(1, '\0') + "tail"); }, "embedded NUL accepted");
  check(read(path_state / "slot.0") == path_slot0 && read(path_state / "slot.1") == path_slot1,
        "rejected path changed target state");
  {
    Allocator valid(path_state.string());
    const auto r = valid.reserve(1, 1);
    check(r.handle_seed == 1 && r.handle_limit == 2, "canonical directory rejected");
  }
  auto sticky = fresh(root, "sticky_failure");
  Allocator::provision(sticky.string());
  {
    Allocator a(sticky.string());
    const auto intact = read(sticky / "slot.0");
    auto bad = intact;
    bad.at(bad.size() / 2) ^= 1;
    write(sticky / "slot.0", bad);
    rejects([&]{ a.reserve(1, 1); }, "corruption during ownership accepted");
    write(sticky / "slot.0", intact);
    rejects([&]{ a.reserve(1, 1); }, "storage error was not sticky");
  }
  auto restrictive = fresh(root, "restrictive_umask");
  mode_t prior_mask = ::umask(0777);
  bool rejected_restrictive = false;
  try { Allocator::provision(restrictive.string()); } catch (...) { rejected_restrictive = true; }
  ::umask(prior_mask);
  check(rejected_restrictive, "provision accepted unreadable slot permissions");
  rejects([&]{ Allocator a(restrictive.string()); }, "partial provisioning accepted");
  auto legacy0 = fresh(root, "legacy_zero_handle_floor");
  Allocator::provision(legacy0.string());
  const std::string old_zero = "WASHBOT-P6-ALLOCATOR-1\n1\n0\n0\n94ec0c711a95bc0f\n";
  write(legacy0 / "slot.0", old_zero);
  write(legacy0 / "slot.1", old_zero);
  rejects([&]{ Allocator a(legacy0.string()); }, "legacy zero floor silently accepted");
  check(read(legacy0 / "slot.0") == old_zero && read(legacy0 / "slot.1") == old_zero,
        "legacy zero floor changed during rejection");
  auto legacy1 = fresh(root, "legacy_nonzero_handle_floor");
  Allocator::provision(legacy1.string());
  const std::string old_one = "WASHBOT-P6-ALLOCATOR-1\n2\n1\n1\nb9468f69ae3910e4\n";
  write(legacy1 / "slot.0", old_one);
  write(legacy1 / "slot.1", old_one);
  {
    Allocator a(legacy1.string());
    auto r = a.reserve(1, 1);
    check(r.handle_seed == 1 && r.handle_limit == 2 && r.session_seed == 1 && r.session_limit == 2,
          "legacy nonzero range overlapped or was rejected");
  }
  auto full = fresh(root, "exhaustion");
  Allocator::provision(full.string());
  {
    Allocator a(full.string());
    rejects([&]{ a.reserve(std::numeric_limits<uint64_t>::max(), 1); }, "reserved first handle overflow accepted");
    auto r = a.reserve(std::numeric_limits<uint64_t>::max() - 1, std::numeric_limits<uint32_t>::max());
    check(r.handle_limit == std::numeric_limits<uint64_t>::max() && r.session_limit == std::numeric_limits<uint32_t>::max(), "maximum allocation incorrect");
    rejects([&]{ a.reserve(1, 1); }, "counter overflow accepted");
    rejects([&]{ a.reserve(0, 1); }, "zero range accepted");
  }
  {
    Allocator a(full.string());
    rejects([&]{ a.reserve(1, 1); }, "exhaustion forgotten after restart");
  }
  check(!newer1.empty(), "missing intermediate slot");
  std::cout << "p6 allocator tests passed\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << "p6 allocator test failure: " << e.what() << '\n';
  return 1;
}
