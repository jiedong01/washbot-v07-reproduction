#include "washbot_base_driver/p6_allocator.hpp"
#include <sys/file.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <dirent.h>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace washbot_base_driver::p6_allocator {
namespace {
[[noreturn]] void fail(const std::string &s) { throw std::runtime_error(s); }
[[noreturn]] void sysfail(const char *s) { fail(std::string(s) + ": " + std::strerror(errno)); }
class Fd {
 public:
  explicit Fd(int f = -1) : f_(f) {}
  ~Fd() { if (f_ >= 0) ::close(f_); }
  Fd(const Fd &) = delete;
  Fd &operator=(const Fd &) = delete;
  Fd(Fd &&o) noexcept : f_(std::exchange(o.f_, -1)) {}
  int get() const { return f_; }
  void close_checked() {
    const int fd = std::exchange(f_, -1);  // Linux close errors must not be retried.
    if (fd < 0) fail("invalid allocator temporary descriptor");
    if (::close(fd) < 0) {
      const int error = errno;
      fail(std::string("close allocator temporary slot: ") + std::strerror(error));
    }
  }
 private:
  int f_;
};
void sync_fd(int fd) {
  int r;
  do { r = ::fsync(fd); } while (r < 0 && errno == EINTR);
  if (r < 0) sysfail("fsync");
}
struct State { uint64_t generation{}, handles{}; uint32_t sessions{}; };
bool equal(const State &a, const State &b) {
  return a.generation == b.generation && a.handles == b.handles && a.sessions == b.sessions;
}
uint64_t checksum(const std::string &s) {
  uint64_t h = UINT64_C(14695981039346656037);
  for (unsigned char c : s) { h ^= c; h *= UINT64_C(1099511628211); }
  return h;  // corruption detection, not authentication
}
std::string encode(const State &s) {
  const auto prefix = std::string("WASHBOT-P6-ALLOCATOR-1\n") +
      std::to_string(s.generation) + "\n" + std::to_string(s.handles) + "\n" +
      std::to_string(s.sessions) + "\n";
  std::ostringstream out;
  out << prefix << std::hex << std::setfill('0') << std::setw(16) << checksum(prefix) << '\n';
  return out.str();
}
uint64_t parse_number(const std::string &s) {
  uint64_t v = 0;
  auto r = std::from_chars(s.data(), s.data() + s.size(), v);
  if (s.empty() || r.ec != std::errc{} || r.ptr != s.data() + s.size()) fail("bad allocator number");
  return v;
}
State decode(const std::string &data) {
  std::istringstream in(data);
  std::string magic, generation, handles, sessions, sum, extra;
  if (!std::getline(in, magic) || !std::getline(in, generation) || !std::getline(in, handles) ||
      !std::getline(in, sessions) || !std::getline(in, sum) || std::getline(in, extra) ||
      magic != "WASHBOT-P6-ALLOCATOR-1") fail("malformed allocator state");
  const auto g = parse_number(generation), h = parse_number(handles), s = parse_number(sessions);
  if (g == 0 || h == 0 || s > std::numeric_limits<uint32_t>::max())
    fail("allocator state out of range or unsupported zero handle floor");
  State state{g, h, static_cast<uint32_t>(s)};
  if (encode(state) != data) fail("allocator checksum or canonical encoding mismatch");
  return state;
}
Fd open_dir(const std::string &path) {
  if (path.empty() || path.find('\0') != std::string::npos || path.back() == '/')
    fail("allocator directory must be an absolute canonical path without trailing slash");
  const std::filesystem::path parsed(path);
  if (!parsed.is_absolute() || parsed.lexically_normal().native() != path)
    fail("allocator directory must be an absolute canonical path without dot components");
  Fd fd(::open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW));
  if (fd.get() < 0) sysfail("open allocator directory");
  struct stat st{};
  if (::fstat(fd.get(), &st) < 0) sysfail("stat allocator directory");
  if (!S_ISDIR(st.st_mode) || st.st_uid != ::geteuid() || (st.st_mode & 07777) != 0700)
    fail("allocator directory must be owned by this user with mode 0700");
  if (::flock(fd.get(), LOCK_EX | LOCK_NB) < 0) sysfail("allocator directory already locked or unavailable");
  return fd;
}
void check_identity(int fd, const std::string &path) {
  struct stat held{}, named{};
  if (::fstat(fd, &held) < 0 || ::lstat(path.c_str(), &named) < 0) sysfail("stat allocator directory identity");
  if (!S_ISDIR(named.st_mode) || held.st_dev != named.st_dev || held.st_ino != named.st_ino ||
      named.st_uid != ::geteuid() || (named.st_mode & 07777) != 0700)
    fail("allocator directory replaced or permissions changed");
}
bool is_empty(int dir) {
  const int duplicated = ::dup(dir);
  if (duplicated < 0) sysfail("dup directory");
  DIR *d = ::fdopendir(duplicated);
  if (!d) { ::close(duplicated); sysfail("fdopendir"); }
  bool empty = true;
  errno = 0;
  while (auto *e = ::readdir(d)) {
    if (std::strcmp(e->d_name, ".") && std::strcmp(e->d_name, "..")) { empty = false; break; }
    errno = 0;
  }
  const int saved = errno;
  ::closedir(d);
  if (saved) { errno = saved; sysfail("readdir"); }
  return empty;
}
const char *slot_name(int i) { return i == 0 ? "slot.0" : "slot.1"; }
const char *temp_name(int i) { return i == 0 ? ".slot.0.tmp" : ".slot.1.tmp"; }
State read_slot(int dir, int index) {
  Fd f(::openat(dir, slot_name(index), O_RDONLY | O_CLOEXEC | O_NOFOLLOW));
  if (f.get() < 0) sysfail("open allocator slot");
  struct stat st{};
  if (::fstat(f.get(), &st) < 0) sysfail("stat allocator slot");
  if (!S_ISREG(st.st_mode) || st.st_uid != ::geteuid() || (st.st_mode & 07777) != 0600 ||
      st.st_nlink != 1 || st.st_size <= 0 || st.st_size > 256) fail("unsafe allocator slot metadata");
  std::string data;
  char buf[257];
  while (true) {
    ssize_t n = ::read(f.get(), buf, sizeof(buf));
    if (n < 0 && errno == EINTR) continue;
    if (n < 0) sysfail("read allocator slot");
    if (n == 0) break;
    data.append(buf, static_cast<std::size_t>(n));
    if (data.size() > 256) fail("oversized allocator slot");
  }
  return decode(data);
}
void write_slot(int dir, int index, const State &s) {
  Fd f(::openat(dir, temp_name(index), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600));
  if (f.get() < 0) sysfail("create allocator temporary slot");
  struct stat st{};
  if (::fstat(f.get(), &st) < 0) sysfail("stat allocator temporary slot");
  if (!S_ISREG(st.st_mode) || st.st_uid != ::geteuid() ||
      (st.st_mode & 07777) != 0600 || st.st_nlink != 1)
    fail("unsafe allocator temporary slot metadata");
  const auto data = encode(s);
  std::size_t off = 0;
  while (off < data.size()) {
    ssize_t n = ::write(f.get(), data.data() + off, data.size() - off);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) sysfail("write allocator slot");
    off += static_cast<std::size_t>(n);
  }
  sync_fd(f.get());
  f.close_checked();  // capture delayed I/O error before publishing this slot
  if (::renameat(dir, temp_name(index), dir, slot_name(index)) < 0) sysfail("rename allocator slot");
  sync_fd(dir);
}
void remove_temps(int dir) {
  bool changed = false;
  for (int i = 0; i != 2; ++i) {
    if (::unlinkat(dir, temp_name(i), 0) == 0) changed = true;
    else if (errno != ENOENT) sysfail("remove interrupted temporary slot");
  }
  if (changed) sync_fd(dir);
}
State choose_state(const State &a, const State &b) {
  if (equal(a, b)) return a;
  const State &higher = a.generation > b.generation ? a : b;
  const State &lower = a.generation > b.generation ? b : a;
  if (higher.generation <= lower.generation || higher.generation - lower.generation != 1 ||
      higher.handles <= lower.handles || higher.sessions <= lower.sessions)
    fail("allocator slots disagree or detectable rollback");
  return higher;
}
void sync_parent(const std::string &path, int dir) {
  auto p = std::filesystem::path(path).lexically_normal();
  auto parent = p.parent_path();
  auto name = p.filename().string();
  if (name.empty()) fail("allocator directory path has no final component");
  Fd fd(::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC | O_NOFOLLOW));
  if (fd.get() < 0) sysfail("open allocator parent directory");
  struct stat a{}, b{};
  if (::fstat(dir, &a) < 0 || ::fstatat(fd.get(), name.c_str(), &b, AT_SYMLINK_NOFOLLOW) < 0)
    sysfail("verify allocator parent");
  if (!S_ISDIR(b.st_mode) || a.st_dev != b.st_dev || a.st_ino != b.st_ino)
    fail("allocator directory changed during provision");
  sync_fd(fd.get());
}
}

struct Allocator::Impl {
  const pid_t creator_pid;
  std::atomic_flag busy = ATOMIC_FLAG_INIT;
  Fd dir;
  std::string path;
  State active{};
  bool poisoned{false};
  explicit Impl(const std::string &p) : creator_pid(::getpid()), dir(open_dir(p)), path(p) {
    check_identity(dir.get(), path);
    State a = read_slot(dir.get(), 0), b = read_slot(dir.get(), 1);
    active = choose_state(a, b);
    remove_temps(dir.get());
    if (!equal(a, active)) write_slot(dir.get(), 0, active);
    if (!equal(b, active)) write_slot(dir.get(), 1, active);
    check_identity(dir.get(), path);
  }
};
void Allocator::provision(const std::string &path) {
  Fd dir = open_dir(path);
  check_identity(dir.get(), path);
  if (!is_empty(dir.get())) fail("allocator provisioning requires an empty directory");
  sync_parent(path, dir.get());
  // Handle 1 is permanently excluded so every returned seed is valid for Session.
  const State initial{1, 1, 0};
  write_slot(dir.get(), 0, initial);
  write_slot(dir.get(), 1, initial);
  check_identity(dir.get(), path);
}
Allocator::Allocator(const std::string &path) : impl_(std::make_unique<Impl>(path)) {}
Allocator::~Allocator() = default;
Range Allocator::reserve(uint64_t handles, uint32_t sessions) {
  auto &x = *impl_;
  // Check PID before touching the admission flag: a forked child may inherit it set.
  if (::getpid() != x.creator_pid) fail("allocator belongs to a different process");
  if (x.busy.test_and_set(std::memory_order_acquire)) fail("concurrent allocator reserve");
  struct Admission {
    std::atomic_flag &flag;
    ~Admission() { flag.clear(std::memory_order_release); }
  } admission{x.busy};
  if (x.poisoned) fail("allocator poisoned by an earlier uncertain write");
  if (!handles || !sessions || x.active.generation == std::numeric_limits<uint64_t>::max() ||
      handles > std::numeric_limits<uint64_t>::max() - x.active.handles ||
      sessions > std::numeric_limits<uint32_t>::max() - x.active.sessions)
    fail("invalid or exhausted allocator range");
  Range result{x.active.handles, x.active.handles + handles, x.active.sessions,
               static_cast<uint32_t>(x.active.sessions + sessions)};
  State next{x.active.generation + 1, result.handle_limit, result.session_limit};
  try {
    auto require_creator = [&x] {
      if (::getpid() != x.creator_pid) fail("allocator belongs to a different process");
    };
    require_creator();
    check_identity(x.dir.get(), x.path);
    if (!equal(read_slot(x.dir.get(), 0), x.active) || !equal(read_slot(x.dir.get(), 1), x.active))
      fail("allocator state changed while locked");
    require_creator();
    write_slot(x.dir.get(), 0, next);
    require_creator();
    write_slot(x.dir.get(), 1, next);
    check_identity(x.dir.get(), x.path);
    require_creator();
    x.active = next;
    require_creator();
    return result;
  } catch (...) { x.poisoned = true; throw; }
}
}
