#include "washbot_base_driver/p6_allocator.hpp"
#include <sys/stat.h>
#include <sys/wait.h>
#include <poll.h>
#include <signal.h>
#include <unistd.h>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

using washbot_base_driver::p6_allocator::Allocator;
using washbot_base_driver::p6_allocator::Range;
static std::mutex gate_mutex;
static std::condition_variable gate_cv;
static bool gate_ready = false, gate_release = false, worker_failed = false;
static thread_local bool gate_this_thread = false;
extern "C" void p6_allocator_test_gate() {
  if (!gate_this_thread) return;
  gate_this_thread = false;
  std::unique_lock<std::mutex> lock(gate_mutex);
  gate_ready = true;
  gate_cv.notify_all();
  gate_cv.wait(lock, [] { return gate_release; });
}
static void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
static char run_child(std::unique_ptr<Allocator> &a, const std::string &path, bool check_inherited) {
  int fds[2];
  if (::pipe(fds) != 0) return '?';
  pid_t child = ::fork();
  if (child < 0) { ::close(fds[0]); ::close(fds[1]); return '?'; }
  if (child == 0) {
    ::close(fds[0]);
    ::alarm(3);
    char result = 'A';
    if (check_inherited) {
      try { (void)a->reserve(3, 4); }
      catch (const std::exception &e) {
        result = std::strstr(e.what(), "different process") ? 'P' : 'E';
      } catch (...) { result = 'E'; }
      // Child closes only its inherited descriptor; parent must remain locked.
      a.reset();
    } else {
      a.reset();  // do not let this third process's inherited fd maintain the lock
      try { Allocator another(path); }
      catch (const std::exception &e) {
        result = std::strstr(e.what(), "locked") ? 'L' : 'E';
      } catch (...) { result = 'E'; }
    }
    (void)::write(fds[1], &result, 1);
    _exit(0);
  }
  ::close(fds[1]);
  struct pollfd pfd{fds[0], POLLIN, 0};
  char result = '?';
  if (::poll(&pfd, 1, 5000) > 0) (void)::read(fds[0], &result, 1);
  else ::kill(child, SIGKILL);
  ::close(fds[0]);
  int status = 0;
  if (::waitpid(child, &status, 0) != child || !WIFEXITED(status) || WEXITSTATUS(status) != 0)
    return '?';
  return result;
}
int main(int argc, char **argv) try {
  check(argc == 2, "state directory argument required");
  ::alarm(20);
  const std::string path(argv[1]);
  check(std::filesystem::create_directory(path), "state directory exists");
  check(::chmod(path.c_str(), 0700) == 0, "state directory mode failed");
  Allocator::provision(path);
  auto a = std::make_unique<Allocator>(path);
  const auto burn = a->reserve(1, 1);
  Range worker_range{};
  std::thread worker([&] {
    try { gate_this_thread = true; worker_range = a->reserve(3, 4); }
    catch (...) { std::lock_guard<std::mutex> lock(gate_mutex); worker_failed = true; gate_cv.notify_all(); }
  });
  bool reached_gate = false;
  {
    std::unique_lock<std::mutex> lock(gate_mutex);
    reached_gate = gate_cv.wait_for(lock, std::chrono::seconds(5), [] { return gate_ready || worker_failed; }) && gate_ready;
  }
  bool concurrent_rejected = false;
  char inherited_result = '?', independent_result = '?';
  if (reached_gate) {
    try { (void)a->reserve(3, 4); }
    catch (const std::exception &e) { concurrent_rejected = std::strstr(e.what(), "concurrent") != nullptr; }
    inherited_result = run_child(a, path, true);
    independent_result = run_child(a, path, false);
  }
  {
    std::lock_guard<std::mutex> lock(gate_mutex);
    gate_release = true;
  }
  gate_cv.notify_all();
  worker.join();
  check(reached_gate && !worker_failed, "worker did not complete through scheduling gate");
  check(concurrent_rejected, "same instance allowed concurrent reserve");
  check(inherited_result == 'P', "forked instance was not rejected before the busy check");
  check(independent_result == 'L', "child close released the parent's process lock");
  check(worker_range.handle_seed == burn.handle_limit && worker_range.session_seed == burn.session_limit,
        "worker range changed unexpectedly");
  const auto later = a->reserve(2, 3);
  check(later.handle_seed == worker_range.handle_limit && later.session_seed == worker_range.session_limit,
        "later reservation overlaps the worker");
  std::cout << "same-instance concurrent call rejected; fork rejected before busy check; parent lock retained\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << "allocator concurrency test failure: " << e.what() << '\n';
  return 1;
}
