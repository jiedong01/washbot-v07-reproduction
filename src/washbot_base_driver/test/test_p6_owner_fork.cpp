// Run only in the task's isolated namespaces; uses loopback UDP.
#include "../src/p6_owner_runtime.hpp"
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

namespace po = washbot_base_driver::p6_owner;
static void check(bool ok, const char *what) {
  if (!ok) { std::fprintf(stderr, "FAIL: %s\n", what); std::exit(1); }
}
int main(int argc, char **argv) {
  check(argc == 3, "two fresh empty state directories required");
  alarm(15);
  po::provision(argv[1]); po::provision(argv[2]);
  po::Config a; a.state_dir = argv[1]; a.local_ip = "127.0.0.1"; a.local_port = 32002;
  a.mcu_ip = "127.0.0.2"; a.mcu_port = 32001;
  po::Config b = a; b.state_dir = argv[2]; b.local_port = 32003;
  auto owner = std::make_unique<po::Runtime>(a);
  bool second_rejected = false;
  try { po::Runtime second(b); } catch (const std::exception &) { second_rejected = true; }
  check(second_rejected, "same-process second owner must be refused");
  int p2c[2], c2p[2];
  check(pipe(p2c) == 0 && pipe(c2p) == 0, "pipes");
  const pid_t child = fork();
  check(child >= 0, "fork");
  if (child == 0) {
    close(p2c[1]); close(c2p[0]);
    const auto inherited = owner->state();
    if (inherited.handle || inherited.phase != po::ps::Phase::NoLink ||
        owner->acquire(po::kManualWorkflow).code != po::ps::Submit::Unauthorized) _exit(21);
    bool denied = false;
    try { po::Runtime other(b); } catch (const std::exception &) { denied = true; }
    if (!denied) _exit(22);
    char byte = 'R';
    if (write(c2p[1], &byte, 1) != 1 || read(p2c[0], &byte, 1) != 1) _exit(23);
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) _exit(24);
    sockaddr_in address{}; address.sin_family = AF_INET; address.sin_port = htons(32002);
    if (inet_pton(AF_INET, "127.0.0.1", &address.sin_addr) != 1 ||
        bind(fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) != 0) _exit(25);
    close(fd); _exit(0);
  }
  close(p2c[0]); close(c2p[1]);
  char byte = 0;
  check(read(c2p[0], &byte, 1) == 1 && byte == 'R', "child ready");
  owner.reset();  // parent's socket closes; child must not retain it
  byte = 'X'; check(write(p2c[1], &byte, 1) == 1, "parent release");
  int status = 0;
  check(waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0,
        "inherited owner/session/socket guard");
  po::Runtime again(a);  // child has exited and cannot keep directory lock
  std::puts("P6_OWNER_FORK_AND_SINGLETON_PASS");
}
