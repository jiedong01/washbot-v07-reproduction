#include "washbot_base_driver/p6_allocator.hpp"
#include "washbot_base_driver/p6_session.hpp"
#include <sys/stat.h>
#include <filesystem>
#include <iostream>
#include <stdexcept>

namespace a = washbot_base_driver::p6_allocator;
namespace s = washbot_base_driver::p6_session;
static void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}
int main(int argc, char **argv) try {
  check(argc == 2, "state directory argument required");
  check(std::filesystem::create_directory(argv[1]), "state directory exists");
  check(::chmod(argv[1], 0700) == 0, "state directory mode failed");
  a::Allocator::provision(argv[1]);
  a::Allocator allocator(argv[1]);
  const auto range = allocator.reserve(3, 4);
  check(range.handle_seed == 1 && range.handle_limit == 4 &&
        range.session_seed == 0 && range.session_limit == 4, "incorrect initial range");
  s::Config cfg;
  cfg.mcu = s::Endpoint{{127,0,0,2},32001};
  cfg.handle_seed = range.handle_seed;
  cfg.handle_limit = range.handle_limit;
  cfg.session_seed = range.session_seed;
  cfg.session_limit = range.session_limit;
  s::Session session(cfg);  // production constructor and original range, no test hooks
  check(session.acquire(42, 1000).code == s::Submit::NotReady, "config rejected before LINK");
  // Independent fixed RC1 LINK fixture copied from the Session tests. Pure in-memory receive.
  const uint8_t link[] = {
    0xaa,0x55,0x06,0x23,0x01,0x00,0x18,0x00,0x08,0x07,0x06,0x05,0x04,0x03,0x02,0x01,
    0x08,0xe2,0x01,0x00,0,0,0,0,0,0,0,0,0x01,0x07,0,0,0x34,0x41
  };
  check(session.receive(cfg.mcu, link, sizeof(link), 1001), "LINK fixture rejected");
  const auto result = session.acquire(42, 1001);
  check(result.code == s::Submit::Ok && result.handle == 2, "first actual Session acquire rejected");
  check(session.phase() == s::Phase::Opening && session.session_id() > range.session_seed &&
        session.session_id() <= range.session_limit, "Session identity is outside reservation");
  std::cout << "fresh range accepted by actual Session acquire; OPEN only queued\n";
  return 0;
} catch (const std::exception &e) {
  std::cerr << "allocator Session integration failure: " << e.what() << '\n';
  return 1;
}
