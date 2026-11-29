#include "washbot_base_driver/p6_allocator.hpp"
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>
using washbot_base_driver::p6_allocator::Allocator;
int main(int argc, char **argv) try {
  if (argc < 3) throw std::runtime_error("missing helper arguments");
  const std::string op(argv[1]), path(argv[2]);
  if (op == "provision" && argc == 3) {
    Allocator::provision(path);
    std::cout << "provisioned\n";
  } else if (op == "reserve" && argc == 5) {
    Allocator a(path);
    auto r = a.reserve(std::stoull(argv[3]), static_cast<uint32_t>(std::stoul(argv[4])));
    std::cout << r.handle_seed << ' ' << r.handle_limit << ' ' << r.session_seed << ' ' << r.session_limit << '\n';
  } else if (op == "poison" && argc == 3) {
    Allocator a(path);
    bool failed_once = false, failed_twice = false;
    try { (void)a.reserve(5, 7); } catch (...) { failed_once = true; }
    try { (void)a.reserve(5, 7); } catch (...) { failed_twice = true; }
    if (!failed_once || !failed_twice) throw std::runtime_error("failure was not sticky");
    std::cout << "poisoned\n";
  } else if (op == "hold" && argc == 3) {
    Allocator a(path);
    std::cout << "locked" << std::endl;
    std::string line;
    std::getline(std::cin, line);
  } else throw std::runtime_error("invalid helper arguments");
  return 0;
} catch (const std::exception &e) {
  std::cerr << "allocator helper rejected: " << e.what() << '\n';
  return 42;
}
