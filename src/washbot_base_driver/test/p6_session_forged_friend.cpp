// Build-boundary probe only: no network or device access.
#include "washbot_base_driver/p6_session.hpp"
namespace washbot_base_driver::p6_session::test_support {
class SessionHarness {
 public:
  static std::unique_ptr<Session> construct(const Config &c) {
    std::array<Rule,8> rules{};
    rules[0]={42,wire::Type::Spray};
    return std::unique_ptr<Session>(new Session(c,rules));
  }
};
}
int main() {
  washbot_base_driver::p6_session::Config cfg{};
  cfg.handle_seed=100; cfg.handle_limit=200; cfg.session_limit=100;
  auto session=washbot_base_driver::p6_session::test_support::SessionHarness::construct(cfg);
  return session ? 0 : 1;
}
