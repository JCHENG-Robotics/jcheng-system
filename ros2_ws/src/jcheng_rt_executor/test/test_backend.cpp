#include <cstdint>
#include <iostream>
#include <string>

#include "jcheng_rt_executor/backend.hpp"

namespace {

using jcheng_rt_executor::Command;
using jcheng_rt_executor::FakeBackend;
using jcheng_rt_executor::Joints;

Joints q7(double v) {
  Joints q{};
  q.fill(v);
  return q;
}

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

bool test_lifecycle() {
  FakeBackend backend;
  std::string error;
  CHECK(!backend.healthy());
  CHECK(backend.connect(&error));
  CHECK(!backend.healthy());
  CHECK(backend.start(&error));
  CHECK(backend.healthy());
  backend.stop();
  CHECK(!backend.healthy());
  backend.disconnect();
  CHECK(!backend.healthy());
  return true;
}

bool test_push_and_state() {
  FakeBackend backend;
  std::string error;
  CHECK(backend.connect(&error));
  CHECK(backend.start(&error));

  Command command;
  command.q = q7(0.1);
  command.v = q7(0.2);
  CHECK(backend.push(command, &error));

  const auto state = backend.state();
  CHECK(state.q[0] == 0.1);
  CHECK(state.v[0] == 0.2);
  CHECK(state.stamp_ns > 0);
  CHECK(state.quality == 0);  // never claims a real measurement
  CHECK(state.connected);
  return true;
}

bool test_hold_zeroes_velocity() {
  FakeBackend backend;
  std::string error;
  CHECK(backend.connect(&error));
  CHECK(backend.start(&error));
  Command command;
  command.q = q7(0.3);
  command.v = q7(0.4);
  CHECK(backend.push(command, &error));
  CHECK(backend.hold(&error));
  CHECK(backend.state().v[0] == 0.0);
  CHECK(backend.state().q[0] == 0.3);
  return true;
}

bool test_emergency_stop_unhealthy() {
  FakeBackend backend;
  std::string error;
  CHECK(backend.connect(&error));
  CHECK(backend.start(&error));
  CHECK(backend.healthy());
  CHECK(backend.emergency_stop());
  CHECK(!backend.healthy());
  CHECK(backend.state().v[0] == 0.0);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"lifecycle", test_lifecycle},
      {"push_and_state", test_push_and_state},
      {"hold_zeroes_velocity", test_hold_zeroes_velocity},
      {"emergency_stop_unhealthy", test_emergency_stop_unhealthy},
  };
  int failed = 0;
  for (const Case& c : cases) {
    if (c.fn()) {
      std::cout << "PASS " << c.name << '\n';
    } else {
      std::cout << "FAIL " << c.name << '\n';
      ++failed;
    }
  }
  std::cout << (failed == 0 ? "OK" : "FAILED") << '\n';
  return failed == 0 ? 0 : 1;
}
