#include <cstdint>
#include <iostream>

#include "jcheng_rt_executor/measured_state_qualification.hpp"

namespace {

using jcheng_rt_executor::MeasuredStateQualification;

constexpr std::int64_t kMs = 1'000'000;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

bool test_unarmed_never_qualifies() {
  MeasuredStateQualification gate;
  gate.reset(0);
  CHECK(!gate.observe(1 * kMs));
  CHECK(!gate.qualified());
  CHECK(!gate.timed_out(10'000 * kMs));
  return true;
}

bool test_sample_before_boundary_is_rejected() {
  MeasuredStateQualification gate;
  gate.reset(100 * kMs);
  CHECK(!gate.observe(99 * kMs));
  CHECK(!gate.qualified());
  CHECK(gate.observe(100 * kMs));
  CHECK(gate.qualified());
  CHECK(gate.first_sample_ns() == 100 * kMs);
  CHECK(gate.observe(101 * kMs));  // stays qualified
  CHECK(gate.first_sample_ns() == 100 * kMs);
  return true;
}

bool test_timeout_boundary() {
  MeasuredStateQualification gate;
  gate.reset(100 * kMs);
  CHECK(!gate.timed_out(849 * kMs));
  CHECK(gate.timed_out(850 * kMs));
  CHECK(gate.timeout_ns() == 750 * kMs);
  return true;
}

bool test_late_sample_qualifies() {
  MeasuredStateQualification gate;
  gate.reset(100 * kMs);
  CHECK(gate.observe(800 * kMs));
  CHECK(gate.qualified());
  CHECK(!gate.timed_out(900 * kMs));
  return true;
}

bool test_reset_rearms() {
  MeasuredStateQualification gate;
  gate.reset(100 * kMs);
  CHECK(gate.observe(100 * kMs));
  CHECK(gate.qualified());
  gate.reset(500 * kMs);
  CHECK(!gate.qualified());
  CHECK(!gate.observe(499 * kMs));
  CHECK(gate.observe(500 * kMs));
  return true;
}

bool test_non_positive_timeout_uses_default() {
  MeasuredStateQualification gate(0);
  CHECK(gate.timeout_ns() == MeasuredStateQualification::kDefaultTimeoutNs);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"unarmed_never_qualifies", test_unarmed_never_qualifies},
      {"sample_before_boundary_is_rejected",
       test_sample_before_boundary_is_rejected},
      {"timeout_boundary", test_timeout_boundary},
      {"late_sample_qualifies", test_late_sample_qualifies},
      {"reset_rearms", test_reset_rearms},
      {"non_positive_timeout_uses_default",
       test_non_positive_timeout_uses_default},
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
