// R3d tests: quintic endpoints/continuity and the limit envelope.

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

#include "jcheng_rt_executor/executor_core.hpp"
#include "jcheng_rt_executor/limit_envelope.hpp"

namespace {

using jcheng_rt_executor::Command;
using jcheng_rt_executor::Joints;
using jcheng_rt_executor::Limits;
using jcheng_rt_executor::Segment;
using jcheng_rt_executor::detail::sample;
using jcheng_rt_executor::validate_plan;
using jcheng_rt_executor::validate_segment;

constexpr std::int64_t kMs = 1'000'000;

Joints q7(double v) {
  Joints q{};
  q.fill(v);
  return q;
}

Segment seg(double q0, double q1, double v0 = 0.0, double v1 = 0.0, double a0 = 0.0,
            double a1 = 0.0, std::int64_t t0_ms = 0, std::int64_t t1_ms = 1000) {
  Segment s;
  s.t0_ns = t0_ms * kMs;
  s.t1_ns = t1_ms * kMs;
  s.q0 = q7(q0);
  s.q1 = q7(q1);
  s.v0 = q7(v0);
  s.v1 = q7(v1);
  s.a0 = q7(a0);
  s.a1 = q7(a1);
  return s;
}

Limits limits() {
  Limits l;
  l.enabled = true;
  l.q_min = q7(-2.0);
  l.q_max = q7(2.0);
  l.v_max = 10.0;
  l.a_max = 100.0;
  return l;
}

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

#define CHECK_NEAR(a, b, eps)                                             \
  do {                                                                    \
    if (std::abs((a) - (b)) > (eps)) {                                    \
      std::cerr << __LINE__ << ": CHECK_NEAR failed: " #a " vs " #b << '\n'; \
      return false;                                                       \
    }                                                                     \
  } while (0)

bool test_quintic_endpoints() {
  const Segment s = seg(0.1, 0.9, 0.2, -0.1, 0.3, -0.4, 0, 500);
  const Command start = sample(s, s.t0_ns);
  const Command end = sample(s, s.t1_ns);
  for (std::size_t i = 0; i < 7; ++i) {
    CHECK_NEAR(start.q[i], 0.1, 1e-12);
    CHECK_NEAR(start.v[i], 0.2, 1e-12);
    CHECK_NEAR(start.a[i], 0.3, 1e-12);
    CHECK_NEAR(end.q[i], 0.9, 1e-12);
    CHECK_NEAR(end.v[i], -0.1, 1e-12);
    CHECK_NEAR(end.a[i], -0.4, 1e-12);
  }
  return true;
}

bool test_quintic_boundary_continuity() {
  const Segment a = seg(0.0, 0.5, 0.0, 0.1, 0.0, 0.2, 0, 500);
  const Segment b = seg(0.5, 1.0, 0.1, 0.0, 0.2, 0.0, 500, 1000);
  const Command end_a = sample(a, a.t1_ns);
  const Command start_b = sample(b, b.t0_ns);
  for (std::size_t i = 0; i < 7; ++i) {
    CHECK_NEAR(end_a.q[i], start_b.q[i], 1e-12);
    CHECK_NEAR(end_a.v[i], start_b.v[i], 1e-12);
    CHECK_NEAR(end_a.a[i], start_b.a[i], 1e-12);
  }
  return true;
}

bool test_disabled_limits_accept() {
  const Limits l;  // disabled
  CHECK(validate_segment(seg(-9.0, 9.0), l).ok);
  return true;
}

bool test_joint_range_rejects() {
  const Limits l = limits();
  CHECK(!validate_segment(seg(-3.0, 0.0), l).ok);
  CHECK(!validate_segment(seg(0.0, 3.0), l).ok);
  return true;
}

bool test_velocity_limit_rejects() {
  const Limits l = limits();
  // A 1 rad move in 0.1 s has a quintic peak velocity of 18.75 rad/s.
  CHECK(!validate_segment(seg(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0, 100), l).ok);
  return true;
}

bool test_acceleration_limit_rejects() {
  Limits l = limits();
  l.a_max = 10.0;
  // The same move has a quintic peak acceleration of ~577 rad/s^2.
  CHECK(!validate_segment(seg(0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0, 100), l).ok);
  return true;
}

bool test_valid_segment_accepts() {
  const Limits l = limits();
  CHECK(validate_segment(seg(-1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0, 1000), l).ok);
  return true;
}

bool test_plan_continuity_rejects() {
  const Limits l;  // disabled: isolate the continuity check
  const std::vector<Segment> gap{seg(0.0, 0.5, 0, 0, 0, 0, 0, 500),
                                 seg(0.6, 1.0, 0, 0, 0, 0, 500, 1000)};
  CHECK(!validate_plan(gap, l).ok);

  const std::vector<Segment> time_gap{seg(0.0, 0.5, 0, 0, 0, 0, 0, 500),
                                      seg(0.5, 1.0, 0, 0, 0, 0, 600, 1000)};
  CHECK(!validate_plan(time_gap, l).ok);

  const std::vector<Segment> ok{seg(0.0, 0.5, 0, 0, 0, 0, 0, 500),
                                seg(0.5, 1.0, 0, 0, 0, 0, 500, 1000)};
  CHECK(validate_plan(ok, l).ok);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"quintic_endpoints", test_quintic_endpoints},
      {"quintic_boundary_continuity", test_quintic_boundary_continuity},
      {"disabled_limits_accept", test_disabled_limits_accept},
      {"joint_range_rejects", test_joint_range_rejects},
      {"velocity_limit_rejects", test_velocity_limit_rejects},
      {"acceleration_limit_rejects", test_acceleration_limit_rejects},
      {"valid_segment_accepts", test_valid_segment_accepts},
      {"plan_continuity_rejects", test_plan_continuity_rejects},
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
