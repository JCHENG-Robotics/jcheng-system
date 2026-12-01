// R3b tests for the ROS-free executor core. Plain C++ + CTest, no gtest.
//
// The cases mirror phase1-r1/test_rt_sim.py 1:1, plus a 60 s streaming run.

#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

#include "jcheng_rt_executor/executor_core.hpp"

namespace {

using jcheng_rt_executor::Command;
using jcheng_rt_executor::ExecutorCore;
using jcheng_rt_executor::Joints;
using jcheng_rt_executor::Segment;

constexpr std::int64_t kMs = 1'000'000;

Joints q7(double value) {
  Joints q{};
  q.fill(value);
  return q;
}

Segment chunk(std::int64_t t0_ms, std::int64_t t1_ms, double q0, double q1,
              double v0 = 0.0, double v1 = 0.0) {
  Segment s;
  s.t0_ns = t0_ms * kMs;
  s.t1_ns = t1_ms * kMs;
  s.q0 = q7(q0);
  s.q1 = q7(q1);
  s.v0 = q7(v0);
  s.v1 = q7(v1);
  return s;
}

bool all_near(const Joints& a, const Joints& b, double eps = 1e-9) {
  for (std::size_t i = 0; i < a.size(); ++i) {
    if (std::abs(a[i] - b[i]) > eps) {
      return false;
    }
  }
  return true;
}

#define CHECK(cond)                                                       \
  do {                                                                    \
    if (!(cond)) {                                                        \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n';          \
      return false;                                                       \
    }                                                                     \
  } while (0)

bool test_epoch_must_be_strictly_newer() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  const std::vector<Segment> plan{chunk(0, 10, 0.0, 0.1)};
  CHECK(ex.submit(1, plan));
  CHECK(!ex.submit(1, plan));
  CHECK(!ex.submit(0, plan));
  CHECK(ex.submit(2, plan));
  return true;
}

bool test_submit_rejects_empty_plan() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  CHECK(!ex.submit(1, {}));
  return true;
}

bool test_submit_clears_hold() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  const std::vector<Segment> plan{chunk(0, 10, 0.0, 0.1)};
  CHECK(ex.submit(1, plan));
  CHECK(ex.hold(2));
  CHECK(ex.holding());
  CHECK(ex.submit(3, plan));
  CHECK(!ex.holding());
  return true;
}

bool test_one_prepared_and_one_promotion() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  const std::vector<Segment> plan{
      chunk(0, 100, 0.0, 0.1),
      chunk(100, 200, 0.1, 0.2),
      chunk(200, 300, 0.2, 0.3),
  };
  CHECK(ex.submit(1, plan));

  ex.tick(0);
  CHECK(ex.prepared() != nullptr);
  CHECK(ex.prepared()->t0_ns == 100 * kMs);
  CHECK(ex.index() == 1);

  ex.tick(100 * kMs);
  CHECK(ex.prepared() != nullptr);
  CHECK(ex.prepared()->t0_ns == 200 * kMs);
  CHECK(ex.index() == 2);

  ex.tick(200 * kMs);
  CHECK(ex.prepared() == nullptr);
  CHECK(ex.index() == 3);
  return true;
}

bool test_exact_start_no_early_promotion() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  const std::vector<Segment> plan{
      chunk(0, 100, 0.0, 0.1),
      chunk(100, 200, 0.1, 0.2),
  };
  CHECK(ex.submit(1, plan));

  ex.tick(0);
  ex.tick(99 * kMs);
  CHECK(ex.prepared() != nullptr);
  CHECK(ex.last_command().q[0] < 0.1);
  CHECK(ex.index() == 1);

  ex.tick(100 * kMs);
  CHECK(ex.prepared() == nullptr);
  CHECK(ex.index() == 2);
  CHECK(std::abs(ex.last_command().q[0] - 0.1) < 1e-9);
  return true;
}

bool test_underrun_holds_endpoint() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  CHECK(ex.submit(1, {chunk(0, 100, 0.0, 0.5)}, /*final=*/false));

  ex.tick(0);
  ex.tick(50 * kMs);
  const Command c = ex.tick(101 * kMs);

  CHECK(all_near(c.q, q7(0.5)));
  CHECK(all_near(c.v, q7(0.0)));
  CHECK(ex.underruns() == 1);
  CHECK(!ex.completed());
  return true;
}

bool test_gap_holds_without_underrun() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  CHECK(ex.submit(1, {chunk(0, 100, 0.0, 0.5), chunk(150, 200, 0.5, 1.0)}));

  Command c;
  for (std::int64_t t = 0; t <= 120; ++t) {
    c = ex.tick(t * kMs);
  }
  CHECK(all_near(c.q, q7(0.5)));
  CHECK(all_near(c.v, q7(0.0)));
  CHECK(ex.underruns() == 0);
  CHECK(ex.prepared() != nullptr);

  c = ex.tick(160 * kMs);
  CHECK(c.q[0] > 0.5);
  return true;
}

bool test_final_segment_completes() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  CHECK(ex.submit(1, {chunk(0, 10, 0.0, 0.2), chunk(10, 20, 0.2, 0.4)}));

  Command c;
  for (std::int64_t t = 0; t <= 25; ++t) {
    c = ex.tick(t * kMs);
  }
  CHECK(ex.completed());
  CHECK(ex.underruns() == 0);
  CHECK(all_near(c.q, q7(0.4)));
  CHECK(all_near(c.v, q7(0.0)));
  CHECK(ex.completion_q().has_value());
  CHECK(all_near(*ex.completion_q(), q7(0.4)));
  return true;
}

bool test_hold_invalidates_prepared() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  CHECK(ex.submit(1, {chunk(0, 100, 0.0, 0.1), chunk(100, 200, 0.1, 0.9)}));

  ex.tick(0);
  ex.tick(50 * kMs);
  const Joints held = ex.last_command().q;

  CHECK(ex.prepared() != nullptr);
  CHECK(ex.hold(2));
  CHECK(ex.prepared() == nullptr);
  CHECK(ex.holding());

  const Command c = ex.tick(150 * kMs);
  CHECK(all_near(c.q, held));
  CHECK(all_near(c.v, q7(0.0)));
  CHECK(ex.hold_epoch() == 2);
  return true;
}

bool test_hold_requires_newer_epoch() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  CHECK(ex.submit(1, {chunk(0, 10, 0.0, 0.1)}));
  CHECK(!ex.hold(1));
  CHECK(ex.hold(2));
  return true;
}

bool test_late_callback_does_not_repay_debt() {
  ExecutorCore ex(1 * kMs, 4);
  CHECK(ex.submit(1, {chunk(0, 1000, 0.0, 1.0)}));

  ex.tick(0);
  const Command c = ex.tick(100 * kMs);
  CHECK(ex.debt_dropped());
  CHECK(c.q[0] < 0.01);
  return true;
}

bool test_streaming_60s() {
  ExecutorCore ex(1 * kMs, 1'000'000'000);
  constexpr std::int64_t kDurationMs = 60'000;
  constexpr std::int64_t kChunkMs = 100;
  constexpr double kStep = 0.01;

  CHECK(ex.submit(1, {chunk(0, kChunkMs, 0.0, kStep)}, /*final=*/false));

  double max_step = 0.0;
  Joints prev{};
  bool have_prev = false;

  for (std::int64_t t = 1; t <= kDurationMs; ++t) {
    if (t % kChunkMs == kChunkMs / 2) {
      const std::int64_t next = (t / kChunkMs + 1) * kChunkMs;
      if (next >= kDurationMs) {
        continue;
      }
      const double q0 = static_cast<double>(next / kChunkMs) * kStep;
      ex.append(1, {chunk(next, next + kChunkMs, q0, q0 + kStep)});
      if (next + kChunkMs >= kDurationMs) {
        ex.finalize(1);
      }
    }

    const Command c = ex.tick(t * kMs);
    if (have_prev) {
      for (std::size_t i = 0; i < c.q.size(); ++i) {
        max_step = std::max(max_step, std::abs(c.q[i] - prev[i]));
      }
    }
    prev = c.q;
    have_prev = true;
  }

  CHECK(ex.completed());
  CHECK(ex.underruns() == 0);
  CHECK(ex.index() == 600);
  CHECK(ex.total() == 600);
  CHECK(max_step < 0.001);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"epoch_must_be_strictly_newer", test_epoch_must_be_strictly_newer},
      {"submit_rejects_empty_plan", test_submit_rejects_empty_plan},
      {"submit_clears_hold", test_submit_clears_hold},
      {"one_prepared_and_one_promotion", test_one_prepared_and_one_promotion},
      {"exact_start_no_early_promotion", test_exact_start_no_early_promotion},
      {"underrun_holds_endpoint", test_underrun_holds_endpoint},
      {"gap_holds_without_underrun", test_gap_holds_without_underrun},
      {"final_segment_completes", test_final_segment_completes},
      {"hold_invalidates_prepared", test_hold_invalidates_prepared},
      {"hold_requires_newer_epoch", test_hold_requires_newer_epoch},
      {"late_callback_does_not_repay_debt", test_late_callback_does_not_repay_debt},
      {"streaming_60s", test_streaming_60s},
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
  std::cout << (failed == 0 ? "OK" : "FAILED") << " " << (sizeof(cases) / sizeof(cases[0]) - failed)
            << "/" << (sizeof(cases) / sizeof(cases[0])) << '\n';
  return failed == 0 ? 0 : 1;
}
