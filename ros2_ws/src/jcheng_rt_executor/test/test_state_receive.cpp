#include <cstdint>
#include <iostream>

#include "jcheng_rt_executor/state_receive.hpp"

namespace {

using jcheng_rt_executor::StateReceiveTracker;

constexpr std::int64_t kMs = 1'000'000;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

bool test_new_sample_advances_stamp() {
  StateReceiveTracker tracker;
  CHECK(tracker.last_sample_ns() == 0);
  CHECK(!tracker.fresh(0));

  CHECK(tracker.observe(1, 1 * kMs));
  CHECK(tracker.last_sample_ns() == 1 * kMs);
  CHECK(tracker.consecutive_misses() == 0);
  CHECK(tracker.fresh(1 * kMs));
  CHECK(tracker.fresh(200 * kMs));
  CHECK(!tracker.fresh(201 * kMs + 1));
  return true;
}

bool test_zero_receive_never_restamps() {
  StateReceiveTracker tracker;
  CHECK(tracker.observe(1, 1 * kMs));
  CHECK(!tracker.observe(0, 2 * kMs));
  CHECK(tracker.last_sample_ns() == 1 * kMs);
  CHECK(tracker.consecutive_misses() == 1);
  CHECK(tracker.fresh(2 * kMs));

  CHECK(!tracker.observe(0, 3 * kMs));
  CHECK(tracker.last_sample_ns() == 1 * kMs);
  CHECK(tracker.consecutive_misses() == 2);
  CHECK(tracker.fresh(3 * kMs));

  // A real sample resumes the stream and clears the miss streak.
  CHECK(tracker.observe(1, 300 * kMs));
  CHECK(tracker.last_sample_ns() == 300 * kMs);
  CHECK(tracker.consecutive_misses() == 0);
  CHECK(tracker.fresh(300 * kMs));
  return true;
}

bool test_retained_sample_expires() {
  StateReceiveTracker tracker;
  CHECK(tracker.observe(1, 10 * kMs));
  CHECK(!tracker.observe(0, 210 * kMs));
  CHECK(tracker.fresh(209 * kMs));
  CHECK(!tracker.fresh(211 * kMs));
  return true;
}

bool test_clock_regression_is_not_fresh() {
  StateReceiveTracker tracker;
  CHECK(tracker.observe(1, 500 * kMs));
  CHECK(!tracker.fresh(499 * kMs));
  return true;
}

bool test_reset_clears_everything() {
  StateReceiveTracker tracker;
  CHECK(tracker.observe(1, 1 * kMs));
  CHECK(!tracker.observe(0, 2 * kMs));
  tracker.reset();
  CHECK(tracker.last_sample_ns() == 0);
  CHECK(tracker.consecutive_misses() == 0);
  CHECK(!tracker.fresh(1 * kMs));
  return true;
}

bool test_non_positive_stale_window_uses_default() {
  StateReceiveTracker tracker(0);
  CHECK(tracker.stale_after_ns() == StateReceiveTracker::kDefaultStaleAfterNs);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"new_sample_advances_stamp", test_new_sample_advances_stamp},
      {"zero_receive_never_restamps", test_zero_receive_never_restamps},
      {"retained_sample_expires", test_retained_sample_expires},
      {"clock_regression_is_not_fresh", test_clock_regression_is_not_fresh},
      {"reset_clears_everything", test_reset_clears_everything},
      {"non_positive_stale_window_uses_default",
       test_non_positive_stale_window_uses_default},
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
