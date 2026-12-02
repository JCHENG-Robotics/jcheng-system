#include <cstdint>
#include <iostream>

#include "jcheng_rt_executor/feedback_watchdog.hpp"

namespace {

using jcheng_rt_executor::FeedbackWatchdog;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

bool test_no_feedback_is_expired() {
  FeedbackWatchdog wd;
  CHECK(wd.expired(0));
  CHECK(!wd.has_feedback());
  return true;
}

bool test_fresh_feedback_is_ok() {
  FeedbackWatchdog wd(20'000'000);
  wd.on_feedback(1'000'000);
  CHECK(!wd.expired(5'000'000));
  CHECK(!wd.expired(21'000'000));
  return true;
}

bool test_stale_feedback_expires() {
  FeedbackWatchdog wd(20'000'000);
  wd.on_feedback(1'000'000);
  CHECK(wd.expired(21'000'001));
  return true;
}

bool test_zero_stamp_is_not_a_sample() {
  FeedbackWatchdog wd(20'000'000);
  wd.on_feedback(0);
  CHECK(!wd.has_feedback());
  CHECK(wd.expired(0));
  wd.on_feedback(-1);
  CHECK(!wd.has_feedback());
  return true;
}

bool test_duplicate_stamp_does_not_extend() {
  FeedbackWatchdog wd(20'000'000);
  wd.on_feedback(1'000'000);
  CHECK(wd.expired(21'000'001));
  wd.on_feedback(1'000'000);
  CHECK(wd.expired(22'000'000));
  return true;
}

bool test_reset_returns_to_fail_closed() {
  FeedbackWatchdog wd;
  wd.on_feedback(1'000'000);
  CHECK(!wd.expired(2'000'000));
  wd.reset();
  CHECK(wd.expired(2'000'000));
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"no_feedback_is_expired", test_no_feedback_is_expired},
      {"fresh_feedback_is_ok", test_fresh_feedback_is_ok},
      {"stale_feedback_expires", test_stale_feedback_expires},
      {"zero_stamp_is_not_a_sample", test_zero_stamp_is_not_a_sample},
      {"duplicate_stamp_does_not_extend", test_duplicate_stamp_does_not_extend},
      {"reset_returns_to_fail_closed", test_reset_returns_to_fail_closed},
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
