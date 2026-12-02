#include <cstdint>
#include <iostream>

#include "jcheng_rt_executor/rt_timing.hpp"

namespace {

using jcheng_rt_executor::RtTimingConfig;
using jcheng_rt_executor::RtTimingMonitor;

constexpr std::int64_t kMs = 1'000'000;
constexpr std::int64_t kUs = 1'000;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

void feed(RtTimingMonitor& monitor, std::int64_t first_ns,
          std::int64_t count, std::int64_t step_ns = kMs,
          std::int64_t execution_ns = 100 * kUs) {
  for (std::int64_t index = 0; index < count; ++index) {
    monitor.on_callback(first_ns + index * step_ns, execution_ns);
  }
}

RtTimingConfig config() {
  RtTimingConfig value;
  value.realtime_hz = 1000;
  value.window_ns = 1000 * kMs;
  return value;
}

bool test_nominal_window() {
  RtTimingMonitor monitor(config());
  monitor.reset(0);
  feed(monitor, 0, 1000);
  const auto summary = monitor.poll(1000 * kMs);
  CHECK(summary.has_value());
  CHECK(summary->callbacks == 1000);
  CHECK(summary->window_ns == 1000 * kMs);
  CHECK(summary->measured_hz > 999.999 && summary->measured_hz < 1000.001);
  CHECK(summary->window_max_gap_ns == 1 * kMs);
  CHECK(summary->gap_gt_1p5ms == 0);
  CHECK(summary->gap_gt_2ms == 0);
  CHECK(summary->gap_gt_5ms == 0);
  CHECK(summary->max_callback_execution_ns == 100 * kUs);
  CHECK(!summary->warning);
  CHECK(summary->reason == "ok");
  return true;
}

bool test_ninety_percent_rate_is_not_a_warning() {
  RtTimingMonitor monitor(config());
  monitor.reset(0);
  feed(monitor, 0, 900);
  const auto summary = monitor.poll(1000 * kMs);
  CHECK(summary.has_value());
  CHECK(summary->callbacks == 900);
  CHECK(!summary->warning);
  CHECK(summary->reason == "ok");
  return true;
}

bool test_below_ninety_percent_warns() {
  RtTimingMonitor monitor(config());
  monitor.reset(0);
  feed(monitor, 0, 899);
  const auto summary = monitor.poll(1000 * kMs);
  CHECK(summary.has_value());
  CHECK(summary->warning);
  CHECK(summary->reason == "low_rate");
  return true;
}

bool test_gap_above_two_ms_warns() {
  RtTimingConfig value = config();
  value.min_rate_fraction = 0.0001;  // isolate the gap policy
  RtTimingMonitor monitor(value);
  monitor.reset(0);
  monitor.on_callback(0);
  monitor.on_callback(2500 * kUs);
  monitor.on_callback(5000 * kUs);
  monitor.on_callback(7500 * kUs);
  const auto summary = monitor.poll(1000 * kMs);
  CHECK(summary.has_value());
  CHECK(summary->window_max_gap_ns == 2500 * kUs);
  CHECK(summary->gap_gt_1p5ms == 3);
  CHECK(summary->gap_gt_2ms == 3);
  CHECK(summary->gap_gt_5ms == 0);
  CHECK(summary->warning);
  CHECK(summary->reason == "max_gap");
  return true;
}

bool test_gap_above_five_ms_reason() {
  RtTimingConfig value = config();
  value.min_rate_fraction = 0.0001;  // isolate the gap policy
  RtTimingMonitor monitor(value);
  monitor.reset(0);
  monitor.on_callback(0);
  monitor.on_callback(6 * kMs);
  const auto summary = monitor.poll(1000 * kMs);
  CHECK(summary.has_value());
  CHECK(summary->gap_gt_5ms == 1);
  CHECK(summary->warning);
  CHECK(summary->reason == "gap_gt_5ms");
  return true;
}

bool test_no_callbacks_warns() {
  RtTimingMonitor monitor(config());
  monitor.reset(0);
  const auto summary = monitor.poll(1000 * kMs);
  CHECK(summary.has_value());
  CHECK(summary->callbacks == 0);
  CHECK(summary->measured_hz == 0.0);
  CHECK(summary->warning);
  CHECK(summary->reason == "no_callbacks");
  return true;
}

bool test_window_must_elapse() {
  RtTimingMonitor monitor(config());
  CHECK(!monitor.poll(1000 * kMs).has_value());  // not armed
  monitor.reset(0);
  CHECK(!monitor.poll(500 * kMs).has_value());
  CHECK(monitor.poll(1000 * kMs).has_value());
  return true;
}

bool test_lifetime_gap_persists_across_windows() {
  RtTimingConfig value = config();
  value.min_rate_fraction = 0.0001;
  RtTimingMonitor monitor(value);
  monitor.reset(0);
  monitor.on_callback(0);
  monitor.on_callback(3 * kMs);
  const auto first = monitor.poll(1000 * kMs);
  CHECK(first.has_value());
  CHECK(first->window_max_gap_ns == 3 * kMs);
  CHECK(first->lifetime_max_gap_ns == 3 * kMs);
  CHECK(first->warning);

  monitor.on_callback(1000 * kMs);
  monitor.on_callback(1001 * kMs);
  const auto second = monitor.poll(2000 * kMs);
  CHECK(second.has_value());
  CHECK(second->window_max_gap_ns == 1 * kMs);
  CHECK(second->lifetime_max_gap_ns == 3 * kMs);
  CHECK(!second->warning);
  return true;
}

bool test_reset_clears_lifetime() {
  RtTimingMonitor monitor(config());
  monitor.reset(0);
  monitor.on_callback(0);
  monitor.on_callback(4 * kMs);
  CHECK(monitor.lifetime_max_gap_ns() == 4 * kMs);
  monitor.reset(10 * kMs);
  CHECK(monitor.lifetime_max_gap_ns() == 0);
  return true;
}

bool test_config_normalization() {
  RtTimingConfig value;
  value.realtime_hz = 0;
  value.window_ns = 0;
  value.min_rate_fraction = 2.0;
  RtTimingMonitor monitor(value);
  CHECK(monitor.config().realtime_hz == 1000);
  CHECK(monitor.config().window_ns == 1000 * kMs);
  CHECK(monitor.config().min_rate_fraction == 0.9);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"nominal_window", test_nominal_window},
      {"ninety_percent_rate_is_not_a_warning",
       test_ninety_percent_rate_is_not_a_warning},
      {"below_ninety_percent_warns", test_below_ninety_percent_warns},
      {"gap_above_two_ms_warns", test_gap_above_two_ms_warns},
      {"gap_above_five_ms_reason", test_gap_above_five_ms_reason},
      {"no_callbacks_warns", test_no_callbacks_warns},
      {"window_must_elapse", test_window_must_elapse},
      {"lifetime_gap_persists_across_windows",
       test_lifetime_gap_persists_across_windows},
      {"reset_clears_lifetime", test_reset_clears_lifetime},
      {"config_normalization", test_config_normalization},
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
