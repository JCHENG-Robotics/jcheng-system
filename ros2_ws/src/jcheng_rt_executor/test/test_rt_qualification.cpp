#include <cstdint>
#include <iostream>

#include "jcheng_rt_executor/rt_qualification.hpp"

namespace {

using jcheng_rt_executor::RtQualificationConfig;
using jcheng_rt_executor::RtQualificationGate;

constexpr std::int64_t kMs = 1'000'000;

#define CHECK(cond)                                              \
  do {                                                           \
    if (!(cond)) {                                               \
      std::cerr << __LINE__ << ": CHECK failed: " #cond << '\n'; \
      return false;                                              \
    }                                                            \
  } while (0)

void feed(RtQualificationGate& gate, std::int64_t first_ns,
          std::int64_t count, std::int64_t step_ns = kMs) {
  for (std::int64_t index = 0; index < count; ++index) {
    gate.on_callback(first_ns + index * step_ns);
  }
}

RtQualificationConfig config() {
  RtQualificationConfig value;
  value.realtime_hz = 1000;
  value.warmup_ns = 100 * kMs;
  value.window_ns = 250 * kMs;
  value.max_gap_ns = 5 * kMs;
  value.min_rate_fraction = 0.9;
  return value;
}

bool test_nominal_stream_qualifies() {
  RtQualificationGate gate(config());
  gate.reset(0);
  // Warm-up callbacks are ignored; the measured window starts at 100 ms.
  feed(gate, 0, 351);
  const auto result = gate.evaluate(350 * kMs);
  CHECK(result.complete);
  CHECK(result.qualified);
  CHECK(result.callbacks == 251);
  CHECK(result.expected_callbacks == 250);
  CHECK(result.window_ns == 250 * kMs);
  CHECK(result.max_gap_ns == 1 * kMs);
  CHECK(result.reason == "qualified");
  return true;
}

bool test_ninety_percent_rate_passes() {
  RtQualificationGate gate(config());
  gate.reset(0);
  // 225 of 250 expected callbacks = exactly 90%.
  feed(gate, 100 * kMs, 225);
  const auto result = gate.evaluate(350 * kMs);
  CHECK(result.complete);
  CHECK(result.qualified);
  CHECK(result.callbacks == 225);
  CHECK(result.expected_callbacks == 250);
  return true;
}

bool test_below_ninety_percent_fails() {
  RtQualificationGate gate(config());
  gate.reset(0);
  feed(gate, 100 * kMs, 224);
  const auto result = gate.evaluate(350 * kMs);
  CHECK(result.complete);
  CHECK(!result.qualified);
  CHECK(result.reason == "callback_rate");
  return true;
}

bool test_max_gap_exactly_five_ms_passes() {
  RtQualificationConfig value = config();
  value.min_rate_fraction = 0.001;  // isolate the gap gate
  RtQualificationGate gate(value);
  gate.reset(0);
  gate.on_callback(100 * kMs);
  gate.on_callback(105 * kMs);
  const auto result = gate.evaluate(350 * kMs);
  CHECK(result.complete);
  CHECK(result.qualified);
  CHECK(result.max_gap_ns == 5 * kMs);
  return true;
}

bool test_max_gap_above_five_ms_fails() {
  RtQualificationConfig value = config();
  value.min_rate_fraction = 0.001;  // isolate the gap gate
  RtQualificationGate gate(value);
  gate.reset(0);
  gate.on_callback(100 * kMs);
  gate.on_callback(105 * kMs + 1);
  const auto result = gate.evaluate(350 * kMs);
  CHECK(result.complete);
  CHECK(!result.qualified);
  CHECK(result.reason == "max_gap");
  CHECK(result.max_gap_ns == 5 * kMs + 1);
  return true;
}

bool test_warmup_only_is_no_callbacks() {
  RtQualificationGate gate(config());
  gate.reset(0);
  gate.on_callback(50 * kMs);
  const auto result = gate.evaluate(350 * kMs);
  CHECK(result.complete);
  CHECK(!result.qualified);
  CHECK(result.reason == "no_callbacks");
  return true;
}

bool test_window_must_complete_before_verdict() {
  RtQualificationGate gate(config());
  gate.reset(0);
  feed(gate, 100 * kMs, 101);
  const auto early = gate.evaluate(200 * kMs);
  CHECK(!early.complete);
  CHECK(!early.qualified);
  CHECK(early.reason == "window_not_complete");
  CHECK(gate.measuring());

  const auto late = gate.evaluate(350 * kMs);
  CHECK(late.complete);
  CHECK(!late.qualified);  // only 101 callbacks over the 250 ms window
  CHECK(late.reason == "callback_rate");
  return true;
}

bool test_reset_allows_a_second_run() {
  RtQualificationGate gate(config());
  gate.reset(0);
  feed(gate, 0, 351);
  CHECK(gate.evaluate(350 * kMs).qualified);

  gate.reset(1000 * kMs);
  feed(gate, 1000 * kMs, 351);
  const auto result = gate.evaluate(1350 * kMs);
  CHECK(result.complete);
  CHECK(result.qualified);
  CHECK(result.window_ns == 250 * kMs);
  return true;
}

bool test_zero_rate_config_is_normalized() {
  RtQualificationConfig value = config();
  value.realtime_hz = 0;
  RtQualificationGate gate(value);
  CHECK(gate.config().realtime_hz == 1000);

  RtQualificationConfig bad_fraction = config();
  bad_fraction.min_rate_fraction = 2.0;
  RtQualificationGate normalized(bad_fraction);
  CHECK(normalized.config().min_rate_fraction == 0.9);
  return true;
}

}  // namespace

int main() {
  struct Case {
    const char* name;
    bool (*fn)();
  };
  const Case cases[] = {
      {"nominal_stream_qualifies", test_nominal_stream_qualifies},
      {"ninety_percent_rate_passes", test_ninety_percent_rate_passes},
      {"below_ninety_percent_fails", test_below_ninety_percent_fails},
      {"max_gap_exactly_five_ms_passes", test_max_gap_exactly_five_ms_passes},
      {"max_gap_above_five_ms_fails", test_max_gap_above_five_ms_fails},
      {"warmup_only_is_no_callbacks", test_warmup_only_is_no_callbacks},
      {"window_must_complete_before_verdict",
       test_window_must_complete_before_verdict},
      {"reset_allows_a_second_run", test_reset_allows_a_second_run},
      {"zero_rate_config_is_normalized", test_zero_rate_config_is_normalized},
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
