#pragma once
// R3f/D07 — bounded RT startup qualification.
//
// Ported from the owner-authorized 3PI field tree (ti5robot R3.6.6,
// 2026-11-19): xCore accepting startLoop() is not proof that the host services
// the 1 ms callback. The field gate discards a bounded warm-up, measures a
// 250 ms window, and requires at least 90% of the expected callback rate with
// a <=5 ms maximum gap before publishing the arm as enabled/READY.
//
// This class only owns the policy and the measurements. Warm-up sleeping,
// vendor calls and measured-state qualification stay in the backend.

#include <cstdint>
#include <string>

namespace jcheng_rt_executor {

struct RtQualificationConfig {
  std::uint32_t realtime_hz{1000};
  std::int64_t warmup_ns{100'000'000};
  std::int64_t window_ns{250'000'000};
  std::int64_t max_gap_ns{5'000'000};
  double min_rate_fraction{0.9};
};

struct RtQualificationResult {
  bool qualified{false};
  bool complete{false};
  std::uint64_t callbacks{0};
  std::uint64_t expected_callbacks{0};
  std::int64_t window_ns{0};
  std::int64_t max_gap_ns{0};
  std::string reason;
};

class RtQualificationGate {
 public:
  explicit RtQualificationGate(RtQualificationConfig config = {})
      : config_(normalize(config)) {}

  void reset(std::int64_t now_ns) {
    warmup_end_ns_ = now_ns + config_.warmup_ns;
    window_start_ns_ = 0;
    last_callback_ns_ = 0;
    callbacks_ = 0;
    max_gap_ns_ = 0;
    measuring_ = false;
    complete_ = false;
    result_ = {};
  }

  void on_callback(std::int64_t now_ns) {
    if (complete_ || now_ns < warmup_end_ns_) {
      return;
    }
    if (!measuring_) {
      measuring_ = true;
      window_start_ns_ = now_ns;
      last_callback_ns_ = now_ns;
      callbacks_ = 1;
      return;
    }
    const auto gap = now_ns - last_callback_ns_;
    if (gap > max_gap_ns_) {
      max_gap_ns_ = gap;
    }
    last_callback_ns_ = now_ns;
    ++callbacks_;
  }

  [[nodiscard]] RtQualificationResult evaluate(std::int64_t now_ns) {
    if (complete_) {
      return result_;
    }
    RtQualificationResult result;
    if (!measuring_) {
      if (now_ns < warmup_end_ns_ + config_.window_ns) {
        result.reason = "window_not_complete";
        return result;
      }
      result.complete = true;
      result.reason = "no_callbacks";
      result_ = result;
      complete_ = true;
      return result_;
    }

    const auto measured_window_ns = now_ns - window_start_ns_;
    result.window_ns = measured_window_ns > 0 ? measured_window_ns : 0;
    result.callbacks = callbacks_;
    if (measured_window_ns < config_.window_ns) {
      result.reason = "window_not_complete";
      return result;
    }

    result.expected_callbacks = static_cast<std::uint64_t>(
        (static_cast<long double>(config_.realtime_hz) *
         static_cast<long double>(measured_window_ns)) /
        1'000'000'000.0L);
    result.max_gap_ns = max_gap_ns_;
    // Integer-equivalent comparison with a small tolerance so the exact 90%
    // boundary (e.g. 225 of 250) is not lost to the binary representation of
    // 0.9. The field code uses callbacks * 10 >= expected * 9.
    const long double required_callbacks =
        static_cast<long double>(result.expected_callbacks) *
        static_cast<long double>(config_.min_rate_fraction);
    const bool rate_ok =
        result.expected_callbacks != 0 &&
        static_cast<long double>(callbacks_) + 1e-6L >= required_callbacks;
    const bool gap_ok = max_gap_ns_ != 0 && max_gap_ns_ <= config_.max_gap_ns;
    result.qualified = rate_ok && gap_ok;
    result.complete = true;
    if (!rate_ok) {
      result.reason = "callback_rate";
    } else if (!gap_ok) {
      result.reason = "max_gap";
    } else {
      result.reason = "qualified";
    }
    result_ = result;
    complete_ = true;
    return result_;
  }

  [[nodiscard]] bool measuring() const { return measuring_; }
  [[nodiscard]] bool complete() const { return complete_; }
  [[nodiscard]] const RtQualificationConfig& config() const { return config_; }

 private:
  static RtQualificationConfig normalize(RtQualificationConfig config) {
    if (config.realtime_hz == 0) {
      config.realtime_hz = 1000;
    }
    if (config.warmup_ns < 0) {
      config.warmup_ns = 0;
    }
    if (config.window_ns <= 0) {
      config.window_ns = 250'000'000;
    }
    if (config.max_gap_ns <= 0) {
      config.max_gap_ns = 5'000'000;
    }
    if (!(config.min_rate_fraction > 0.0) ||
        config.min_rate_fraction > 1.0) {
      config.min_rate_fraction = 0.9;
    }
    return config;
  }

  RtQualificationConfig config_;
  std::int64_t warmup_end_ns_{0};
  std::int64_t window_start_ns_{0};
  std::int64_t last_callback_ns_{0};
  std::uint64_t callbacks_{0};
  std::int64_t max_gap_ns_{0};
  bool measuring_{false};
  bool complete_{false};
  RtQualificationResult result_{};
};

}  // namespace jcheng_rt_executor
