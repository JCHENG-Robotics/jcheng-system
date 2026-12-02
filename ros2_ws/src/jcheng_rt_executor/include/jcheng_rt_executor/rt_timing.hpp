#pragma once
// R3f/D06 — bounded 1 s RT timing summary.
//
// Ported from the owner-authorized 3PI field tree (ti5robot R3.6.6,
// 2026-11-19): the RT callback stream is summarised once per second with a
// measured callback rate, window/lifetime maximum gap, threshold counts
// (>1.5 ms, >2 ms, >5 ms), maximum callback execution time and a warning bit.
// The warning policy is the field one: low rate (<90% of expected), a window
// max gap >=2 ms, or any >5 ms gap. The summary is produced from a non-RT
// poll; the callback path stays lock/IO free.

#include <cstdint>
#include <optional>
#include <string>

namespace jcheng_rt_executor {

struct RtTimingConfig {
  std::uint32_t realtime_hz{1000};
  std::int64_t window_ns{1'000'000'000};
  std::int64_t warn_gap_ns{2'000'000};
  std::int64_t gap_1p5_ns{1'500'000};
  std::int64_t gap_2ms_ns{2'000'000};
  std::int64_t gap_5ms_ns{5'000'000};
  double min_rate_fraction{0.9};
};

struct RtTimingSummary {
  std::uint64_t callbacks{0};
  std::int64_t window_ns{0};
  double measured_hz{0.0};
  std::int64_t window_max_gap_ns{0};
  std::uint64_t gap_gt_1p5ms{0};
  std::uint64_t gap_gt_2ms{0};
  std::uint64_t gap_gt_5ms{0};
  std::int64_t max_callback_execution_ns{0};
  std::int64_t lifetime_max_gap_ns{0};
  bool warning{false};
  std::string reason;
};

class RtTimingMonitor {
 public:
  explicit RtTimingMonitor(RtTimingConfig config = {})
      : config_(normalize(config)) {}

  void reset(std::int64_t now_ns) {
    armed_ = true;
    window_start_ns_ = now_ns;
    has_last_callback_ = false;
    last_callback_ns_ = 0;
    callbacks_ = 0;
    window_max_gap_ns_ = 0;
    gap_gt_1p5ms_ = 0;
    gap_gt_2ms_ = 0;
    gap_gt_5ms_ = 0;
    max_callback_execution_ns_ = 0;
    lifetime_max_gap_ns_ = 0;
  }

  void on_callback(std::int64_t now_ns,
                   std::int64_t callback_execution_ns = 0) {
    if (!armed_) {
      armed_ = true;
      window_start_ns_ = now_ns;
    }
    if (callback_execution_ns > max_callback_execution_ns_) {
      max_callback_execution_ns_ = callback_execution_ns;
    }
    if (has_last_callback_) {
      const auto gap = now_ns - last_callback_ns_;
      if (gap > 0) {
        if (gap > window_max_gap_ns_) {
          window_max_gap_ns_ = gap;
        }
        if (gap > lifetime_max_gap_ns_) {
          lifetime_max_gap_ns_ = gap;
        }
        if (gap > config_.gap_1p5_ns) {
          ++gap_gt_1p5ms_;
        }
        if (gap > config_.gap_2ms_ns) {
          ++gap_gt_2ms_;
        }
        if (gap > config_.gap_5ms_ns) {
          ++gap_gt_5ms_;
        }
      }
    }
    last_callback_ns_ = now_ns;
    has_last_callback_ = true;
    ++callbacks_;
  }

  // Returns a summary when the window has elapsed. The caller owns the 1 Hz
  // schedule; this class does not sleep or log.
  std::optional<RtTimingSummary> poll(std::int64_t now_ns) {
    if (!armed_) {
      return std::nullopt;
    }
    const auto window_ns = now_ns - window_start_ns_;
    if (window_ns < config_.window_ns) {
      return std::nullopt;
    }

    RtTimingSummary summary;
    summary.callbacks = callbacks_;
    summary.window_ns = window_ns;
    summary.measured_hz = window_ns > 0
                              ? static_cast<double>(callbacks_) * 1e9 /
                                    static_cast<double>(window_ns)
                              : 0.0;
    summary.window_max_gap_ns = window_max_gap_ns_;
    summary.gap_gt_1p5ms = gap_gt_1p5ms_;
    summary.gap_gt_2ms = gap_gt_2ms_;
    summary.gap_gt_5ms = gap_gt_5ms_;
    summary.max_callback_execution_ns = max_callback_execution_ns_;
    summary.lifetime_max_gap_ns = lifetime_max_gap_ns_;

    const double expected_hz = static_cast<double>(config_.realtime_hz);
    const bool no_callbacks = callbacks_ == 0;
    const bool low_rate =
        !no_callbacks &&
        summary.measured_hz + 1e-6 <
            expected_hz * config_.min_rate_fraction;
    const bool max_gap_warning =
        window_max_gap_ns_ != 0 && window_max_gap_ns_ >= config_.warn_gap_ns;
    const bool gap_gt_5ms = gap_gt_5ms_ != 0;
    summary.warning = no_callbacks || low_rate || max_gap_warning || gap_gt_5ms;
    if (no_callbacks) {
      summary.reason = "no_callbacks";
    } else if (low_rate) {
      summary.reason = "low_rate";
    } else if (gap_gt_5ms) {
      summary.reason = "gap_gt_5ms";
    } else if (max_gap_warning) {
      summary.reason = "max_gap";
    } else {
      summary.reason = "ok";
    }

    // Start the next window at the poll time; a callback's gap is never
    // attributed across two windows.
    window_start_ns_ = now_ns;
    has_last_callback_ = false;
    last_callback_ns_ = 0;
    callbacks_ = 0;
    window_max_gap_ns_ = 0;
    gap_gt_1p5ms_ = 0;
    gap_gt_2ms_ = 0;
    gap_gt_5ms_ = 0;
    max_callback_execution_ns_ = 0;
    return summary;
  }

  [[nodiscard]] std::int64_t lifetime_max_gap_ns() const {
    return lifetime_max_gap_ns_;
  }
  [[nodiscard]] const RtTimingConfig& config() const { return config_; }

 private:
  static RtTimingConfig normalize(RtTimingConfig config) {
    if (config.realtime_hz == 0) {
      config.realtime_hz = 1000;
    }
    if (config.window_ns <= 0) {
      config.window_ns = 1'000'000'000;
    }
    if (config.warn_gap_ns <= 0) {
      config.warn_gap_ns = 2'000'000;
    }
    if (config.gap_1p5_ns <= 0) {
      config.gap_1p5_ns = 1'500'000;
    }
    if (config.gap_2ms_ns <= 0) {
      config.gap_2ms_ns = 2'000'000;
    }
    if (config.gap_5ms_ns <= 0) {
      config.gap_5ms_ns = 5'000'000;
    }
    if (!(config.min_rate_fraction > 0.0) || config.min_rate_fraction > 1.0) {
      config.min_rate_fraction = 0.9;
    }
    return config;
  }

  RtTimingConfig config_;
  bool armed_{false};
  std::int64_t window_start_ns_{0};
  bool has_last_callback_{false};
  std::int64_t last_callback_ns_{0};
  std::uint64_t callbacks_{0};
  std::int64_t window_max_gap_ns_{0};
  std::uint64_t gap_gt_1p5ms_{0};
  std::uint64_t gap_gt_2ms_{0};
  std::uint64_t gap_gt_5ms_{0};
  std::int64_t max_callback_execution_ns_{0};
  std::int64_t lifetime_max_gap_ns_{0};
};

}  // namespace jcheng_rt_executor
