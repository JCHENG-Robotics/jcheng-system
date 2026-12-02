#pragma once
// Feedback watchdog: the donor's 1 kHz callback never re-reads measured
// feedback, so a silently dead stream keeps tracking the last reference. This
// class makes that failure observable; the node turns it into a HOLD/FAULT.

#include <cstdint>
#include <optional>

namespace jcheng_rt_executor {

class FeedbackWatchdog {
 public:
  explicit FeedbackWatchdog(std::int64_t timeout_ns = 20'000'000)
      : timeout_ns_(timeout_ns > 0 ? timeout_ns : 20'000'000) {}

  // A zero/negative stamp means "no new sample" (the vendor returned the
  // cached value). Never restamp it: the timeout must run from the last real
  // sample, otherwise a frozen feedback stream keeps the watchdog alive.
  void on_feedback(std::int64_t stamp_ns) {
    if (stamp_ns <= 0) {
      return;
    }
    last_ = stamp_ns;
  }

  // Fail-closed: no feedback at all is expired, not "fine".
  [[nodiscard]] bool expired(std::int64_t now_ns) const {
    if (!last_.has_value()) {
      return true;
    }
    return now_ns - *last_ > timeout_ns_;
  }

  void reset() { last_.reset(); }
  [[nodiscard]] bool has_feedback() const { return last_.has_value(); }
  [[nodiscard]] std::int64_t timeout_ns() const { return timeout_ns_; }

 private:
  std::int64_t timeout_ns_;
  std::optional<std::int64_t> last_;
};

}  // namespace jcheng_rt_executor
