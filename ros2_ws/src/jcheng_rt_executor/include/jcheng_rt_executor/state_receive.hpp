#pragma once
// R3f/D03 — vendor state-receive freshness.
//
// Ported from the owner-authorized 3PI field tree (ti5robot R3.6.6,
// 2026-11-19): xCore returns the received payload length and returns 0 on a
// timeout. A 0 means the getStateData() values are the previously cached
// sample, not a new measurement; they must not be restamped or published as
// fresh feedback. The last sample may be retained until the health stale gate
// expires, but its stamp never advances on a miss.

#include <cstdint>

namespace jcheng_rt_executor {

class StateReceiveTracker {
 public:
  static constexpr std::int64_t kDefaultStaleAfterNs = 200'000'000;  // arm feedback policy

  explicit StateReceiveTracker(
      std::int64_t stale_after_ns = kDefaultStaleAfterNs)
      : stale_after_ns_(stale_after_ns > 0 ? stale_after_ns
                                           : kDefaultStaleAfterNs) {}

  // `received` is the vendor receive count/flag. A value <= 0 means no new
  // sample arrived. Returns true only when the sample stamp may advance.
  bool observe(std::int64_t received, std::int64_t now_ns) {
    if (received > 0) {
      last_sample_ns_ = now_ns;
      consecutive_misses_ = 0;
      return true;
    }
    ++consecutive_misses_;
    return false;
  }

  // A retained sample is fresh only within the stale window and only if the
  // clock has not regressed past its stamp.
  [[nodiscard]] bool fresh(std::int64_t now_ns) const {
    return last_sample_ns_ != 0 && now_ns >= last_sample_ns_ &&
           now_ns - last_sample_ns_ <= stale_after_ns_;
  }

  [[nodiscard]] std::int64_t last_sample_ns() const { return last_sample_ns_; }
  [[nodiscard]] std::uint64_t consecutive_misses() const {
    return consecutive_misses_;
  }
  [[nodiscard]] std::int64_t stale_after_ns() const { return stale_after_ns_; }

  void reset() {
    last_sample_ns_ = 0;
    consecutive_misses_ = 0;
  }

 private:
  std::int64_t stale_after_ns_;
  std::int64_t last_sample_ns_{0};
  std::uint64_t consecutive_misses_{0};
};

}  // namespace jcheng_rt_executor
