#pragma once
// R3f/D07b — post-RT measured-state qualification.
//
// Ported from the owner-authorized 3PI field tree (ti5robot R3.6.6,
// 2026-11-19): a qualified 1 kHz command callback is only half of device
// readiness. The arm must also publish a measured state generated after the
// RT session started, within a bounded 750 ms wait; otherwise the backend
// must return kNotReady instead of publishing the arm as enabled/READY.

#include <cstdint>

namespace jcheng_rt_executor {

class MeasuredStateQualification {
 public:
  static constexpr std::int64_t kDefaultTimeoutNs = 750'000'000;

  explicit MeasuredStateQualification(
      std::int64_t timeout_ns = kDefaultTimeoutNs)
      : timeout_ns_(timeout_ns > 0 ? timeout_ns : kDefaultTimeoutNs) {}

  // Arm the gate with the monotonic timestamp captured at RT start. A zero
  // boundary is treated as "not armed".
  void reset(std::int64_t start_boundary_ns) {
    start_boundary_ns_ = start_boundary_ns;
    first_sample_ns_ = 0;
    qualified_ = false;
  }

  // Returns true once a measured sample with stamp >= the start boundary is
  // observed. Samples from before the boundary (the stale pre-enable sample)
  // never qualify.
  bool observe(std::int64_t sample_stamp_ns) {
    if (qualified_ || start_boundary_ns_ == 0) {
      return qualified_;
    }
    if (sample_stamp_ns < start_boundary_ns_) {
      return false;
    }
    first_sample_ns_ = sample_stamp_ns;
    qualified_ = true;
    return true;
  }

  [[nodiscard]] bool qualified() const { return qualified_; }

  [[nodiscard]] bool timed_out(std::int64_t now_ns) const {
    return !qualified_ && start_boundary_ns_ != 0 && now_ns >= start_boundary_ns_ + timeout_ns_;
  }

  [[nodiscard]] std::int64_t start_boundary_ns() const {
    return start_boundary_ns_;
  }
  [[nodiscard]] std::int64_t first_sample_ns() const { return first_sample_ns_; }
  [[nodiscard]] std::int64_t timeout_ns() const { return timeout_ns_; }

 private:
  std::int64_t timeout_ns_;
  std::int64_t start_boundary_ns_{0};
  std::int64_t first_sample_ns_{0};
  bool qualified_{false};
};

}  // namespace jcheng_rt_executor
